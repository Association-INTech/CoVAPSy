"""Compute / loop timing and I2C link statistics."""

from __future__ import annotations

import numpy as np

from .io import pct, segments_from_events


# ------------------------------------------------------------------------------ inference
def inference(bench: dict, loop: dict, meta: dict) -> dict:
    out = {}
    names = {v["index"]: k for k, v in meta.get("models", {}).items()}
    for mi in np.unique(bench.get("model", np.array([], int))):
        name = names.get(int(mi), str(mi))
        b = bench["model"] == mi
        res = {"bench_step_ms": pct(bench["step_ns"][b] / 1e6), "bench_ort_ms": pct(bench["ort_ns"][b] / 1e6)}
        res["bench_preprocess_ms_p50"] = res["bench_step_ms"].get("p50", np.nan) - res["bench_ort_ms"].get("p50", np.nan)
        if loop:
            m = loop["model"] == mi
            dt = meta.get("models", {}).get(name, {}).get("dt", 0.025)
            wake = loop["t_wake_ns"][m]
            per = np.diff(wake) / 1e6
            late = (loop["t_wake_ns"][m] - loop["t_sched_ns"][m]) / 1e6
            res.update(
                loop_dt_s=dt,
                loop_period_ms=pct(per),
                loop_wake_late_ms=pct(late),
                loop_step_ms=pct(loop["step_ns"][m] / 1e6),
                overrun_fraction=float(np.mean(per > dt * 1000 * 1.2)) if per.size else None,
            )
            seq = loop["scan_seq"][m]
            if (seq >= 0).any():
                ds = np.diff(seq)
                age = (loop["t_wake_ns"][m] - loop["scan_t_ns"][m]) / 1e6
                res.update(
                    # the 25 ms loop and the 40 Hz lidar are not synchronised:
                    scan_age_at_inference_ms=pct(age),  # how old the scan is when the net sees it
                    repeated_scan_fraction=float(np.mean(ds == 0)),  # same scan fed twice
                    skipped_scan_fraction=float(np.mean(ds >= 2)),  # a scan never seen
                    action_age_at_end_ms=pct((loop["t_done_ns"][m] - loop["scan_t_ns"][m]) / 1e6),
                )
        out[name] = res
    for name, m in meta.get("models", {}).items():
        if "error" in m:
            out[name] = {"skipped": m["error"]}
    return out


# ------------------------------------------------------------------------------ i2c
def _change_times(t: np.ndarray, v: np.ndarray) -> np.ndarray:
    """Times at which a polled value changes (first observation of each new value)."""
    if len(v) < 2:
        return t[:0]
    ch = np.flatnonzero(np.diff(v) != 0) + 1
    return t[ch]


def i2c(write: dict, read: dict, events: list[dict], *, control_dt_s: float = 0.025) -> dict:
    segs = [s for s in segments_from_events(events) if s.get("tag", "").startswith(("read_sleep", "write_sleep"))]
    if not segs:  # a run that is not an i2c sweep: one global segment
        t0 = min(write["t0_ns"][0] if write else np.inf, read["t0_ns"][0] if read else np.inf)
        segs = [{"tag": "all", "t0": t0, "t1": np.inf}]
    out = {}
    for s in segs:
        r = {}
        if write:
            m = (write["t0_ns"] >= s["t0"]) & (write["t0_ns"] < s["t1"])
            if m.any():
                t0, t1 = write["t0_ns"][m], write["t1_ns"][m]
                r["write_txn_ms"] = pct((t1 - t0) / 1e6)
                r["write_period_ms"] = pct(np.diff(t0) / 1e6)
                r["write_errors"] = int((~write["ok"][m]).sum())
                r["write_rate_hz"] = float(m.sum() / max((t0[-1] - t0[0]) / 1e9, 1e-9))
        if read:
            m = (read["t0_ns"] >= s["t0"]) & (read["t0_ns"] < s["t1"])
            if m.any():
                t0, t1, ok = read["t0_ns"][m], read["t1_ns"][m], read["ok"][m]
                sp = read["speed"][m]
                r["read_txn_ms"] = pct((t1 - t0) / 1e6)
                r["read_period_ms"] = pct(np.diff(t0) / 1e6)
                r["read_errors"] = int((~ok).sum())
                good = ok & np.isfinite(sp)
                tc = _change_times(t1[good], sp[good])
                r["speed_value_update_interval_ms"] = pct(np.diff(tc) / 1e6)  # firmware updates at 50 Hz
                vals = np.unique(np.round(sp[good], 3))
                dq = np.diff(vals)
                r["speed_quantum_mm_s"] = float(np.min(dq[dq > 1e-3])) if (dq > 1e-3).any() else None
                r["speed_mean_mm_s"] = float(np.mean(sp[good])) if good.any() else None
                r["speed_std_mm_s"] = float(np.std(sp[good])) if good.any() else None
                r["v_lipo_mean"] = float(np.nanmean(read["v_lipo"][m]))
                r["v_nimh_mean"] = float(np.nanmean(read["v_nimh"][m]))
                # staleness of the speed as seen by a 25 ms control loop:
                #  * read age  = tick - last successful read (pure Pi polling staleness,
                #    ~U(0, read_sleep) + txn). Add the firmware delay (20 ms tick, mean of 3)
                #    measured as fork_vs_lidar lag in speed-step to get the total.
                #  * since-change = tick - last time the value changed (includes plateaus)
                tg = t1[good]
                ticks = np.arange(tg[0], tg[-1], control_dt_s * 1e9).astype(np.int64)
                if ticks.size:
                    idx = np.searchsorted(tg, ticks, side="right") - 1
                    okk = idx >= 0
                    r["speed_read_age_at_control_tick_ms"] = pct((ticks[okk] - tg[idx[okk]]) / 1e6)
                    if tc.size:
                        idx = np.searchsorted(tc, ticks, side="right") - 1
                        okk = idx >= 0
                        r["speed_since_change_at_control_tick_ms"] = pct((ticks[okk] - tc[idx[okk]]) / 1e6)
        out[s.get("tag", "all")] = r
    return out
