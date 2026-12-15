"""Offline analysis. Runs on the Pi (no plots) or on the laptop (with plots).

``analyze(run)`` writes ``<run>/analysis/summary.json`` (+ arrays/plots) and
returns the summary. ``report(root)`` merges every analysed run into
``<root>/real2sim_params.json``: the file the simulation reads from.
"""

from __future__ import annotations

from pathlib import Path

import numpy as np

from ..recorder import dump_json
from . import dynamics, lidar as lidar_an, timing
from .io import has_stream, load_events, load_meta, load_stream, pct, scan_times_ns, segments_from_events


def _plot_speed(sm: dict, path: Path) -> None:
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    p = sm["_plot"]
    steps = p["steps"]
    if not steps:
        return
    fig, axes = plt.subplots(len(steps), 1, figsize=(10, 2.6 * len(steps)), squeeze=False)
    for ax, (ts, te, u) in zip(axes[:, 0], steps):
        for name, t, v, kw in (("lidar", p["t_l"], p["v_l"], {}), ("fork", p["t_f"], p["v_f"], {"alpha": 0.7})):
            m = (t >= ts - 0.5e9) & (t < te + 1.5e9)
            ax.plot((t[m] - ts) / 1e9, v[m], label=name, **kw)
        ax.axvline(0, c="k", lw=0.5)
        ax.axvline((te - ts) / 1e9, c="k", lw=0.5, ls="--")
        ax.axhline(u, c="g", lw=0.5, ls=":")
        ax.set_ylabel("mm/s")
        ax.legend(loc="upper right")
    axes[-1, 0].set_xlabel("s since command delivered")
    fig.tight_layout()
    fig.savefig(path, dpi=110)
    plt.close(fig)


def _plot_odo(odo: dict, path: Path) -> None:
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    fig, ax = plt.subplots(1, 2, figsize=(12, 5))
    ax[0].plot(odo["x"], odo["y"], lw=0.8)
    ax[0].set_aspect("equal")
    ax[0].set_title("lidar odometry (ICP)")
    t = (odo["t_ns"] - odo["t_ns"][0]) / 1e9
    ax[1].plot(t, odo["yaw_rate"], lw=0.6, label="yaw rate [rad/s]")
    ax[1].plot(t, odo["v_fwd"], lw=0.6, label="v [m/s]")
    ax[1].legend()
    fig.tight_layout()
    fig.savefig(path, dpi=110)
    plt.close(fig)


def camera_latency(cam: dict, marker: dict) -> dict:
    """LED toggle -> first frame where the LED pixels changed. Returns latency stats."""
    imgs = cam["img"].astype(np.float32)  # (T, H, W)
    var = imgs.std(axis=0)
    thr = np.percentile(var, 99.5)
    sig = imgs[:, var >= thr].mean(axis=1)
    lo, hi = np.percentile(sig, 5), np.percentile(sig, 95)
    state = sig > (lo + hi) / 2
    t = cam["t_ns"]
    trans = np.flatnonzero(np.diff(state.astype(int)) != 0) + 1
    m = marker["tag"] == "cam_latency"
    lat = []
    for t_led, on in zip(marker["t1_ns"][m], marker["on"][m]):
        k = trans[(t[trans] > t_led) & (state[trans] == on)]
        if k.size:
            dt = (t[k[0]] - t_led) / 1e6
            if dt < 1000:
                lat.append(dt)
    frame_dt = np.diff(t) / 1e6
    return {"latency_ms": pct(lat), "frame_period_ms": pct(frame_dt), "n_toggles": int(m.sum()), "contrast": float(hi - lo)}


def analyze(run: Path | str, *, plots: bool = True, wheelbase_m: float = dynamics.WHEELBASE_M, odometry: bool = True) -> dict:
    run = Path(run)
    meta = load_meta(run)
    ev = load_events(run)
    proc = meta["procedure"]
    out_dir = run / "analysis"
    out_dir.mkdir(exist_ok=True)
    S: dict = {"procedure": proc, "label": meta.get("label"), "run": run.name, "dry_run": meta.get("dry_run")}
    L = load_stream(run, "lidar") if has_stream(run, "lidar") else {}
    W = load_stream(run, "i2c_write") if has_stream(run, "i2c_write") else {}
    R = load_stream(run, "i2c_read") if has_stream(run, "i2c_read") else {}
    Cm = load_stream(run, "cmd") if has_stream(run, "cmd") else {}
    if has_stream(run, "sys"):
        sy = load_stream(run, "sys")
        S["sys"] = {"temp_c": pct(sy["temp_c"], (50, 100)), "freq_mhz": pct(sy["freq_mhz"], (0, 50)),
                    "throttled_any": int(np.bitwise_or.reduce(np.maximum(sy["throttled"], 0)))}
    if L:
        S["lidar_timing"] = lidar_an.timing(L)
    if W or R:
        S["i2c"] = timing.i2c(W, R, ev)
    if Cm and W:
        td = dynamics.delivered_times(Cm, W)
        S["cmd_queue_ms"] = pct((td - Cm["t_ns"]) / 1e6)  # Pi-side: decision -> on the wire

    if proc == "lidar_static" and L:
        st, arr = lidar_an.static_noise(L)
        S["lidar_static"] = st
        if meta.get("truth_mm"):
            S["lidar_static"]["truth"] = lidar_an.truth_check(arr, meta["truth_mm"], meta.get("truth_beam_deg") or 0.0)
        for k in ("target", "material", "incidence_deg"):
            S["lidar_static"][k] = meta.get(k)
        np.savez_compressed(out_dir / "lidar_static_arrays.npz", **arr)
        if plots:
            lidar_an.plot_static(arr, out_dir / "lidar_static.png")
    elif proc == "inference":
        S["inference"] = timing.inference(load_stream(run, "infer_bench"), load_stream(run, "loop"), meta)
    elif proc == "speed_step" and L and R:
        sm, _ = dynamics.speed_steps(L, R, W, Cm)
        if plots:
            _plot_speed(sm, out_dir / "speed_steps.png")
        sm.pop("_plot")
        S["speed_step"] = sm
    elif proc in ("circle", "steer_step") and L:
        if meta.get("stand"):
            S["steer_stand"] = video_sync(run, ev)
        elif odometry:
            odo = dynamics.odom_from_lidar(L)
            np.savez_compressed(out_dir / "odometry.npz", **odo)
            if plots:
                _plot_odo(odo, out_dir / "odometry.png")
            S["odometry_quality"] = {"rmse_m": pct(odo["rmse"][1:], (50, 95)), "inliers": pct(odo["inliers"][1:], (5, 50))}
            if proc == "circle":
                S["circle"] = dynamics.circles(odo, Cm, W, R, wheelbase_m)
            else:
                S["steer_step"] = dynamics.steer_steps(odo, Cm, W, wheelbase_m)
    elif proc == "reverse" and L:
        S["reverse"] = dynamics.reverse(L, R, W, Cm, ev)
    elif proc == "drive":
        if has_stream(run, "ai"):
            ai = load_stream(run, "ai")
            S["ai_loop"] = {"period_ms": pct(np.diff(ai["t_wake_ns"]) / 1e6), "step_ms": pct(ai["step_ns"] / 1e6),
                            "scan_age_ms": pct((ai["t_wake_ns"] - ai["scan_t_ns"]) / 1e6),
                            "repeated_scan_fraction": float(np.mean(np.diff(ai["scan_seq"]) == 0))}
        S["drive"] = {"duration_s": float((L["t_ns"][-1] - L["t_ns"][0]) / 1e9) if L else 0,
                      "marks": sum(e["kind"] == "mark" for e in ev), "laps": sum(e["kind"] == "lap" for e in ev)}
    elif proc == "camera" and has_stream(run, "camera") and has_stream(run, "marker"):
        S["camera_latency"] = camera_latency(load_stream(run, "camera"), load_stream(run, "marker"))
    if proc in ("steer_step", "circle", "speed_step", "reverse"):
        S["video_sync"] = video_sync(run, ev)
    dump_json(out_dir / "summary.json", S)
    return S


def video_sync(run: Path, events: list[dict]) -> dict:
    """Times of marker flashes and command changes relative to the first clap, for slow-mo video."""
    if not has_stream(run, "marker"):
        return {}
    mk = load_stream(run, "marker")
    claps = mk["t1_ns"][(mk["tag"] == "clap") & mk["on"]]
    t0 = int(claps[0]) if claps.size else int(mk["t1_ns"][0])
    rows = ["t_rel_s,kind,detail"]
    for t, on, tag in zip(mk["t1_ns"], mk["on"], mk["tag"]):
        rows.append(f"{(t - t0) / 1e9:.4f},led_{'on' if on else 'off'},{tag}")
    if has_stream(run, "cmd"):
        c = load_stream(run, "cmd")
        for t, sp, st in zip(c["t_ns"], c["speed"], c["steer"]):
            rows.append(f"{(t - t0) / 1e9:.4f},cmd,speed={sp:.0f};steer={st:+.2f}")
    rows = [rows[0]] + sorted(rows[1:], key=lambda r: float(r.split(",")[0]))
    (run / "analysis" / "video_sync.csv").write_text("\n".join(rows) + "\n")
    return {"first_clap_t_ns": t0, "csv": "analysis/video_sync.csv", "n_claps": int(claps.size)}


# ------------------------------------------------------------------------------ export aligned dataset
def export_aligned(run: Path | str, *, odometry: bool = False, prod_read_period_s: float | None = None) -> Path:
    """One row per lidar scan, everything else aligned *as-of* the scan time, with ages.

    This is the training/replay table: what the car knew at each scan. Use the
    ``*_age_ms`` columns to reproduce the real staleness in sim.
    """
    run = Path(run)
    L = load_stream(run, "lidar")
    t_scan, _ = scan_times_ns(L)
    out = {"t_ns": t_scan, "t_arrival_ns": L["t_ns"], "seq": L["seq"], "ranges_mm": L["ranges"]}
    if "intensity" in L:
        out["intensity"] = L["intensity"]
    from .io import asof_values

    if has_stream(run, "i2c_write"):
        W = load_stream(run, "i2c_write")
        ok = W["ok"].astype(bool)
        for k in ("speed", "steer"):
            v, age = asof_values(L["t_ns"], W["t1_ns"][ok], W[k][ok])
            out[f"cmd_{k}"], out[f"cmd_{k}_age_ms"] = v, age / 1e6
    if has_stream(run, "i2c_read"):
        Rr = load_stream(run, "i2c_read")
        ok = Rr["ok"].astype(bool)
        for k in ("speed", "v_lipo", "v_nimh"):
            v, age = asof_values(L["t_ns"], Rr["t1_ns"][ok], Rr[k][ok])
            out[f"fork_{k}" if k == "speed" else k] = v
            if k == "speed":
                out["fork_speed_age_ms"] = age / 1e6
        if prod_read_period_s:  # what production (one read every 100 ms) would have seen
            tr = Rr["t1_ns"][ok]
            keep = np.zeros(tr.size, bool)
            last = -np.inf
            for i, tt in enumerate(tr):
                if tt - last >= prod_read_period_s * 1e9:
                    keep[i], last = True, tt
            v, age = asof_values(L["t_ns"], tr[keep], Rr["speed"][ok][keep])
            out["fork_speed_prod"], out["fork_speed_prod_age_ms"] = v, age / 1e6
    if has_stream(run, "ai"):
        ai = load_stream(run, "ai")
        for k in ("ai_steer", "ai_speed"):
            v, age = asof_values(L["t_ns"], ai["t_done_ns"], ai[k])
            out[k] = v
        out["ai_age_ms"] = age / 1e6
    if odometry:
        from .scanmatch import odometry as odo_fn

        o = odo_fn(L["ranges"], t_scan)
        for k in ("x", "y", "th", "v_fwd", "yaw_rate", "rmse"):
            out[f"odo_{k}"] = o[k]
    p = run / "analysis" / "aligned.npz"
    p.parent.mkdir(exist_ok=True)
    np.savez_compressed(p, **out)
    return p


# ------------------------------------------------------------------------------ report
def report(root: Path | str, include_dry: bool = False) -> dict:
    """Merge all ``*/analysis/summary.json`` into ``real2sim_params.json`` (latest run wins per key)."""
    import json

    root = Path(root)
    runs = sorted(p.parent.parent for p in root.glob("*/analysis/summary.json"))
    P: dict = {"_sources": {}}
    lidar_noise, lidar_timing, i2c_prod, speed, steer, rev, inf, cam, steer_dyn = [], [], [], [], [], [], {}, [], []
    for r in runs:
        S = json.loads((r / "analysis" / "summary.json").read_text())
        if S.get("dry_run") and not include_dry:
            continue
        if "lidar_timing" in S:
            lidar_timing.append(S["lidar_timing"])
        if "lidar_static" in S:
            lidar_noise.append({"run": r.name, **S["lidar_static"]})
        if "i2c" in S:
            for tag, v in S["i2c"].items():
                if tag == "read_sleep=0.1" and "speed_read_age_at_control_tick_ms" in v:  # production polling
                    i2c_prod.append(v)
        if "speed_step" in S:
            speed.append(S["speed_step"])
        if "circle" in S:
            steer.append(S["circle"])
        if "steer_step" in S:
            steer_dyn.append(S["steer_step"])
        if "reverse" in S:
            rev.extend(S["reverse"]["events"])
        if "inference" in S:
            inf.update({f"{k} [{r.name}]": v for k, v in S["inference"].items()})
        if "camera_latency" in S:
            cam.append(S["camera_latency"])
        P["_sources"][r.name] = S.get("procedure")

    def med(xs):
        xs = [x for x in xs if x is not None and np.isfinite(x)]
        return float(np.median(xs)) if xs else None

    if lidar_timing:
        P["lidar_timing"] = {
            "scan_period_ms": med([t["sensor_period_ms"].get("p50") for t in lidar_timing]),
            "host_delay_above_min_ms_p95": med([t.get("host_delay_above_min_ms", {}).get("p95") for t in lidar_timing]),
            "gap_count_per_min": med([t["gaps"]["count"] / max(t["duration_s"] / 60, 1e-9) for t in lidar_timing]),
            "gap_max_ms": max(t["gaps"]["max_ms"] for t in lidar_timing),
        }
    if lidar_noise:
        fits = [n["sigma_fit"] for n in lidar_noise if n.get("sigma_fit")]
        P["lidar_noise"] = {
            "sigma_mm_a": med([f["a"] for f in fits]), "sigma_mm_per_mm_b": med([f["b"] for f in fits]),
            "no_echo_fraction": med([n["no_echo_fraction"] for n in lidar_noise]),
            "per_target": [{k: n.get(k) for k in ("run", "target", "material", "incidence_deg", "sigma_global_mad_mm",
                                                  "no_echo_fraction", "mixed_pixel_beams", "truth")} for n in lidar_noise],
        }
    if i2c_prod:
        P["speed_sensor_staleness_prod"] = {
            "read_age_at_control_tick_ms_p50": med([v["speed_read_age_at_control_tick_ms"]["p50"] for v in i2c_prod]),
            "read_age_at_control_tick_ms_p95": med([v["speed_read_age_at_control_tick_ms"]["p95"] for v in i2c_prod]),
            "note": "add speed_loop.fork_lag_s (firmware 20 ms tick + 3-sample mean) for the total delay",
        }
    if speed:
        P["speed_loop"] = {k: med([s.get(f"lidar_{k}", {}).get("p50") for s in speed]) for k in ("dead_time_s", "tau_s", "gain")}
        P["speed_loop"]["fork_lag_s"] = med([s["fork_vs_lidar"]["lag_s"] for s in speed if s.get("fork_vs_lidar")])
        P["speed_loop"]["fork_scale"] = med([s["fork_vs_lidar"]["scale"] for s in speed if s.get("fork_vs_lidar")])
        decs = [st["stop"]["decel_first_0p4s_m_s2"] for s in speed for st in s["steps"] if "stop" in st]
        P["speed_loop"]["stop_decel_m_s2"] = med(decs)
    if steer:
        fits = [s["steer_fit"] for s in steer if "steer_fit" in s]
        P["steering"] = {"gain": med([f["gain"] for f in fits]), "trim_deg": med([f["trim_deg"] for f in fits]),
                         "sign": steer[-1].get("steer_sign"), "segments": [seg for s in steer for seg in s["segments"]]}
    if steer_dyn:
        P.setdefault("steering", {})["dead_time_s"] = med([s.get("dead_time_s", {}).get("p50") for s in steer_dyn])
        P["steering"]["tau_s"] = med([s.get("tau_s", {}).get("p50") for s in steer_dyn])
    if rev:
        P["reverse"] = {
            "stop_to_reverse_motion_s": med([e["t_until_reverse_motion_s"] for e in rev if e["kind"] == "stop_to_rev"]),
            "fwd_to_reverse_motion_s": med([e["t_until_reverse_motion_s"] for e in rev if e["kind"] == "fwd_to_rev"]),
            "brake_decel_m_s2": med([e.get("brake_decel_m_s2") for e in rev]),
        }
    if inf:
        P["compute"] = inf
    if cam:
        P["camera_latency_ms_p50"] = med([c["latency_ms"].get("p50") for c in cam])
    dump_json(root / "real2sim_params.json", P)
    return P
