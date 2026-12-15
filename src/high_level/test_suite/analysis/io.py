"""Loading runs and aligning asynchronous streams."""

from __future__ import annotations

import json
from pathlib import Path

import numpy as np

from ..scip import N_STEPS, beam_angles_rad  # noqa: F401  (re-export)

VALID_MIN_MM = 21
NO_ECHO_MM = 65533
MID_SWEEP_FRONT_S = 0.0094  # beam 540 is measured ~9.4 ms before the end of the 270 deg sweep (25 ms / 360 deg)


def load_meta(run: Path) -> dict:
    return json.loads((Path(run) / "meta.json").read_text())


def load_events(run: Path) -> list[dict]:
    p = Path(run) / "events.jsonl"
    if not p.exists():
        return []
    return [json.loads(l) for l in p.read_text().splitlines() if l.strip()]


def has_stream(run: Path, name: str) -> bool:
    d = Path(run) / name
    return d.is_dir() and any(d.glob("chunk_*.npz"))


def load_stream(run: Path, name: str) -> dict[str, np.ndarray]:
    files = sorted((Path(run) / name).glob("chunk_*.npz"))
    if not files:
        return {}
    parts: dict[str, list] = {}
    for f in files:
        with np.load(f, allow_pickle=False) as z:
            for k in z.files:
                parts.setdefault(k, []).append(z[k])
    return {k: np.concatenate(v, axis=0) for k, v in parts.items()}


def valid_mask(r: np.ndarray) -> np.ndarray:
    r = np.asarray(r)
    return (r >= VALID_MIN_MM) & (r < NO_ECHO_MM)


def asof(t_query: np.ndarray, t_src: np.ndarray) -> np.ndarray:
    """Index of the last source sample with ``t_src <= t_query`` (-1 if none). ``t_src`` sorted."""
    return np.searchsorted(t_src, t_query, side="right") - 1


def asof_values(t_query, t_src, values, fill=np.nan):
    """(value, age_ns) of the latest source sample at each query time."""
    idx = asof(np.asarray(t_query), np.asarray(t_src))
    ok = idx >= 0
    vals = np.full(len(idx), fill, dtype=float)
    vals[ok] = np.asarray(values, dtype=float)[idx[ok]]
    age = np.full(len(idx), -1, dtype=np.int64)
    age[ok] = np.asarray(t_query)[ok] - np.asarray(t_src)[idx[ok]]
    return vals, age


def pct(x, ps=(1, 5, 50, 95, 99)) -> dict:
    x = np.asarray(x, dtype=float)
    x = x[np.isfinite(x)]
    if x.size == 0:
        return {"n": 0}
    out = {f"p{p}": float(np.percentile(x, p)) for p in ps}
    out.update(n=int(x.size), mean=float(x.mean()), std=float(x.std()), min=float(x.min()), max=float(x.max()))
    return out


def unwrap_ms(ts: np.ndarray, bits: int = 24) -> np.ndarray:
    ts = np.asarray(ts, dtype=np.int64)
    d = np.diff(ts)
    mod = 1 << bits
    d = np.where(d < -mod // 2, d + mod, d)
    return np.concatenate([[0], np.cumsum(d)]) + ts[0]


def scan_times_ns(lidar: dict) -> tuple[np.ndarray, dict]:
    """Jitter-free scan times on the host clock.

    The sensor clock is mapped onto the host monotonic clock with a linear fit
    (drift) whose offset is pushed down to the 1st percentile of the residuals:
    i.e. the time a scan *would* arrive with minimal network/stack delay. The
    returned time is therefore "end of sweep + minimal transport". Returns
    (t_ns, info) where info has the drift (ppm) and the host-side jitter.
    """
    host = lidar["t_ns"].astype(np.float64)
    sens = unwrap_ms(lidar["sensor_ts_ms"]).astype(np.float64) * 1e6
    if len(host) < 3:
        return lidar["t_ns"].astype(np.int64), {}
    s0 = sens - sens[0]
    a, b = np.polyfit(s0, host, 1)
    resid = host - (a * s0 + b)
    off = np.percentile(resid, 1)
    t = a * s0 + b + off
    jitter = host - t
    info = {"drift_ppm": float((a - 1.0) * 1e6), "host_delay_above_min_ms": pct(jitter / 1e6)}
    return t.astype(np.int64), info


def segments_from_events(events: list[dict], kind: str = "phase") -> list[dict]:
    """Phase events -> segments with t0/t1 (t1 = next phase start or +duration)."""
    ph = [e for e in events if e["kind"] == kind]
    segs = []
    for i, e in enumerate(ph):
        t1 = ph[i + 1]["t_ns"] if i + 1 < len(ph) else (e["t_ns"] + int(e["duration_s"] * 1e9) if "duration_s" in e else np.iinfo(np.int64).max)
        if "duration_s" in e:
            t1 = min(t1, e["t_ns"] + int(e["duration_s"] * 1e9) + 50_000_000)
        segs.append({**e, "t0": e["t_ns"], "t1": t1})
    return segs
