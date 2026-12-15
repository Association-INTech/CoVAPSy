"""Actuation identification: speed loop, steering, reverse/brake.

Time bases
----------
* command time  : ``cmd.t_ns`` (procedure decided), and *delivered* time = end of the
  first successful I2C write carrying it (``i2c_write.t1_ns``). Dead times are
  measured from the delivered time, the Pi-side queueing is reported separately.
* lidar time    : ``scan_times_ns`` (sensor clock mapped to host, min-delay), minus
  ``MID_SWEEP_FRONT_S`` for the front beams.
* fork time     : ``i2c_read.t1_ns`` (when the Pi got the value).
"""

from __future__ import annotations

import numpy as np
from scipy.optimize import least_squares
from scipy.signal import savgol_filter

from .io import MID_SWEEP_FRONT_S, pct, scan_times_ns, valid_mask

WHEELBASE_M = 0.257  # TT-02 chassis; MEASURE IT and pass --wheelbase


# ------------------------------------------------------------------------------ helpers
def delivered_times(cmd: dict, write: dict) -> np.ndarray:
    """For each command row, end time of the first OK I2C write that carried it (nan if none)."""
    out = np.full(len(cmd["t_ns"]), np.nan)
    if not write:
        return out
    ok = write["ok"].astype(bool)
    wt0, wt1, ws, wst = write["t0_ns"][ok], write["t1_ns"][ok], write["speed"][ok], write["steer"][ok]
    for i, (t, s, st) in enumerate(zip(cmd["t_ns"], cmd["speed"], cmd["steer"])):
        j0 = np.searchsorted(wt0, t, side="left")
        for j in range(j0, min(j0 + 200, len(wt0))):
            if ws[j] == s and wst[j] == st:
                out[i] = wt1[j]
                break
    return out


def front_distance(lidar: dict, half_width: int = 6) -> tuple[np.ndarray, np.ndarray]:
    """(t_ns, d_mm) of the front wall (median of beams 540 +- half_width), nan when invalid."""
    t, _ = scan_times_ns(lidar)
    R = lidar["ranges"][:, 540 - half_width : 540 + half_width + 1].astype(float)
    R = np.where(valid_mask(R), R, np.nan)
    with np.errstate(all="ignore"):
        d = np.nanmedian(R, axis=1)
    return t - int(MID_SWEEP_FRONT_S * 1e9), d


def lidar_speed(t_ns: np.ndarray, d_mm: np.ndarray, window: int = 7) -> np.ndarray:
    """Forward speed [mm/s] from the front distance (positive when approaching)."""
    d = d_mm.copy()
    bad = ~np.isfinite(d)
    if bad.all():
        return np.full_like(d, np.nan)
    idx = np.arange(d.size)
    d[bad] = np.interp(idx[bad], idx[~bad], d[~bad])
    dt = np.median(np.diff(t_ns)) / 1e9
    w = min(window, d.size - (1 - d.size % 2))
    if w < 5:
        return np.full_like(d, np.nan)
    v = -savgol_filter(d, w, 2, deriv=1, delta=dt)
    v[bad] = np.nan
    return v


def fopdt_fit(t: np.ndarray, y: np.ndarray, y0: float, du: float) -> dict:
    """Fit y = y0 + K du (1 - exp(-(t-L)/tau)) for t > L (t relative to the step)."""
    m = np.isfinite(y)
    t, y = t[m], y[m]
    if t.size < 8 or abs(du) < 1e-6:
        return {}

    def model(p, tt):
        K, L, tau = p
        return y0 + K * du * np.where(tt > L, 1 - np.exp(-(tt - L) / tau), 0.0)

    best = None
    for L0 in (0.02, 0.06, 0.12, 0.25):
        for tau0 in (0.1, 0.3, 0.8):
            r = least_squares(lambda p: model(p, t) - y, x0=[1.0, L0, tau0], bounds=([0.05, 0.0, 0.005], [3.0, 0.6, 5.0]))
            if best is None or r.cost < best.cost:
                best = r
    K, L, tau = best.x
    resid = model(best.x, t) - y
    return {"K": float(K), "dead_time_s": float(L), "tau_s": float(tau), "rmse": float(np.sqrt(np.mean(resid**2)))}


def crossing_times(t: np.ndarray, y: np.ndarray, y0: float, yss: float, fracs=(0.1, 0.63, 0.9)) -> dict:
    out = {}
    d = yss - y0
    if not np.isfinite(d) or abs(d) < 1e-9:
        return out
    z = (y - y0) / d
    for f in fracs:
        k = np.flatnonzero(np.isfinite(z) & (z >= f))
        out[f"t{int(f * 100)}_s"] = float(t[k[0]]) if k.size else None
    return out


def best_lag(t_a, a, t_b, b, lags_s=np.arange(0, 0.205, 0.005), grid_s=0.005, windows=None, vmax=6000.0):
    """Lag (s) and scale such that a(t) ~ scale * b(t - lag). Both signals resampled on a grid.

    ``windows``: list of (t0, t1) in seconds; only grid points inside them are used
    (exclude the car being carried/repositioned by hand).
    """
    t0, t1 = max(t_a[0], t_b[0]), min(t_a[-1], t_b[-1])
    if t1 - t0 < 1.0:
        return None
    g = np.arange(t0 + lags_s[-1], t1, grid_s)
    if windows:
        keep = np.zeros(g.size, bool)
        for w0, w1 in windows:
            keep |= (g >= w0) & (g < w1)
        g = g[keep]
        if g.size < 100:
            return None
    ma, mb = np.isfinite(a) & (np.abs(a) < vmax), np.isfinite(b) & (np.abs(b) < vmax)
    A = np.interp(g, t_a[ma], a[ma])
    res = []
    for lag in lags_s:
        B = np.interp(g - lag, t_b[mb], b[mb])
        s = float(A @ B / max(B @ B, 1e-9))
        res.append((float(np.mean((A - s * B) ** 2)), lag, s))
    e, lag, s = min(res)
    return {"lag_s": float(lag), "scale": s, "rmse": float(np.sqrt(e))}


# ------------------------------------------------------------------------------ speed steps
def speed_steps(lidar: dict, read: dict, write: dict, cmd: dict) -> tuple[dict, list]:
    t_l, d = front_distance(lidar)
    v_l = lidar_speed(t_l, d)
    ok = read["ok"].astype(bool)
    t_f, v_f = read["t1_ns"][ok], read["speed"][ok].astype(float)
    t_del = delivered_times(cmd, write)
    steps, plots = [], []
    for i in range(1, len(cmd["t_ns"])):
        u0, u = float(cmd["speed"][i - 1]), float(cmd["speed"][i])
        if not (u0 == 0 and u > 0) or not np.isfinite(t_del[i]):
            continue
        ts = t_del[i]
        te = cmd["t_ns"][i + 1] if i + 1 < len(cmd["t_ns"]) else ts + 3e9
        rec = {"cmd_mm_s": u, "queue_ms": float((t_del[i] - cmd["t_ns"][i]) / 1e6), "duration_s": float((te - ts) / 1e9)}
        for name, tt, yy in (("lidar", t_l, v_l), ("fork", t_f, v_f)):
            pre = (tt >= ts - 0.4e9) & (tt < ts)
            win = (tt >= ts) & (tt < te)
            if win.sum() < 8:
                continue
            y0 = float(np.nanmean(yy[pre])) if pre.any() else 0.0
            trel = (tt[win] - ts) / 1e9
            y = yy[win]
            tail = trel > trel[-1] * 0.7
            yss = float(np.nanmedian(y[tail]))
            r = {"y0": y0, "steady_mm_s": yss, "steady_over_cmd": yss / u}
            r.update(crossing_times(trel, y, y0, yss))
            r["fopdt"] = fopdt_fit(trel, y, y0, u)
            rec[name] = r
        # coast / brake after the step: decel from the lidar speed
        after = (t_l >= te) & (t_l < te + 1.5e9)
        if after.sum() > 10:
            ta, va = (t_l[after] - te) / 1e9, v_l[after]
            v_start = np.nanmax(va[:6]) if np.isfinite(va[:6]).any() else np.nan
            k = np.flatnonzero(np.isfinite(va) & (va < 0.1 * v_start))
            t_stop = float(ta[k[0]]) if k.size else None
            early = ta < 0.4
            slope = np.polyfit(ta[early & np.isfinite(va)], va[early & np.isfinite(va)], 1)[0] if (early & np.isfinite(va)).sum() > 4 else np.nan
            rec["stop"] = {"decel_first_0p4s_m_s2": float(-slope / 1000), "time_to_10pct_s": t_stop}
        steps.append(rec)
        plots.append((ts, te, u))
    lag = best_lag(t_f / 1e9, v_f, t_l / 1e9, v_l, windows=[((a - 0.3e9) / 1e9, (b + 1.0e9) / 1e9) for a, b, _ in plots])
    summary = {"steps": steps, "fork_vs_lidar": lag}
    # aggregate
    for name in ("lidar", "fork"):
        fits = [s[name]["fopdt"] for s in steps if name in s and s[name].get("fopdt")]
        if fits:
            summary[f"{name}_dead_time_s"] = pct([f["dead_time_s"] for f in fits], (50,))
            summary[f"{name}_tau_s"] = pct([f["tau_s"] for f in fits], (50,))
            summary[f"{name}_gain"] = pct([f["K"] for f in fits], (50,))
    summary["_plot"] = {"t_l": t_l, "v_l": v_l, "t_f": t_f, "v_f": v_f, "steps": plots}
    return summary, steps


# ------------------------------------------------------------------------------ odometry-based (steer / circle)
def odom_from_lidar(lidar: dict, stride: int = 2) -> dict:
    from .scanmatch import odometry

    t, _ = scan_times_ns(lidar)
    return odometry(lidar["ranges"], t, stride=stride)


def circles(odo: dict, cmd: dict, write: dict, read: dict, wheelbase_m: float, settle_s: float = 1.0) -> dict:
    t_del = delivered_times(cmd, write)
    ok = read["ok"].astype(bool) if read else None
    rows = []
    for i in range(len(cmd["t_ns"])):
        sp, st = float(cmd["speed"][i]), float(cmd["steer"][i])
        if sp <= 0 or not np.isfinite(t_del[i]):
            continue
        te = cmd["t_ns"][i + 1] if i + 1 < len(cmd["t_ns"]) else odo["t_ns"][-1]
        ts = t_del[i] + settle_s * 1e9
        if (te - ts) / 1e9 < 1.0:
            continue
        m = (odo["t_ns"] >= ts) & (odo["t_ns"] < te) & (odo["rmse"] < 0.05) & (odo["inliers"] > 50)
        if m.sum() < 10:
            continue
        r = float(np.median(odo["yaw_rate"][m]))
        v = float(np.median(odo["v_fwd"][m]))
        kappa = r / v if abs(v) > 0.05 else np.nan
        row = {"cmd_steer_deg": st, "cmd_speed_mm_s": sp, "v_lidar_m_s": v, "yaw_rate_rad_s": r,
               "radius_m": float(1 / kappa) if kappa else None,
               "delta_eff_deg": float(np.degrees(np.arctan(wheelbase_m * kappa))), "lat_acc_m_s2": float(v * r),
               "v_lat_m_s": float(np.median(odo["v_lat"][m])), "n_scans": int(m.sum())}
        if read:
            mf = (read["t1_ns"] >= ts) & (read["t1_ns"] < te) & ok
            if mf.any():
                row["fork_m_s"] = float(np.median(read["speed"][mf])) / 1000
                row["fork_over_lidar"] = row["fork_m_s"] / v if v else None
        rows.append(row)
    out = {"segments": rows, "wheelbase_m": wheelbase_m}
    turn = [r for r in rows if r["cmd_steer_deg"] != 0 and np.isfinite(r["delta_eff_deg"])]
    if len(turn) >= 2:
        x = np.array([r["cmd_steer_deg"] for r in turn])
        y = np.array([r["delta_eff_deg"] for r in turn])
        g, b = np.polyfit(x, y, 1)
        out["steer_fit"] = {"model": "delta_eff_deg = gain * cmd_deg + trim_deg", "gain": float(g), "trim_deg": float(b)}
        for side, mk in (("left_pos", x > 0), ("right_neg", x < 0)):
            if mk.sum() >= 1:
                out["steer_fit"][f"gain_{side}"] = float(np.median(y[mk] / x[mk]))
        out["steer_sign"] = "positive cmd turns LEFT (CCW)" if np.median(y * np.sign(x)) > 0 else "positive cmd turns RIGHT (CW)"
    straight = [r for r in rows if r["cmd_steer_deg"] == 0]
    if straight:
        out["straight_trim_deg"] = float(np.median([r["delta_eff_deg"] for r in straight]))
    fr = [r["fork_over_lidar"] for r in rows if r.get("fork_over_lidar")]
    if fr:
        out["fork_over_lidar_speed"] = float(np.median(fr))
    return out


def steer_steps(odo: dict, cmd: dict, write: dict, wheelbase_m: float) -> dict:
    """Yaw-rate response to steering steps at constant speed -> steering lag (servo + tyre)."""
    t_del = delivered_times(cmd, write)
    t = odo["t_ns"]
    res = []
    for i in range(1, len(cmd["t_ns"])):
        a0, a1, sp = float(cmd["steer"][i - 1]), float(cmd["steer"][i]), float(cmd["speed"][i])
        if a0 == a1 or sp <= 0 or not np.isfinite(t_del[i]):
            continue
        ts = t_del[i]
        te = cmd["t_ns"][i + 1] if i + 1 < len(cmd["t_ns"]) else t[-1]
        win = (t >= ts) & (t < te)
        pre = (t >= ts - 0.3e9) & (t < ts)
        if win.sum() < 10 or pre.sum() < 3:
            continue
        v = np.median(odo["v_fwd"][win])
        # express yaw rate as an equivalent wheel angle so the step size is a1 - a0 [deg]
        delta = np.degrees(np.arctan(wheelbase_m * odo["yaw_rate"] / np.where(np.abs(odo["v_fwd"]) > 0.05, odo["v_fwd"], np.nan)))
        y0 = float(np.nanmedian(delta[pre]))
        trel = (t[win] - ts) / 1e9
        fit = fopdt_fit(trel, delta[win], y0, a1 - a0)
        res.append({"from_deg": a0, "to_deg": a1, "v_m_s": float(v), **{f"fit_{k}": v_ for k, v_ in fit.items()}})
    out = {"steps": res}
    if res:
        out["dead_time_s"] = pct([r["fit_dead_time_s"] for r in res if "fit_dead_time_s" in r], (50,))
        out["tau_s"] = pct([r["fit_tau_s"] for r in res if "fit_tau_s" in r], (50,))
    return out


# ------------------------------------------------------------------------------ reverse
def _sustained(cond: np.ndarray, n: int = 3) -> np.ndarray:
    """Indices where ``cond`` starts a run of at least ``n`` consecutive True (robust to noise spikes)."""
    c = cond.astype(int)
    if c.size < n:
        return np.flatnonzero(cond)
    run = np.convolve(c, np.ones(n, int), mode="valid") == n
    return np.flatnonzero(run)


def reverse(lidar: dict, read: dict, write: dict, cmd: dict, events: list[dict]) -> dict:
    t_l, d = front_distance(lidar)
    v_l = lidar_speed(t_l, d)
    t_del = delivered_times(cmd, write)
    res = []
    for i in range(1, len(cmd["t_ns"])):
        u0, u = float(cmd["speed"][i - 1]), float(cmd["speed"][i])
        if not (u < 0 <= u0) or not np.isfinite(t_del[i]):
            continue
        ts = t_del[i]
        te = cmd["t_ns"][i + 1] if i + 1 < len(cmd["t_ns"]) else ts + 2e9
        win = (t_l >= ts) & (t_l < te)
        if win.sum() < 8:
            continue
        trel, v = (t_l[win] - ts) / 1e9, v_l[win]
        v0 = float(np.nanmean(v_l[(t_l >= ts - 0.2e9) & (t_l < ts)])) if ((t_l >= ts - 0.2e9) & (t_l < ts)).any() else 0.0
        k_neg = _sustained(np.isfinite(v) & (v < min(v0, 0.0) - 150))  # relative: car may still roll back
        k_zero = _sustained(np.isfinite(v) & (v < 50))
        tail = trel > trel[-1] * 0.6
        rec = {"kind": "fwd_to_rev" if v0 > 150 else "stop_to_rev", "cmd_mm_s": u, "v_before_mm_s": v0,
               "t_until_stopped_s": float(trel[k_zero[0]]) if k_zero.size else None,
               "t_until_reverse_motion_s": float(trel[k_neg[0]]) if k_neg.size else None,
               "steady_reverse_mm_s": float(np.nanmedian(v[tail]))}
        if v0 > 150:
            early = (trel < 0.3) & np.isfinite(v)
            if early.sum() > 4:
                rec["brake_decel_m_s2"] = float(-np.polyfit(trel[early], v[early], 1)[0] / 1000)
            # floor-hit ghosts while pitching: close returns in the front +-45 deg
            R = lidar["ranges"][win][:, 360:721].astype(float)
            close = (valid_mask(R) & (R < 500)).sum(axis=1)
            R0 = lidar["ranges"][(t_l >= ts - 0.5e9) & (t_l < ts)][:, 360:721].astype(float)
            rec["front_close_returns_max"] = int(close.max())
            rec["front_close_returns_baseline"] = int((valid_mask(R0) & (R0 < 500)).sum(axis=1).max()) if len(R0) else None
        if read:
            ok = read["ok"].astype(bool)
            mf = ok & (read["t1_ns"] >= ts) & (read["t1_ns"] < te)
            rec["fork_reads_positive_in_reverse"] = bool(np.nanmedian(read["speed"][mf]) > 0) if mf.any() else None
        res.append(rec)
    return {"events": res}
