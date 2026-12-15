"""Lidar statistics: timing, noise, dropout, mixed pixels."""

from __future__ import annotations

import numpy as np

from .io import NO_ECHO_MM, VALID_MIN_MM, pct, scan_times_ns, unwrap_ms, valid_mask


def timing(lidar: dict) -> dict:
    """Scan period (sensor and host), gaps (Ethernet dropouts), transfer time, host delay jitter."""
    host = lidar["t_ns"].astype(np.int64)
    sens = unwrap_ms(lidar["sensor_ts_ms"])
    dh = np.diff(host) / 1e6
    ds = np.diff(sens).astype(float)
    med = float(np.median(ds)) if ds.size else float("nan")
    gaps = ds[ds > 1.5 * med]
    _, info = scan_times_ns(lidar)
    dur_s = (host[-1] - host[0]) / 1e9 if len(host) > 1 else 0.0
    return {
        "n_scans": int(len(host)),
        "duration_s": dur_s,
        "rate_hz": (len(host) - 1) / dur_s if dur_s > 0 else float("nan"),
        "sensor_period_ms": pct(ds),
        "host_period_ms": pct(dh),
        "missed_scans": int(np.sum(np.round(ds / med) - 1)) if ds.size else 0,
        "gaps": {"count": int(gaps.size), "total_ms": float(gaps.sum()), "max_ms": float(gaps.max()) if gaps.size else 0.0},
        "transfer_ms": pct((lidar["t_ns"] - lidar["t_first_ns"]) / 1e6),
        **info,
    }


def static_noise(lidar: dict, *, mixed_sigma_factor: float = 5.0) -> tuple[dict, dict]:
    """Per-beam temporal statistics of a *static* recording.

    Returns (summary, arrays). Range noise is measured per beam against its own
    temporal median, so it needs no ground truth; bias needs ``truth_mm``.
    """
    R = lidar["ranges"].astype(np.float64)  # (T, N)
    T, N = R.shape
    V = valid_mask(R)
    Rv = np.where(V, R, np.nan)
    valid_frac = V.mean(axis=0)
    med = np.nanmedian(Rv, axis=0)
    std = np.nanstd(Rv, axis=0)
    mad = np.nanmedian(np.abs(Rv - med), axis=0) * 1.4826
    err_codes, err_counts = np.unique(R[(R < VALID_MIN_MM)], return_counts=True)
    no_echo = float((R >= NO_ECHO_MM).mean())

    # sigma vs range (robust sigma per beam, binned by the beam's median range)
    good = valid_frac > 0.8
    bins = np.array([0, 250, 500, 750, 1000, 1500, 2000, 3000, 4000, 6000, 8000, 12000, 30000], float)
    rows = []
    for lo, hi in zip(bins[:-1], bins[1:]):
        m = good & (med >= lo) & (med < hi)
        if m.sum() >= 5:
            rows.append({"r_lo_mm": lo, "r_hi_mm": hi, "n_beams": int(m.sum()), "sigma_mad_mm": float(np.median(mad[m])),
                         "sigma_std_mm": float(np.median(std[m])), "dropout": float(1 - valid_frac[(med >= lo) & (med < hi)].mean())})
    fit = None
    if len(rows) >= 2:
        x = np.array([(r["r_lo_mm"] + r["r_hi_mm"]) / 2 for r in rows])
        y = np.array([r["sigma_mad_mm"] for r in rows])
        w = np.sqrt([r["n_beams"] for r in rows])
        b, a = np.polyfit(x, y, 1, w=w)
        fit = {"model": "sigma_mm = a + b * r_mm", "a": float(a), "b": float(b)}

    # mixed pixels / edges: beams whose temporal spread is far above the robust noise
    base = np.nanmedian(mad[good]) if good.any() else np.nan
    spread = np.nanpercentile(Rv, 95, axis=0) - np.nanpercentile(Rv, 5, axis=0)
    mixed = good & (std > mixed_sigma_factor * base) & (spread > 50)
    # range jump between neighbours -> object edge; mixed pixels sit next to edges
    jump = np.abs(np.diff(med, prepend=med[0])) > 150

    out = {
        "n_scans": T,
        "n_beams": N,
        "valid_fraction_all": float(V.mean()),
        "no_echo_fraction": no_echo,
        "error_codes": {str(int(c)): int(n) for c, n in zip(err_codes, err_counts)},
        "beams_always_invalid": int((valid_frac == 0).sum()),
        "beams_intermittent": int(((valid_frac > 0) & (valid_frac < 0.99)).sum()),
        "sigma_global_mad_mm": float(base),
        "sigma_vs_range": rows,
        "sigma_fit": fit,
        "mixed_pixel_beams": int(mixed.sum()),
        "mixed_pixel_at_edges": int((mixed & (jump | np.roll(jump, 1) | np.roll(jump, -1))).sum()),
        "mixed_pixel_indices": np.flatnonzero(mixed).tolist()[:200],
    }
    if "intensity" in lidar:
        I = lidar["intensity"].astype(np.float64)
        Imed = np.median(I, axis=0)
        ib = np.percentile(Imed[good], [0, 20, 40, 60, 80, 100]) if good.any() else []
        irow = []
        for lo, hi in zip(ib[:-1], ib[1:]):
            m = good & (Imed >= lo) & (Imed <= hi)
            if m.sum() >= 5:
                irow.append({"i_lo": float(lo), "i_hi": float(hi), "sigma_mad_mm": float(np.median(mad[m])),
                             "dropout": float(1 - valid_frac[m].mean())})
        out["sigma_vs_intensity"] = irow
        # dropout as a function of intensity over *all* samples (where the beam had a median range)
        out["intensity_of_dropouts_p50"] = float(np.median(I[~V])) if (~V).any() else None
    arrays = {"median_mm": med, "std_mm": std, "mad_mm": mad, "valid_frac": valid_frac, "mixed": mixed}
    return out, arrays


def truth_check(arrays: dict, truth_mm: float, beam_deg: float = 0.0, half_width: int = 4) -> dict:
    i = int(round((beam_deg + 135.0) / 0.25))
    sl = slice(max(i - half_width, 0), i + half_width + 1)
    m = arrays["median_mm"][sl]
    return {"truth_mm": truth_mm, "beam_deg": beam_deg, "measured_mm": float(np.nanmedian(m)),
            "bias_mm": float(np.nanmedian(m) - truth_mm), "sigma_mm": float(np.nanmedian(arrays["mad_mm"][sl]))}


def plot_static(arrays: dict, path) -> None:
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    ang = -135 + 0.25 * np.arange(arrays["median_mm"].size)
    fig, ax = plt.subplots(3, 1, figsize=(11, 8), sharex=True)
    ax[0].plot(ang, arrays["median_mm"], lw=0.8)
    ax[0].set_ylabel("median range [mm]")
    ax[1].semilogy(ang, np.maximum(arrays["mad_mm"], 0.1), lw=0.8, label="robust sigma")
    ax[1].semilogy(ang, np.maximum(arrays["std_mm"], 0.1), lw=0.5, alpha=0.6, label="std")
    ax[1].scatter(ang[arrays["mixed"]], np.maximum(arrays["std_mm"][arrays["mixed"]], 0.1), c="r", s=8, label="mixed")
    ax[1].legend()
    ax[1].set_ylabel("sigma [mm]")
    ax[2].plot(ang, 1 - arrays["valid_frac"], lw=0.8)
    ax[2].set_ylabel("dropout fraction")
    ax[2].set_xlabel("beam angle [deg] (0 = front, + = left)")
    fig.tight_layout()
    fig.savefig(path, dpi=110)
    plt.close(fig)
