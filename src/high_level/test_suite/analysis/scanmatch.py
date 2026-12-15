"""Lidar odometry by scan-to-scan point-to-point ICP (offline, numpy + cKDTree).

Good enough at the speeds of the identification tests (< 2.5 m/s, 40 Hz) with
walls/objects within ~8 m. Gives yaw rate and forward speed independent of the
wheel fork, i.e. the ground truth for steering gain, servo lag and fork scale.
"""

from __future__ import annotations

import numpy as np
from scipy.spatial import cKDTree

from .io import beam_angles_rad, valid_mask


def to_points(ranges: np.ndarray, *, stride: int = 2, r_min_mm: float = 150, r_max_mm: float = 8000) -> np.ndarray:
    r = ranges.astype(np.float64)
    ang = beam_angles_rad(r.size)
    m = valid_mask(r) & (r > r_min_mm) & (r < r_max_mm)
    keep = np.zeros_like(m)
    keep[::stride] = True
    m &= keep
    rm = r[m] / 1000.0
    return np.stack([rm * np.cos(ang[m]), rm * np.sin(ang[m])], axis=1)


def _rot(th: float) -> np.ndarray:
    c, s = np.cos(th), np.sin(th)
    return np.array([[c, -s], [s, c]])


def line_normals(pts: np.ndarray, max_gap_m: float = 0.25) -> tuple[np.ndarray, np.ndarray]:
    """Unit normals of an angle-ordered point list from its neighbours; ok=False across gaps/edges."""
    n = len(pts)
    nrm = np.zeros_like(pts)
    ok = np.zeros(n, bool)
    if n < 3:
        return nrm, ok
    tan = np.empty_like(pts)
    tan[1:-1] = pts[2:] - pts[:-2]
    tan[0], tan[-1] = pts[1] - pts[0], pts[-1] - pts[-2]
    gap_prev = np.r_[np.inf, np.linalg.norm(np.diff(pts, axis=0), axis=1)]
    gap_next = np.r_[gap_prev[1:], np.inf]
    ok = (np.minimum(gap_prev, gap_next) < max_gap_m) & (np.maximum(np.where(np.isinf(gap_prev), 0, gap_prev),
                                                                     np.where(np.isinf(gap_next), 0, gap_next)) < max_gap_m)
    L = np.linalg.norm(tan, axis=1)
    ok &= L > 1e-6
    nrm[ok] = np.stack([-tan[ok, 1], tan[ok, 0]], axis=1) / L[ok, None]
    return nrm, ok


def icp(src: np.ndarray, dst: np.ndarray, init=(0.0, 0.0, 0.0), *, iters: int = 30, max_corr_m: float = 0.3,
        tree: cKDTree | None = None, normals: tuple[np.ndarray, np.ndarray] | None = None) -> tuple[np.ndarray, float, int]:
    """Point-to-line ICP (Gauss-Newton). Find (dx, dy, dth) such that ``R(dth) @ src + t ~ dst``.

    Point-to-line instead of point-to-point: with 0.25-0.5 deg beam spacing,
    point-to-point snaps to the sampled points and under-estimates motion
    (~5-10 % on yaw rate in tests), which would bias the steering gain.
    Returns (pose, rmse_m of point-to-line residuals, n_inliers).
    """
    tree = tree or cKDTree(dst)
    nrm, nok = normals if normals is not None else line_normals(dst)
    x, y, th = init
    rmse, n = np.inf, 0
    for k in range(iters):
        P = src @ _rot(th).T + (x, y)
        gate = max_corr_m * (1.0 if k < iters // 3 else 0.4)
        d, j = tree.query(P, distance_upper_bound=gate)
        ok = np.isfinite(d)
        ok[ok] &= nok[j[ok]]
        n = int(ok.sum())
        if n < 20:
            break
        A, B, N = P[ok], dst[j[ok]], nrm[j[ok]]
        r = np.einsum("ij,ij->i", N, A - B)
        J = np.stack([N[:, 0], N[:, 1], N[:, 0] * -A[:, 1] + N[:, 1] * A[:, 0]], axis=1)
        w = 1.0 / np.maximum(1.0, np.abs(r) / 0.05)  # Huber-like down-weighting
        H = (J * w[:, None]).T @ J + 1e-9 * np.eye(3)
        delta = -np.linalg.solve(H, (J * w[:, None]).T @ r)
        dx, dy, dth = delta
        th += dth
        x, y = _rot(dth) @ np.array([x, y]) + (dx, dy)
        rmse = float(np.sqrt(np.mean(r**2)))
        if abs(dth) < 1e-6 and np.hypot(dx, dy) < 1e-6:
            break
    return np.array([x, y, th]), rmse, n


def odometry(ranges: np.ndarray, t_ns: np.ndarray, *, stride: int = 2) -> dict:
    """Relative motion between consecutive scans, expressed in the *previous* scan frame.

    Returns arrays (length T, first sample zero): t_ns, dx, dy, dth (motion of the
    car between scans), x, y, th (integrated pose), v_fwd (m/s), yaw_rate (rad/s),
    rmse, inliers.
    """
    T = len(ranges)
    out = {k: np.zeros(T) for k in ("dx", "dy", "dth", "x", "y", "th", "v_fwd", "v_lat", "yaw_rate", "rmse", "inliers")}
    out["t_ns"] = np.asarray(t_ns, dtype=np.int64)
    prev = to_points(ranges[0], stride=stride)
    tree = cKDTree(prev) if len(prev) else None
    normals = line_normals(prev)
    guess = np.zeros(3)
    pose = np.zeros(3)
    for i in range(1, T):
        cur = to_points(ranges[i], stride=stride)
        if tree is None or len(cur) < 30:
            prev, tree, normals = cur, (cKDTree(cur) if len(cur) else None), line_normals(cur)
            continue
        # pose of current scan frame in previous frame: R cur + t = prev
        p, rmse, n = icp(cur, prev, init=guess, tree=tree, normals=normals)
        dt = (t_ns[i] - t_ns[i - 1]) / 1e9
        out["dx"][i], out["dy"][i], out["dth"][i] = p
        out["rmse"][i], out["inliers"][i] = rmse, n
        if dt > 0:
            out["v_fwd"][i] = p[0] / dt
            out["v_lat"][i] = p[1] / dt
            out["yaw_rate"][i] = p[2] / dt
        pose[:2] += _rot(pose[2]) @ p[:2]
        pose[2] += p[2]
        out["x"][i], out["y"][i], out["th"][i] = pose
        guess = p if rmse < 0.03 else np.zeros(3)
        prev, tree, normals = cur, cKDTree(cur), line_normals(cur)
    return out
