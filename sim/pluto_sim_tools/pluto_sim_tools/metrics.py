"""
Formation metrics (doc 04 section 4). Pure numpy, shared by the evaluator node and offline analysis.
"""
import math

import numpy as np


def kabsch_residual(P_des, P_true):
    """P_*: (N,3). Rigid best fit desired->true (no scaling). Returns (shape RMS, centroid offset (3,))."""
    cd, ct = P_des.mean(0), P_true.mean(0)
    A, B = P_des - cd, P_true - ct
    U, _, Vt = np.linalg.svd(A.T @ B)
    D = np.diag([1, 1, np.sign(np.linalg.det(Vt.T @ U.T))])
    R = Vt.T @ D @ U.T
    res = B - (R @ A.T).T
    return float(np.sqrt((res ** 2).sum(1).mean())), ct - cd


def is_line(P_des, tol=0.02):
    """True if the desired xy positions are collinear (line formation)."""
    xy = P_des[:, :2] - P_des[:, :2].mean(0)
    if len(xy) < 3:
        return True
    s = np.linalg.svd(xy, compute_uv=False)
    return s[1] < tol * max(1e-9, s[0])


def step_metrics(p_des, p_est, p_true, tol=0.10):
    """All arrays (N,3). Returns a dict of per-drone arrays and formation scalars for one time step."""
    e_tot = p_des - p_true
    m = {
        "e_track_xy": np.linalg.norm((p_des - p_est)[:, :2], axis=1),
        "e_track_z": np.abs((p_des - p_est)[:, 2]),
        "e_loc_xy": np.linalg.norm((p_est - p_true)[:, :2], axis=1),
        "e_loc_z": np.abs((p_est - p_true)[:, 2]),
        "e_tot_xy": np.linalg.norm(e_tot[:, :2], axis=1),
        "e_tot_z": np.abs(e_tot[:, 2]),
        "e_tot": np.linalg.norm(e_tot, axis=1),
    }
    m["within_tol"] = m["e_tot"] <= tol
    shape, cen = kabsch_residual(p_des, p_true)
    m["shape_rms"], m["centroid_off"] = shape, float(np.linalg.norm(cen))
    n = len(p_true)
    if n > 1:
        d = np.linalg.norm(p_true[:, None] - p_true[None], axis=2)
        m["min_sep"] = float(d[np.triu_indices(n, 1)].min())
    else:
        m["min_sep"] = math.inf
    if n >= 3 and is_line(p_des):
        c = p_true[:, :2].mean(0)
        _, _, vt = np.linalg.svd(p_true[:, :2] - c)
        normal = vt[1]
        m["line_dev"] = np.abs((p_true[:, :2] - c) @ normal)
        m["formation"] = "line"
    elif n >= 3:
        c = p_des[:, :2].mean(0)
        R = float(np.linalg.norm(p_des[:, :2] - c, axis=1).mean())
        rel = p_true[:, :2] - c
        m["radius_err"] = np.linalg.norm(rel, axis=1) - R
        ang = np.arctan2(rel[:, 1], rel[:, 0])
        order = np.argsort(ang)
        a = ang[order]
        gaps = np.diff(np.r_[a, a[0] + 2 * np.pi])
        m["spacing_err_deg"] = np.degrees(gaps - 2 * np.pi / n)
        m["formation"] = "circle"
        m["radius"] = R
    return m


def fit_sine(t, z, omegas=np.linspace(0.5, 4.0, 351)):
    """Best (omega, amplitude, phase, offset) for z(t) = c + A sin(omega t + phi) over an omega grid."""
    t = np.asarray(t, float)
    z = np.asarray(z, float)
    best = None
    for w in omegas:
        X = np.c_[np.sin(w * t), np.cos(w * t), np.ones_like(t)]
        coef, res, *_ = np.linalg.lstsq(X, z, rcond=None)
        r = float(((X @ coef - z) ** 2).sum())
        if best is None or r < best[0]:
            best = (r, w, coef)
    _, w, (a, b, c) = best
    return w, math.hypot(a, b), math.atan2(b, a), c


def wave_errors(t, z_des, z_true):
    """Phase (deg) and amplitude (m) errors of the true z wave vs the desired one (same omega)."""
    w, A_d, ph_d, _ = fit_sine(t, z_des)
    X = np.c_[np.sin(w * t), np.cos(w * t), np.ones_like(t)]
    (a, b, _), *_ = np.linalg.lstsq(X, z_true, rcond=None)
    A_t, ph_t = math.hypot(a, b), math.atan2(b, a)
    dph = math.degrees(math.atan2(math.sin(ph_t - ph_d), math.cos(ph_t - ph_d)))
    return {"omega": w, "amp_des": A_d, "amp_true": A_t, "amp_err": A_t - A_d, "phase_err_deg": dph}


def summarize(x):
    x = np.asarray(x, float)
    x = x[np.isfinite(x)]
    if x.size == 0:
        return {"rms": None, "p95": None, "max": None, "mean": None}
    return {"rms": float(np.sqrt((x ** 2).mean())), "p95": float(np.percentile(x, 95)),
            "max": float(x.max()), "mean": float(x.mean())}
