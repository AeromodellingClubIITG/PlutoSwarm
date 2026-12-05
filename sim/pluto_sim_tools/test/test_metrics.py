import math

import numpy as np

from pluto_sim_tools import metrics as M


def circle(n=4, r=0.4, z=0.8, rot=0.0):
    a = rot + 2 * np.pi * np.arange(n) / n
    return np.c_[r * np.cos(a), r * np.sin(a), np.full(n, z)]


def test_rigid_shift_is_not_shape_error():
    P = circle()
    shape, cen = M.kabsch_residual(P, P + [0.05, -0.02, 0.01])
    assert shape < 1e-9 and abs(np.linalg.norm(cen) - math.sqrt(0.0030)) < 1e-9


def test_distortion_is_shape_error():
    P = circle()
    Q = P.copy()
    Q[0, 0] += 0.1
    shape, _ = M.kabsch_residual(P, Q)
    assert shape > 0.02


def test_step_metrics_circle_and_line():
    P = circle()
    m = M.step_metrics(P, P, P)
    assert m["formation"] == "circle" and np.allclose(m["radius_err"], 0) and np.allclose(m["spacing_err_deg"], 0)
    assert m["within_tol"].all() and abs(m["min_sep"] - 0.4 * math.sqrt(2)) < 1e-9
    L = np.c_[np.zeros(4), np.linspace(-0.75, 0.75, 4), np.full(4, 0.8)]
    T = L + [[0.03, 0, 0], [-0.03, 0, 0], [0.03, 0, 0], [-0.03, 0, 0]]
    m = M.step_metrics(L, L, T)
    rms = float(np.sqrt((m["line_dev"] ** 2).mean()))
    assert m["formation"] == "line" and 0.015 < rms <= 0.03 + 1e-9   # best-fit line tilts towards the zigzag


def test_wave_fit():
    t = np.linspace(0, 10, 500)
    zd = 0.8 + 0.2 * np.sin(1.8 * t)
    zt = 0.8 + 0.15 * np.sin(1.8 * t - math.radians(20))
    w = M.wave_errors(t, zd, zt)
    assert abs(w["omega"] - 1.8) < 0.02 and abs(w["amp_err"] + 0.05) < 0.005 and abs(w["phase_err_deg"] + 20) < 1.0
