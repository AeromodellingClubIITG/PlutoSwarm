import math

import numpy as np
import pytest

from pluto_swarm_planner.core.orbit_core import (
    choose_entry_angle, circle_point, fence_radius, min_pair_separation, omega_limit,
    opposition_error, orbit_setpoints, plan_transit, radius_target, rate_limit,
    required_radius, speed_governor,
)

C = (1.5, 1.5)


def test_entry_angle_sends_each_drone_to_nearest_slot():
    # A left of centre, B right of centre -> A enters at 180 deg, B at 0 deg
    th, _ = choose_entry_angle((0.5, 1.5, 0.6), (2.5, 1.5, 0.6), C, 0.45)
    assert math.isclose(math.degrees(th), 180.0, abs_tol=1.0)
    # swapped starting sides -> swapped slots, no crossing
    th, _ = choose_entry_angle((2.5, 1.5, 0.6), (0.5, 1.5, 0.6), C, 0.45)
    assert math.isclose(math.degrees(th) % 360.0, 0.0, abs_tol=1.0)


def test_transit_direct_when_paths_do_not_cross():
    plan, sep = plan_transit((0.5, 1.5, 0.6), (2.5, 1.5, 0.6),
                             (1.05, 1.5, 0.6), (1.95, 1.5, 0.6), clearance=0.58, dz=0.25)
    assert plan == "direct" and sep >= 0.58


def test_transit_uses_height_split_when_paths_cross():
    # Both drones start on the same side; their straight paths pass close to each other
    a, b = np.array([1.0, 0.6, 0.6]), np.array([1.3, 0.6, 0.6])
    ga, gb = np.array([1.5, 1.0, 0.6]), np.array([1.5, 1.4, 0.6])
    assert min_pair_separation(a, ga, b, gb) < 0.58
    plan, sep = plan_transit(a, b, ga, gb, clearance=0.40, dz=0.40)
    assert plan == "z_slice" and sep >= 0.40
    # a height split too small to help -> refuse rather than fly
    plan, _ = plan_transit(a, b, ga, gb, clearance=0.58, dz=0.05)
    assert plan is None


def test_required_radius_grows_with_tracking_error():
    assert required_radius(0.50, 0.08, 0.0, 0.0) == pytest.approx(0.29)
    assert required_radius(0.50, 0.08, 0.10, 0.10) == pytest.approx(0.39)


def test_radius_target_and_feasibility():
    assert radius_target(0.45, 0.29, 0.30, 0.58) == (0.45, True)
    assert radius_target(0.45, 0.50, 0.30, 0.58) == (0.50, True)   # grown for safety
    r, ok = radius_target(0.45, 0.70, 0.30, 0.58)                   # cannot be satisfied
    assert r == 0.58 and not ok


def test_fence_radius():
    r = fence_radius(C, room_center=C, room_half=(1.07, 1.07), cam_center=C, cam_half=(0.9, 0.6))
    assert r == pytest.approx(0.6)


def test_rate_limit():
    assert rate_limit(0.40, 0.50, 0.05, 0.1) == pytest.approx(0.405)
    assert rate_limit(0.40, 0.401, 0.05, 0.1) == pytest.approx(0.401)


def test_omega_limit_respects_speed_and_accel():
    w = omega_limit(0.5, v_tan_max=0.25, a_cen_max=0.25)
    assert 0.5 * w <= 0.25 + 1e-9 and 0.5 * w * w <= 0.25 + 1e-9


def test_speed_governor():
    assert speed_governor(0.05, 0.12, 0.30) == 1.0
    assert speed_governor(0.21, 0.12, 0.30) == pytest.approx(0.5)
    assert speed_governor(0.40, 0.12, 0.30) == 0.0


def test_setpoints_are_diametric_and_tangent():
    (pa, va, _), (pb, vb, _) = orbit_setpoints(C, 0.45, 0.0, 0.3, 0.4, 0.6)
    assert math.dist(pa[:2], pb[:2]) == pytest.approx(0.9)
    assert opposition_error(pa, pb, C) == pytest.approx(0.0, abs=1e-9)
    # velocity is perpendicular to the radius and has magnitude R*w
    ra = np.array(pa[:2]) - np.array(C)
    assert abs(np.dot(ra, va[:2])) < 1e-9
    assert np.linalg.norm(va[:2]) == pytest.approx(0.45 * 0.4)
    assert circle_point(C, 0.45, 0.3) == pytest.approx(np.array(pa[:2]))
