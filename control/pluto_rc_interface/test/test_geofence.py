import os

import pytest

from pluto_rc_interface.geofence import FovGeofence

CFG = os.path.join(os.path.dirname(__file__), "..", "config", "geofence_arena.yaml")


def test_doc01_numbers_without_margins():
    g = FovGeofence(camera_height=3.05, margin=0.0, shrink=1.0, marker_height=0.0, long_axis="y")
    hx, hy = g.half_extents(1.0)            # d = 2.05 m -> 2.89 x 1.63 m (doc 01 table)
    assert abs(2 * hy - 2.89) < 0.01 and abs(2 * hx - 1.63) < 0.01


def test_arena_config_radius_and_line():
    g = FovGeofence.from_yaml(CFG)
    assert g.camera_xy == (1.485, 1.458)
    assert g.room.center == (1.5, 1.5)
    assert g.max_circle_radius(1.2) == pytest.approx(0.873, abs=0.001)
    assert g.max_line_half_length(1.2) == pytest.approx(1.235)
    assert g.contains(1.5, 1.5, 1.2)
    assert g.contains(2.5, 1.5, 1.2)       # long axis is world x
    assert not g.contains(1.5, 2.5, 1.2)
    assert not g.contains(0.0, 0.0, 0.0)  # corner marker is outside the flight margin
    assert g.contains(2.72, 1.5, 0.75)
    assert not g.contains(2.73, 1.5, 0.75)


def test_clamp_and_margin():
    g = FovGeofence.from_yaml(CFG)
    x, y, z = g.clamp(5.0, -5.0, 3.0)
    assert z == g.z_limits()[1]
    assert g.margin_to_edge(x, y, z) >= -1e-9


def test_fov_from_intrinsics():
    g = FovGeofence.from_dict({"fx": 1360.5, "fy": 1360.5, "image_width": 1920, "image_height": 1080})
    assert abs(g.hfov_deg - 70.4) < 0.1 and abs(g.vfov_deg - 43.3) < 0.1


def test_audit_flags_outside_point():
    g = FovGeofence.from_yaml(CFG)
    ok, worst, msgs = g.audit([[(1.5, 1.5, 0.8), (1.5, 2.9, 0.8)]])
    assert not ok and worst < 0 and msgs


@pytest.mark.parametrize("x, vx, goal, inward", [(0.66, -0.4, 0.67, 1), (2.34, 0.4, 2.33, -1)])
def test_wall_guard_brakes_approach_and_keeps_tangential_feedforward(x, vx, goal, inward):
    room = FovGeofence.from_yaml(CFG).room
    target = 0.0 if vx < 0 else 3.0
    xy, feedforward, direction = room.guard_horizontal((target, 1.6), (vx, 0.2), (x, 1.5), (vx, 0.0), 0.3)
    assert xy == pytest.approx((goal, 1.6))
    assert feedforward == [0.0, 0.2]
    assert direction == [inward, 0]


def test_wall_guard_points_inward_from_outside_clearance():
    room = FovGeofence.from_yaml(CFG).room
    xy, feedforward, direction = room.guard_horizontal((3.0, 0.0), (0.4, -0.4), (2.76, 0.24), (0.0, 0.0), 0.3)
    assert xy == pytest.approx((2.57, 0.43))
    assert feedforward == [0.0, 0.0]
    assert direction == [-1, 1]
