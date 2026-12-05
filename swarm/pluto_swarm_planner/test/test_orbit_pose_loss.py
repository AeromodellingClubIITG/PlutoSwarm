from types import SimpleNamespace

import pytest

pytest.importorskip("rclpy")
from pluto_swarm_planner.orbit_mission_node import OrbitMissionNode  # noqa: E402


def mission(clock):
    flying = SimpleNamespace(state="FLYING", link_ok=True, pose_valid=True)
    node = SimpleNamespace(
        cfg=SimpleNamespace(require_safety=False, pose_loss_tolerance=1.0), ids=[0, 1],
        safety=None, safety_rx=0.0, states={0: flying, 1: SimpleNamespace(**vars(flying))},
        state_rx={0: 0.0, 1: 0.0}, pose_lost_since={0: None, 1: None}, events=[],
        _now=lambda: clock[0], _event=lambda text, level="info": node.events.append(text),
    )
    for i in node.ids:
        node.state_rx[i] = clock[0]
    return node


def test_mission_rides_out_a_short_camera_loss_and_aborts_a_long_one():
    clock = [100.0]
    node = mission(clock)
    node.states[1].pose_valid = False
    assert OrbitMissionNode._faults(node) is None
    clock[0] += 0.9
    node.state_rx = {0: clock[0], 1: clock[0]}
    assert OrbitMissionNode._faults(node) is None
    node.states[1].pose_valid = True          # pose back: the timer resets
    assert OrbitMissionNode._faults(node) is None
    node.states[1].pose_valid = False
    assert OrbitMissionNode._faults(node) is None   # timer restarts here
    clock[0] += 0.5
    node.state_rx = {0: clock[0], 1: clock[0]}
    assert OrbitMissionNode._faults(node) is None
    clock[0] += 0.6
    node.state_rx = {0: clock[0], 1: clock[0]}
    assert "lost camera tracking" in OrbitMissionNode._faults(node)


def test_mission_aborts_at_once_when_a_drone_leaves_flying():
    clock = [100.0]
    node = mission(clock)
    node.states[0].state = "LANDING"
    assert "left FLYING" in OrbitMissionNode._faults(node)
