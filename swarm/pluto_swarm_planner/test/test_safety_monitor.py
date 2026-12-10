from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from pluto_swarm_planner import safety_monitor


@pytest.fixture
def monitor(monkeypatch):
    monkeypatch.setattr(safety_monitor.rclpy, "ok", lambda: True)
    monitor = SimpleNamespace(
        ids=[0, 1], now=10.0, odom={}, stale_s=0.5, min_z=0.15, horizon=0.3,
        critical_land_dist=0.25, freeze_dist=0.40, release_dist=0.40, release_hold=0.5,
        max_sep_dist=2.00, cohesion_release_dist=1.80, max_safety_vel=0.25,
        repel_gain=0.50, cohesion_gain=0.30, freeze=False, _clear_since=None,
        _line_until=-float("inf"), _cohesion_pairs=set(),
        pub=Mock(), vel_pubs={0: Mock(), 1: Mock()}, get_logger=Mock(),
    )
    monitor._now = lambda: monitor.now
    return monitor


def sample(monitor, distance, *, velocity=0.0):
    monitor.odom = {
        0: (monitor.now, (0.0, 0.0, 0.6), (0.0, 0.0, 0.0)),
        1: (monitor.now, (distance, 0.0, 0.6), (velocity, 0.0, 0.0)),
    }
    safety_monitor.SafetyMonitor._tick(monitor)
    state = monitor.pub.publish.call_args.args[0]
    velocities = [monitor.vel_pubs[i].publish.call_args.args[0].linear.x for i in monitor.ids]
    return state, velocities


def test_measured_emergency_repulsion_and_release(monitor):
    state, velocities = sample(monitor, 0.41, velocity=-1.0)
    assert state.min_sep_pred_m < 0.25
    assert not state.freeze
    assert velocities == [0.0, 0.0]

    state, velocities = sample(monitor, 0.30)
    assert state.freeze and not state.emergency_land
    assert velocities[0] < 0.0 < velocities[1]

    assert sample(monitor, 0.40)[0].freeze
    monitor.now += 0.5
    assert not sample(monitor, 0.40)[0].freeze

    state, velocities = sample(monitor, 0.25)
    assert state.emergency_land
    assert velocities == [0.0, 0.0]


def test_attraction_hysteresis_and_line_exemption(monitor):
    assert not sample(monitor, 1.90)[0].bring_closer
    state, velocities = sample(monitor, 2.00)
    assert state.bring_closer
    assert velocities[1] < 0.0 < velocities[0]
    assert sample(monitor, 1.90)[0].bring_closer
    assert not sample(monitor, 1.80)[0].bring_closer

    assert sample(monitor, 2.00)[0].bring_closer
    safety_monitor.SafetyMonitor._on_formation(monitor, SimpleNamespace(data="line"))
    state, velocities = sample(monitor, 2.10)
    assert not state.bring_closer
    assert velocities == [0.0, 0.0]

    state, velocities = sample(monitor, 0.30)
    assert state.freeze and velocities[0] < 0.0 < velocities[1]
