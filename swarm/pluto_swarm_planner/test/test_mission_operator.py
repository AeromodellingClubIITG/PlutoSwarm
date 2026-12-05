"""The GCS mission command must parse, and the /swarm/* operator interface must stop or start the mission."""

import signal
from threading import RLock
from types import SimpleNamespace

import pytest

from pluto_rc_interface.gcs_config import MissionConfig, build_mission_cmd
from pluto_swarm_planner.swarm_mission_node import (OperatorCommand, SwarmMissionNode, _land_on_sigterm,
                                                    build_arg_parser)


def test_gcs_mission_command_matches_mission_cli():
    mission = MissionConfig(geofence="/tmp/fence.yaml", use_sim_time=True, proximity_slack=0.05)
    cmd = build_mission_cmd([3, 0, 1], mission)
    assert cmd[:4] == ["ros2", "run", "pluto_swarm_planner", "swarm_mission_node"]
    args = build_arg_parser().parse_args(cmd[4:])
    assert args.drone_ids == [3, 0, 1]
    assert (args.task, args.method, args.alt, args.wave_alt) == ("circle", 2, 0.6, 0.6)
    assert args.arena_center == [1.5, 1.5] and args.ceiling == pytest.approx(3.048)
    assert args.d_safe == pytest.approx(0.40) and args.proximity_slack == pytest.approx(0.05)
    assert args.geofence == "/tmp/fence.yaml"
    assert args.require_safety and args.require_pad_poses and args.use_sim_time and args.wait_start


def operator_node(**extra):
    node = SimpleNamespace(lock=RLock(), remote_command=None, operator_action=None, keyboard_fd=None,
                           awaiting_start=False, start_requested=False, require_pad_poses=True,
                           get_logger=lambda: SimpleNamespace(warn=lambda *_: None), **extra)
    return node


def call(node, name):
    cb = SwarmMissionNode._make_operator_cb(node, name)
    return cb(None, SimpleNamespace(success=None, message=""))


def test_remote_land_and_disarm_stop_the_mission():
    node = operator_node()
    assert call(node, "land").success
    with pytest.raises(OperatorCommand, match="land"):
        SwarmMissionNode._check_operator(node)
    SwarmMissionNode._check_operator(node)   # consumed

    # disarm is never downgraded by a later land, and escalates a landing in progress
    call(node, "disarm")
    call(node, "land")
    node.operator_action = "land"
    with pytest.raises(OperatorCommand, match="disarm"):
        SwarmMissionNode._check_operator(node)

    # a land during a landing is ignored
    call(node, "land")
    SwarmMissionNode._check_operator(node)


def test_remote_start_only_when_ready_and_preflight_passes():
    fault = ["Camera floor is not locked"]
    node = operator_node(_pad_fault=lambda: fault[0])
    res = call(node, "start")
    assert not res.success and "not waiting" in res.message
    node.awaiting_start = True
    res = call(node, "start")
    assert not res.success and "floor" in res.message and not node.start_requested
    fault[0] = None
    assert call(node, "start").success and node.start_requested


def test_sigterm_requests_landing_once():
    previous = signal.getsignal(signal.SIGTERM)
    try:
        with pytest.raises(KeyboardInterrupt):
            _land_on_sigterm(signal.SIGTERM, None)
        assert signal.getsignal(signal.SIGTERM) == signal.SIG_IGN
    finally:
        signal.signal(signal.SIGTERM, previous)
