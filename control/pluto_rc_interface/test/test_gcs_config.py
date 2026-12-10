"""Tests for Pluto GCS GUI configuration, validation, YAML I/O, and command building."""

from pathlib import Path

import pytest

from pluto_rc_interface.gcs_config import (
    LaunchConfig,
    MissionConfig,
    RealDroneConfig,
    VirtualDroneConfig,
    build_mission_cmd,
    default_config_paths,
    load_initial_state,
    load_safety_thresholds,
    validate_fleet,
    write_configured_yamls,
)
from pluto_rc_interface.gcs_ops import SafetyThresholds


def test_validate_fleet_defaults_ok():
    real = [RealDroneConfig(0, "192.168.0.101"), RealDroneConfig(1, "192.168.0.102")]
    virt = [VirtualDroneConfig(2), VirtualDroneConfig(3)]
    ok, errs = validate_fleet(real, virt, [6, 5, 7, 4])
    assert ok, errs


def test_validate_fleet_rejects_arena_marker_conflict():
    real = [RealDroneConfig(6, "192.168.0.101")]
    virt = [VirtualDroneConfig(2)]
    ok, errs = validate_fleet(real, virt, [6, 5, 7, 4])
    assert not ok
    assert any("arena floor marker" in e for e in errs)

    real = [RealDroneConfig(0, "192.168.0.101")]
    virt = [VirtualDroneConfig(4)]
    ok, errs = validate_fleet(real, virt, [6, 5, 7, 4])
    assert not ok
    assert any("arena floor marker" in e for e in errs)


def test_validate_fleet_ranges_and_duplicates():
    # 0 real + 0 virtual rejected
    ok, _ = validate_fleet([], [], [6, 5, 7, 4])
    assert not ok

    # 5 real rejected
    real_5 = [RealDroneConfig(i, f"192.168.0.{100 + i}") for i in range(5)]
    ok, _ = validate_fleet(real_5, [], [6, 5, 7, 4])
    assert not ok

    # 7 virtual rejected
    virt_7 = [VirtualDroneConfig(i) for i in [0, 1, 2, 3, 8, 9, 10]]
    ok, _ = validate_fleet([], virt_7, [6, 5, 7, 4])
    assert not ok

    # 4 real + 6 virtual allowed (IDs avoiding 6,5,7,4)
    real_4 = [RealDroneConfig(i, f"192.168.0.{100 + i}") for i in [0, 1, 2, 3]]
    virt_6 = [VirtualDroneConfig(i) for i in [8, 9, 10, 11, 12, 13]]
    ok, errs = validate_fleet(real_4, virt_6, [6, 5, 7, 4])
    assert ok, errs

    # Invalid IPv4 rejected
    ok, errs = validate_fleet([RealDroneConfig(0, "999.1.1.1")], [], [6, 5, 7, 4])
    assert not ok
    assert any("Invalid IPv4" in e for e in errs)

    # Duplicate ID between real and virtual rejected
    ok, errs = validate_fleet([RealDroneConfig(2, "192.168.0.101")], [VirtualDroneConfig(2)], [6, 5, 7, 4])
    assert not ok
    assert any("Duplicate ArUco ID" in e for e in errs)


def test_load_and_write_yamls_and_mission_cmd(tmp_path):
    paths = default_config_paths()
    real = [RealDroneConfig(0), RealDroneConfig(1)]
    virt = [VirtualDroneConfig(2), VirtualDroneConfig(3)]
    mission = MissionConfig(task="circle_to_line", circle_radius=0.72, line_spacing=0.70)
    safety = SafetyThresholds(critical_land_dist=0.28, freeze_dist=0.44, release_dist=0.44,
                              max_sep_dist=2.10, cohesion_release_dist=1.85)
    written = write_configured_yamls(tmp_path, paths, real, virt, [6, 5, 7, 4], LaunchConfig(),
                                     safety_thresholds=safety, mission=mission)
    saved_paths = {**paths, **written}
    real, virt, arena, launch_cfg, mission_cfg = load_initial_state(saved_paths)
    assert len(real) == 2
    assert len(virt) == 2
    assert arena == [6, 5, 7, 4]
    assert mission_cfg.task == "circle"
    assert mission_cfg.alt == 0.60
    assert mission_cfg.circle_radius == 0.72
    assert mission_cfg.line_spacing == 0.70
    assert load_safety_thresholds(saved_paths) == safety

    mission_cfg.task = "circle_to_line"
    cmd = build_mission_cmd([0, 1, 2, 3], mission_cfg, safety)
    for flag, value in {"--circle-radius": "0.72", "--line-spacing": "0.7", "--critical-land-dist": "0.28",
                        "--freeze-dist": "0.44", "--release-dist": "0.44", "--max-sep-dist": "2.1"}.items():
        assert cmd[cmd.index(flag) + 1] == value
    assert "--require-safety" in cmd
    assert "--require-pad-poses" in cmd


def test_wait_start_geofence_and_thresholds():
    from pluto_rc_interface.gcs_config import build_hybrid_launch_cmd, load_safety_thresholds

    paths = default_config_paths()
    assert "--wait-start" in build_mission_cmd([0, 1], MissionConfig())
    assert "--wait-start" not in build_mission_cmd([0, 1], MissionConfig(wait_start=False))

    gen = {"hardware_config": Path("h.yaml"), "sim_config": Path("s.yaml"), "camera_config": Path("c.yaml")}
    cmd = build_hybrid_launch_cmd(gen, paths, LaunchConfig(), True, geofence="/tmp/fence.yaml")
    assert "geofence:=/tmp/fence.yaml" in cmd
    assert f"geofence:={paths['geofence']}" in build_hybrid_launch_cmd(gen, paths, LaunchConfig(), True)

    t = load_safety_thresholds(paths)
    assert (t.critical_land_dist, t.freeze_dist, t.release_dist) == (0.25, 0.40, 0.40)


def test_mission_cmd_accepts_orbit_center_and_rejects_unknown_tasks():
    from pluto_rc_interface.gcs_config import MISSION_TASKS

    assert list(MISSION_TASKS) == ["circle", "line", "orbit_center", "circle_to_line"]
    cmd = build_mission_cmd([0, 1, 2, 3], MissionConfig(task="orbit_center"))
    assert cmd[cmd.index("--task") + 1] == "orbit_center"
    with pytest.raises(ValueError, match="Unknown mission task"):
        build_mission_cmd([0, 1, 2, 3], MissionConfig(task="square"))
