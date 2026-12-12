import numpy as np
import math
from pathlib import Path
from threading import RLock
from types import SimpleNamespace
import pytest

import pluto_swarm_planner.swarm_mission_node as mission_module
from pluto_rc_interface.geofence import FovGeofence, Room
from pluto_swarm_planner.core.math_utils import (min_jerk, separation_recovery_targets,
                                               wave_envelope, smooth_wave_angle,
                                               get_formation_slots, orbit_center_radius)
from pluto_swarm_planner.unified_planner import UnifiedSwarmPlanner
from pluto_swarm_planner.swarm_mission_node import SwarmMissionNode

GEOFENCE_YAML = Path(__file__).resolve().parents[3] / "control" / "pluto_rc_interface" / "config" / "geofence_arena.yaml"


def test_hybrid_preflight_requires_fresh_separated_pads():
    ids = [0, 1, 2, 3]
    node = SimpleNamespace(
        ids=ids, floor_locked=True, lock=RLock(), _now=lambda: 10.0,
        states={i: SimpleNamespace(state="IDLE", armed=False, link_ok=True, pose_valid=True) for i in ids},
        state_rx=dict.fromkeys(ids, 9.9), filtered_pose_stamps=dict.fromkeys(ids, 9.9),
        poses={0: (1.15, 1.25, 0.0), 1: (1.85, 1.25, 0.0),
               2: (1.15, 1.90, 0.03), 3: (1.85, 1.90, 0.03)},
        fence=None, takeoff_alt=0.60, d_safe=0.40, require_safety=True,
        safety=(SimpleNamespace(freeze=False, emergency_land=False), 9.9),
    )
    assert SwarmMissionNode._pad_fault(node) is None
    node.filtered_pose_stamps[3] = 9.4
    assert "pluto_3 needs a fresh filtered pose" in SwarmMissionNode._pad_fault(node)
    node.filtered_pose_stamps[3] = 9.9
    node.poses[3] = (1.20, 1.90, 0.03)
    assert "pluto_2 and pluto_3 pads are closer" in SwarmMissionNode._pad_fault(node)
    node.poses[3] = (1.85, 1.90, 0.03)
    node.poses[0] = (0.50, 1.25, 0.0)
    node.poses[1] = (2.43, 1.25, 0.03)
    assert SwarmMissionNode._pad_fault(node) is None
    node.poses[1] = (2.50, 1.25, 0.03)
    assert SwarmMissionNode._pad_fault(node) is None
    node.poses[1] = (2.53, 1.25, 0.03)
    assert "pluto_0 and pluto_1 pads are 2.03 m apart (limit 2.00 m)" in SwarmMissionNode._pad_fault(node)


def test_hybrid_takeoff_requests_landing_when_virtual_odometry_freezes():
    reason = "fused odometry unavailable or stale for [2, 3]"
    errors = []
    node = SimpleNamespace(
        require_pad_poses=True, require_safety=True, _now=lambda: 10.0,
        _check_operator=lambda: None, get_logger=lambda: SimpleNamespace(error=errors.append),
        safety=(SimpleNamespace(freeze=True, emergency_land=False, reason=reason), 9.9),
    )
    with pytest.raises(mission_module.OperatorCommand, match="^land$"):
        SwarmMissionNode._check_takeoff(node)
    assert errors == [f"Stopping takeoff: {reason}"]


@pytest.mark.parametrize(("key", "in_progress", "action"), [
    (b"l", None, "land"),
    (b"d", None, "disarm"),
    (b"d", "land", "disarm"),
    (b"l", "land", None),
    (b"l", "disarm", None),
    (b"\x1b[D", None, None),
    (b"land", None, None),
])
def test_swarm_operator_keyboard(monkeypatch, key, in_progress, action):
    mission = SimpleNamespace(keyboard_fd=7, operator_action=in_progress, lock=RLock(),
                              remote_command=None, awaiting_start=False)
    monkeypatch.setattr(mission_module.select, "select", lambda *_: ([7], [], []))
    monkeypatch.setattr(mission_module.os, "read", lambda *_: key)
    if action is None:
        SwarmMissionNode._check_operator(mission)
    else:
        with pytest.raises(mission_module.OperatorCommand, match=f"^{action}$"):
            SwarmMissionNode._check_operator(mission)


@pytest.mark.parametrize("action", ["land", "disarm"])
def test_swarm_operator_calls_selected_service_for_each_drone(monkeypatch, action):
    called = []
    phases = []
    reports = []

    def client(service, drone_id):
        def call_async(_request):
            called.append((service, drone_id))
            result = SimpleNamespace(success=True, message="accepted")
            return SimpleNamespace(done=lambda: True, result=lambda: result)

        return SimpleNamespace(service_is_ready=lambda: True, call_async=call_async)

    mission = SimpleNamespace(
        ids=[0, 1], is_streaming=True,
        srv_land={i: client("land", i) for i in (0, 1)},
        srv_disarm={i: client("disarm", i) for i in (0, 1)},
        phase_pub=SimpleNamespace(publish=lambda msg: phases.append(msg.data)),
        get_logger=lambda: SimpleNamespace(warn=reports.append, info=reports.append, error=reports.append),
        wait_all_states=lambda *args, **kwargs: True,
        _check_operator=lambda: None,
    )
    monkeypatch.setattr(mission_module.rclpy, "ok", lambda: True)

    SwarmMissionNode._stop_flight(mission, action)

    assert called == [(action, 0), (action, 1)]
    assert phases == [action]
    assert not mission.is_streaming
    assert reports[-2:] == [f"pluto_0 {action}: accepted", f"pluto_1 {action}: accepted"]


def test_swarm_waits_for_touchdown_after_mixed_landing_responses(monkeypatch):
    touchdown_checks = []
    mission = SimpleNamespace(
        ids=[0, 1], is_streaming=True, srv_land={}, srv_disarm={},
        phase_pub=SimpleNamespace(publish=lambda _msg: None),
        get_logger=lambda: mission_module.rclpy.logging.get_logger("test_landing_responses"),
        wait_all_states=lambda state, **_kwargs: touchdown_checks.append(state) or True,
        _check_operator=lambda: None,
    )
    replies = {0: SimpleNamespace(success=True, message="landing"),
               1: SimpleNamespace(success=False, message="already disarmed")}
    monkeypatch.setattr(mission_module, "call_all_services", lambda *_args, **_kwargs: replies)

    SwarmMissionNode._stop_flight(mission, "land")

    assert touchdown_checks == ["IDLE"]


def test_wave_envelope():
    T = 15.0
    t_ramp = 2.0
    # At boundaries
    assert wave_envelope(0.0, T, t_ramp) == 0.0
    assert wave_envelope(T, T, t_ramp) == 0.0
    # Mid-wave
    assert wave_envelope(7.5, T, t_ramp) == 1.0
    # Monotonic ramp up and down
    t_up = np.linspace(0, t_ramp, 20)
    envs_up = [wave_envelope(t, T, t_ramp) for t in t_up]
    assert np.all(np.diff(envs_up) >= 0.0)


def test_smooth_wave_angle():
    T = 15.0
    t_ramp = 2.0
    omega = 0.4
    dt = 0.05
    times = np.arange(0, T + dt, dt)
    angles = np.array([smooth_wave_angle(t, T, t_ramp, omega) for t in times])
    omegas = np.diff(angles) / dt

    assert angles[0] == 0.0
    assert omegas[0] < 1e-4          # starts with 0 velocity
    assert omegas[-1] < 1e-4         # ends with 0 velocity
    assert np.isclose(omegas[len(omegas) // 2], omega, atol=1e-3)  # cruise at omega


def test_proximity_recovery_moves_an_indoor_pair_apart():
    fence = FovGeofence(camera_height=3.048, long_axis="x", room=Room(wall_margin=0.30))
    start = np.array([[-0.149, 0.0, 0.9], [0.149, 0.0, 0.9], [0.0, 0.34, 0.9]])
    targets = separation_recovery_targets(start, (0, 1), 0.30, 0.25, 0.40, fence)
    assert targets is not None
    assert np.linalg.norm(targets[0] - targets[1]) >= 0.42
    np.testing.assert_array_equal(targets[:, 2], start[:, 2])
    assert fence.audit(np.stack((start, targets), axis=1))[0]


def test_proximity_recovery_rejects_paths_below_the_hard_floor():
    fence = FovGeofence(room=Room(wall_margin=0.30))
    start = np.array([[0.0, 0.0, 0.9], [0.249, 0.0, 0.9]])
    assert separation_recovery_targets(start, (0, 1), 0.30, 0.25, 0.40, fence) is None


def test_mission_uses_measured_recovery_floor_and_rejects_missing_odometry():
    flying = SimpleNamespace(pose_valid=True, link_ok=True, state="FLYING")
    mission = SimpleNamespace(require_safety=True, _now=lambda: 10.0, lock=RLock(), ids=[0, 2],
                              states={0: flying, 2: flying}, state_rx={0: 10.0, 2: 10.0},
                              recovery_enabled=True, separation_floor=0.40)
    safety = SimpleNamespace(freeze=True, drone_a=0, drone_b=2, reason="pluto_0/pluto_2 0.49 m",
                             min_sep_m=0.52, min_sep_pred_m=0.49, emergency_land=False)
    assert SwarmMissionNode._stream_fault(mission, safety, 10.0) is None
    safety.min_sep_pred_m = 0.399
    assert SwarmMissionNode._stream_fault(mission, safety, 10.0) is None
    safety.min_sep_m = 0.399
    assert "recovery floor" in SwarmMissionNode._stream_fault(mission, safety, 10.0)
    safety.emergency_land = True
    safety.reason = "critical separation"
    assert SwarmMissionNode._stream_fault(mission, safety, 10.0) == safety.reason
    safety.emergency_land = False
    safety.drone_a = safety.drone_b = 0
    safety.reason = "fused odometry unavailable or stale"
    assert SwarmMissionNode._stream_fault(mission, safety, 10.0) == safety.reason


def test_mission_streams_recovery_targets_until_separation_is_restored(monkeypatch):
    clock = [1.0]
    poses = {0: np.array([-0.25, 0.0, 0.9]), 2: np.array([0.25, 0.0, 0.9])}
    commanded = {}
    phases = []
    notices = []
    yaw = SimpleNamespace(x=0.0, y=0.0, z=0.0, w=1.0)
    flying = SimpleNamespace(pose_valid=True, link_ok=True, state="FLYING",
                             pose=SimpleNamespace(orientation=yaw))
    safety = SimpleNamespace(freeze=True, drone_a=0, drone_b=2, reason="pluto_0/pluto_2 0.49 m",
                             min_sep_m=0.50, min_sep_pred_m=0.49)

    def publisher(drone_id):
        def publish(target):
            p = target.position
            commanded[drone_id] = np.array([p.x, p.y, p.z])
        return SimpleNamespace(publish=publish)

    fence = FovGeofence(camera_height=3.048, long_axis="x", room=Room(wall_margin=0.30))
    mission = SimpleNamespace(ids=[0, 2], states={0: flying, 2: flying}, state_rx={0: 1.0, 2: 1.0},
                              lock=RLock(), get_pose=poses.get, safety=(safety, 1.0), require_safety=True,
                              recovery_enabled=True, recovery_count=0, separation_floor=0.40,
                              recovery_clearance=0.55, recovery_distance=0.60,
                              fence=fence, dt=0.05, _now=lambda: clock[0],
                              phase_pub=SimpleNamespace(publish=lambda message: phases.append(message.data)),
                              get_logger=lambda: SimpleNamespace(warn=notices.append, info=notices.append),
                              get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(to_msg=lambda: None)),
                              pubs_target={i: publisher(i) for i in poses})
    mission._stream_fault = lambda msg, rx: SwarmMissionNode._stream_fault(mission, msg, rx)
    mission._check_operator = lambda: None

    def advance(dt):
        clock[0] += dt
        poses.update(commanded)
        separation = np.linalg.norm(poses[0] - poses[2])
        safety.min_sep_m = safety.min_sep_pred_m = separation
        safety.freeze = separation <= 0.60 or clock[0] < 2.1
        mission.safety = safety, clock[0]
        mission.state_rx = {i: clock[0] for i in poses}

    monkeypatch.setattr(mission_module.rclpy, "ok", lambda: True)
    monkeypatch.setattr(mission_module.time, "sleep", advance)
    assert SwarmMissionNode._recover_separation(mission) is None
    assert phases == ["recovery", "preflight"]
    assert poses[0][0] < -0.25 and poses[2][0] > 0.25
    assert np.linalg.norm(poses[0] - poses[2]) > 0.60


def test_all_planner_methods():
    t_w = math.tan(1.6001 / 2.0)
    t_h = t_w * 720 / 1280
    camera_fov = dict(xyz=(0.0, 0.0, 3.048), tan_half_x=t_w, tan_half_y=t_h,
                      marker_height=0.0272, margin=0.15)

    planner = UnifiedSwarmPlanner(num_drones=4, arena_L=3.0, arena_W=3.0, d_safe=0.20, dt=0.05,
                                  arena_center=(0, 0), ceiling=3.048, camera_fov=camera_fov)

    init_pos = np.array([
        [-0.146,  0.763, 1.0],
        [-0.878, -0.270, 1.0],
        [-0.137,  0.037, 1.0],
        [-0.349, -0.558, 1.0]
    ])

    for method in (1, 2, 3):
        for task in ('circle', 'line', 'orbit_center'):
            plan = planner.plan(method=method, task=task, center=(0, 0),
                                init_pos=init_pos, z_base=1.524, wave_amp=0.20)
            assert plan['safety']['is_safe'], f"Method {method} {task} failed safety: {plan['safety']}"
            assert plan['safety']['min_dist'] >= 0.20

            if task == 'line':
                xy = plan['traj'][:, plan['wave_start'], :2]
                hx, hy = planner.fov_half(1.524 + 0.20)
                dx, dy = np.ptp(xy, axis=0)
                assert dx > 0.0 and dy > 0.0
                assert dy / dx == pytest.approx(min(hy, 1.25) / min(hx, 1.25))

            # Velocity at end of wave must be zero (settled, no jerk into landing)
            vel = plan['vel']
            land_start = plan['traj'].shape[1] - int(3.0 * plan['time_scale'] / 0.05)
            v_wave_end = np.linalg.norm(vel[:, land_start - 1, :2], axis=1)
            assert np.all(v_wave_end < 0.01), f"Velocity at wave end not zero: {v_wave_end}"


def test_peak_tracking_error_ignores_landing_phase():
    node = SimpleNamespace(max_tracking_err={0: 0.0})
    record = lambda err, label: SwarmMissionNode._record_tracking_err(node, 0, err, label)
    record(0.05, "PART 1: transit")
    record(0.08, "PART 2: wave")
    record(0.30, "PART 3: landing")   # ground drift must not count
    assert node.max_tracking_err[0] == 0.08


def test_recovery_spreads_a_line_when_pair_only_retreat_squeezes_neighbours():
    fence = FovGeofence.from_yaml(GEOFENCE_YAML)
    start = np.array([[0.9, 1.5, 0.6], [1.4, 1.5, 0.6], [1.9, 1.5, 0.6], [2.5, 1.5, 0.6]])
    targets = separation_recovery_targets(start, (1, 2), 0.55, 0.25, 0.55, fence)
    assert targets is not None
    assert np.linalg.norm(targets[1] - targets[2]) >= 0.57
    for a in range(4):
        for b in range(a + 1, 4):
            assert np.linalg.norm(targets[a] - targets[b]) >= min(np.linalg.norm(start[a] - start[b]), 0.55) - 1e-6


def test_method2_z_slices_stay_inside_camera_fov():
    fence = FovGeofence.from_yaml(GEOFENCE_YAML)
    wide = math.tan(math.radians(fence.hfov_deg) / 2) * fence.shrink
    narrow = math.tan(math.radians(fence.vfov_deg) / 2) * fence.shrink
    tx, ty = (wide, narrow) if fence.long_axis == "x" else (narrow, wide)
    camera_fov = dict(
        xyz=(*fence.camera_xy, fence.camera_height),
        tan_half_x=tx,
        tan_half_y=ty,
        marker_height=fence.marker_height,
        margin=fence.margin,
    )
    planner = UnifiedSwarmPlanner(
        num_drones=4, arena_L=3.0, arena_W=3.0, d_safe=0.40, dt=0.05,
        arena_center=(1.5, 1.5), ceiling=3.048, camera_fov=camera_fov,
    )
    # Drone 0 is near the Y edge: inside camera FOV at 0.65 m, outside at 0.90 m.
    init_pos = np.array([
        [1.47, 0.42, 0.60],
        [1.50, 1.47, 0.60],
        [0.80, 1.50, 0.60],
        [2.10, 1.50, 0.60],
    ])
    assert fence.contains(1.47, 0.42, 0.65)
    assert not fence.contains(1.47, 0.42, 0.90)
    plan = planner.plan(method=2, task="circle", center=(1.5, 1.5), init_pos=init_pos,
                        z_base=0.60, wave_amp=0.20, time_scale=2.0)
    assert plan["safety"]["is_safe"], f"Method 2 failed safety: {plan['safety']}"
    assert planner.in_fov(plan["traj"].reshape(-1, 3)).all()
    assert fence.audit(plan["traj"], plan["labels"])[0]


def _arena_camera_fov(fence):
    wide = math.tan(math.radians(fence.hfov_deg) / 2) * fence.shrink
    narrow = math.tan(math.radians(fence.vfov_deg) / 2) * fence.shrink
    tx, ty = (wide, narrow) if fence.long_axis == "x" else (narrow, wide)
    return dict(xyz=(*fence.camera_xy, fence.camera_height), tan_half_x=tx, tan_half_y=ty,
                marker_height=fence.marker_height, margin=fence.margin)


def test_three_drone_circle_wave_fits_hybrid_safety_limits():
    fence = FovGeofence.from_yaml(GEOFENCE_YAML)
    center = (1.5, 1.5)
    planner = UnifiedSwarmPlanner(3, 3.0, 3.0, 0.55, arena_center=center, ceiling=3.048,
                                  camera_fov=_arena_camera_fov(fence), max_pair_span=1.30,
                                  wall_margin=fence.room.wall_margin)
    starts = np.array([[1.0730, 2.2489, 0.6456], [1.0885, 1.2570, 0.5603], [2.1911, 1.3365, 0.3546]])
    plan = planner.plan(task="circle", init_pos=starts, z_base=0.60, T_wave=34.0, time_scale=2.0)
    assert plan["safety"]["is_safe"], plan["safety"]
    assert fence.audit(plan["traj"], plan["labels"])[0]

    orbit = plan["traj"][:, np.array(plan["labels"]) == "PART 2: Orbiting Circle Wave Formation"]
    radii = np.linalg.norm(orbit[:, :, :2] - center, axis=2)
    np.testing.assert_allclose(radii, 0.55 * 1.5 / math.sqrt(3) + 0.10)
    ii, jj = np.triu_indices(3, k=1)
    gaps = np.linalg.norm(orbit[ii] - orbit[jj], axis=2)
    assert gaps.min() >= 0.55
    assert gaps.max() <= 1.30


def test_orbit_center_slots():
    slots = get_formation_slots(4, "orbit_center", center=(1.5, 1.5), z_base=0.6, d_safe=0.55,
                                arena_L=3.0, arena_W=3.0)
    assert slots[0] == pytest.approx([1.5, 1.5, 0.6])
    ring = np.linalg.norm(slots[1:, :2] - [1.5, 1.5], axis=1)
    assert ring == pytest.approx([0.65] * 3)
    ii, jj = np.triu_indices(3, k=1)
    assert np.linalg.norm(slots[1:][ii, :2] - slots[1:][jj, :2], axis=1) == pytest.approx([0.65 * math.sqrt(3)] * 3)
    # Radius floor max(0.60, d_safe) wins over a tighter cap.
    assert orbit_center_radius(4, 0.55, r_cap=0.40) == pytest.approx(0.60)
    with pytest.raises(ValueError):
        orbit_center_radius(1)


def test_orbit_center_hybrid_mission_is_safe_inside_arena_geofence():
    """Hybrid settings of swarm_mission_node: plan d_safe 0.55 (outside the 0.50 m repel radius),
    pair span <= 1.30 m, camera geofence from geofence_arena.yaml, Method 2 (default)."""
    fence = FovGeofence.from_yaml(GEOFENCE_YAML)
    planner = UnifiedSwarmPlanner(num_drones=4, arena_L=3.0, arena_W=3.0, d_safe=0.55, dt=0.05,
                                  arena_center=(1.5, 1.5), ceiling=3.048, camera_fov=_arena_camera_fov(fence),
                                  max_pair_span=1.30, wall_margin=fence.room.wall_margin)
    pads = np.array([[1.15, 1.25, 0.60], [1.85, 1.25, 0.60], [1.15, 1.90, 0.60], [1.85, 1.90, 0.60]])
    plan = planner.plan(method=2, task="orbit_center", center=(1.5, 1.5), init_pos=pads,
                        z_base=0.60, T_wave=15.0, wave_amp=0.20, time_scale=2.0)
    safety = plan["safety"]
    assert safety["is_safe"], safety
    assert safety["min_dist"] >= 0.55
    assert fence.audit(plan["traj"], plan["labels"])[0]
    assert plan["warnings"] == []

    wave = [k for k, label in enumerate(plan["labels"]) if label.startswith("PART 2")]
    assert plan["labels"][wave[0]] == "PART 2: Orbit-Center Wave Formation"
    traj, vel = plan["traj"], plan["vel"]
    assert np.linalg.norm(vel[:, wave[0]], axis=1).max() < 0.01
    assert np.linalg.norm(vel[:, wave[-1]], axis=1).max() < 0.01

    seg = traj[:, wave[0]:wave[-1] + 1]
    dist_to_center = np.linalg.norm(seg[:, :, :2] - [1.5, 1.5], axis=2)
    bouncer = int(np.argmin(dist_to_center[:, 0]))
    # Centre drone holds (cx, cy) and bounces +- wave_amp; the others orbit at R = 0.65 m.
    assert dist_to_center[bouncer].max() < 1e-9
    assert np.ptp(seg[bouncer, :, 2]) == pytest.approx(0.40, abs=0.01)
    ring = np.delete(dist_to_center, bouncer, axis=0)
    assert ring == pytest.approx(np.full(ring.shape, 0.65))
    ii, jj = np.triu_indices(4, k=1)
    assert np.linalg.norm(seg[ii] - seg[jj], axis=2).min() >= 0.55
    assert np.linalg.norm(seg[ii, :, :2] - seg[jj, :, :2], axis=2).max() <= 1.30


def test_explicit_formation_geometry_reaches_requested_slots_and_is_validated():
    fence = FovGeofence.from_yaml(GEOFENCE_YAML)
    center = (1.5, 1.5)
    planner = UnifiedSwarmPlanner(4, 3.0, 3.0, 0.55, arena_center=center, ceiling=3.048,
                                  camera_fov=_arena_camera_fov(fence), max_pair_span=1.30,
                                  wall_margin=fence.room.wall_margin, circle_radius=0.72,
                                  line_spacing=0.70, cohesion_start=2.0)
    pads = np.array([[1.15, 1.25, 0.60], [1.85, 1.25, 0.60],
                     [1.15, 1.90, 0.60], [1.85, 1.90, 0.60]])
    plan = planner.plan(task="circle_to_line", init_pos=pads, z_base=0.60, wave_amp=0.20, time_scale=2.0)
    assert plan["safety"]["is_safe"]
    circle = plan["traj"][:, plan["wave_start"], :2]
    np.testing.assert_allclose(np.linalg.norm(circle - center, axis=1), 0.72)
    line_step = plan["labels"].index("PART 2: Static Line Spatial Wave")
    line = plan["traj"][:, line_step, :2]
    i, j = np.triu_indices(4, 1)
    np.testing.assert_allclose(np.sort(np.linalg.norm(line[i] - line[j], axis=1)),
                               [0.70, 0.70, 0.70, 1.40, 1.40, 2.10])

    planner.cohesion_start = 1.40
    with pytest.raises(ValueError, match="trigger attraction"):
        planner.formation_options("circle", center, 0.60, 0.20)
    planner.line_spacing = 0.54
    with pytest.raises(ValueError, match="planned separation"):
        planner.formation_options("line", center, 0.60, 0.20)
    planner.line_spacing = 1.50
    with pytest.raises(ValueError, match="exceeds the flight area"):
        planner.formation_options("line", center, 0.60, 0.20)


@pytest.mark.parametrize("circle_duration", [15.0, 30.0])
def test_circle_to_line_runs_existing_line_wave_before_landing(circle_duration):
    fence = FovGeofence.from_yaml(GEOFENCE_YAML)
    planner = UnifiedSwarmPlanner(4, 3.0, 3.0, 0.55, arena_center=(1.5, 1.5), ceiling=3.048,
                                  camera_fov=_arena_camera_fov(fence), max_pair_span=1.30,
                                  wall_margin=fence.room.wall_margin)
    starts = np.array([[1.15, 1.25, 0.60], [1.85, 1.25, 0.60],
                       [1.15, 1.90, 0.60], [1.85, 1.90, 0.60]])
    plan = planner.plan(task="circle_to_line", init_pos=starts, z_base=0.60,
                        T_wave=circle_duration, time_scale=2.0)
    labels = plan["labels"]
    slide_start = next(i for i, label in enumerate(labels) if label.startswith("PART 1B"))
    np.testing.assert_allclose(np.unique(plan["traj"][:, slide_start, 2]), [0.65, 1.10])
    transition_start = labels.index("TRANSIT: Circle to Line")
    assert plan["line_start"] == transition_start
    line_start = labels.index("PART 2: Static Line Spatial Wave")
    land_start = labels.index("PART 3: Precision Minimum-Jerk Vertical Landing")
    transition = plan["traj"][:, transition_start:line_start + 1]
    line_wave = plan["traj"][:, line_start:land_start]
    expected_line = planner.p2.get_formation_slots("line", plan["center"], 0.60)

    assert plan["safety"]["is_safe"], plan["safety"]
    assert fence.audit(plan["traj"], labels)[0]
    assert labels[transition_start - 1] == "PART 2: Orbiting Circle Wave Formation"
    assert (transition_start - plan["wave_start"]) * planner.dt == pytest.approx(circle_duration)
    assert (land_start - line_start) * planner.dt == pytest.approx(15.0)
    np.testing.assert_allclose(transition[:, :, 2], 0.60)
    np.testing.assert_allclose(transition[:, -1], expected_line[plan["slot_idx"]])
    np.testing.assert_allclose(line_wave[:, :, :2], np.broadcast_to(line_wave[:, :1, :2], line_wave[:, :, :2].shape))
    assert np.ptp(line_wave[:, :, 2], axis=1).min() == pytest.approx(0.40, abs=0.01)
    for step in (transition_start, line_start, land_start):
        assert np.linalg.norm(plan["vel"][:, step], axis=1).max() < 0.01
    np.testing.assert_allclose(plan["traj"][:, -1, 2], 0.0)
