import threading
import time
import math
from types import MethodType, SimpleNamespace
from unittest.mock import Mock

from custom_msgs.msg import PlutoMsg
from pluto_interfaces.msg import DroneState
from pluto_msp import protocol
from pluto_msp.client import LinkStats
from rclpy.time import Time

from pluto_rc_interface import geofence, rc
from pluto_rc_interface.controller import PositionController, Setpoint
from pluto_rc_interface.drone_manager import DroneManager
from pluto_rc_interface.gcs import GroundStation


def manager_for_manual_test():
    manager = SimpleNamespace(
        _lock=threading.RLock(),
        AIRBORNE=DroneManager.AIRBORNE,
        TAKING_OFF=DroneManager.TAKING_OFF,
        OVERRIDE_BLOCK_FLAGS=DroneManager.OVERRIDE_BLOCK_FLAGS,
        pose=SimpleNamespace(tof_input="off", tof_timeout=0.25, valid=lambda: True, pose_relocks=0,
                             get=lambda: ((0.7, 0.9, 0.6), (0.0, 0.0, 0.0), 0.2, None),
                             update_baro=Mock()),
        client=SimpleNamespace(connected=True, send_rc=True, set_rc=Mock(), rx_frames=1,
                               disconnect_reason=None, telemetry=protocol.Telemetry()),
        ctrl=PositionController(),
        sp=Setpoint(x=1.5, y=1.5, z=0.9),
        state="FLYING",
        fence=None,
        _pose_relocks=0, _fw_land_sent=False, _baro_landing=False, _land_on_reconnect=False,
        _last_vel_cmd=object(), _last_target_rx=0.5, _last_cmd_t=0.4, _tel_age=0.0,
        msp_imu=False, msp_baro=False, telemetry_only=False, sim_time=False, cmd_timeout=0.5,
        now=1.0, tel=protocol.Telemetry(flight_flags=protocol.FSI_ARMED),
        get_logger=Mock(), _tof_seen_at=-math.inf,
    )
    manager._now = lambda: manager.now
    manager._tel = lambda: manager.tel
    for name in ("_clear_motion_commands", "_tracking_ready", "_hold_here", "_resume_hold", "_send",
                 "_handle_msp_interruption", "_z_blind", "_landing_range", "_land_if_outside_geofence",
                 "_start_tracked_landing"):
        setattr(manager, name, MethodType(getattr(DroneManager, name), manager))
    return manager


def test_manual_release_publishes_neutral_then_holds_current_pose():
    manager = manager_for_manual_test()
    # An override must leave the arming and altitude-hold switches under manager control.
    override = PlutoMsg(rc_roll=2000, rc_pitch=1500, rc_throttle=1500, rc_yaw=1500,
                        rc_aux3=rc.AUX3_RAW, rc_aux4=rc.ARM_OFF)
    DroneManager._on_rc_override(manager, override)
    DroneManager._control(manager)
    assert manager.state == "MANUAL"
    assert rc.RC_MID < manager.rcmd.roll < 2000
    assert manager.rcmd.aux3 == rc.AUX3_ALT_HOLD and manager.rcmd.aux4 == rc.ARM_ON
    assert manager._last_vel_cmd is None and manager._last_target_rx is None

    manager.now += 0.51
    DroneManager._control(manager)
    assert manager.state == "FLYING"
    assert (manager.sp.x, manager.sp.y, manager.sp.z, manager.sp.yaw) == (0.7, 0.9, 0.6, 0.2)
    assert manager.client.set_rc.call_args.args[:4] == (1500, 1500, 1500, 1500)


def test_manual_cannot_arm_and_link_loss_pauses_rc():
    manager = manager_for_manual_test()
    manager.tel.flight_flags = 0
    DroneManager._on_rc_override(manager, PlutoMsg(rc_roll=1500, rc_pitch=1500,
                                                   rc_throttle=1700, rc_yaw=1500, rc_aux4=rc.ARM_ON))
    assert manager.state == "FLYING"
    assert not hasattr(manager, "_override")

    manager.tel = None
    DroneManager._control(manager)
    assert manager.state == "DISCONNECTED"
    assert manager._land_on_reconnect
    assert not manager.client.send_rc
    manager.client.set_rc.assert_not_called()


def test_measured_geofence_breach_starts_controlled_landing():
    manager = manager_for_manual_test()
    manager.fence = geofence.FovGeofence(camera_xy=(0.7, 0.9))
    manager.rcmd = rc.RcCommand()
    manager._fly = Mock()
    DroneManager._control(manager)
    assert manager.state == "FLYING"

    manager.pose.get = lambda: ((2.5, 0.9, 0.6), (0.0, 0.0, 0.0), 0.2, None)
    DroneManager._control(manager)
    assert manager.state == "LANDING"
    assert manager._require_touchdown
    assert manager.sp.x == 2.5
    assert manager._last_vel_cmd is None
    manager._fly.assert_called_with(manager.tel)


def test_state_has_telemetry_before_camera_pose_initializes():
    manager = manager_for_manual_test()
    manager.get_clock = lambda: SimpleNamespace(now=lambda: Time(seconds=1))
    manager.drone_id = 2
    manager._tof_seen_at, manager._baro_seen_at = 0.97, 0.96
    manager.pose.tof_timeout = 0.2
    manager.pose.valid = lambda: False
    manager.pose.tof_active = lambda: False
    manager.pose.imu_active = lambda: True
    manager.rcmd = rc.RcCommand()
    manager.client.send_rc = False
    manager.pub_state = Mock()
    manager.tel = protocol.Telemetry(altitude_samples=1, alt_cm=53, vbat_mv=4030,
                                     tof_mm=515, baro_cm=51, baro_sample_ms=960)

    DroneManager._publish_state(manager)

    state = manager.pub_state.publish.call_args.args[0]
    assert state.link_ok and state.imu_active and not state.pose_valid and not state.rc_streaming
    assert math.isclose(state.tof_range_m, 0.515, abs_tol=1e-6)
    assert math.isclose(state.baro_alt_m, 0.51, abs_tol=1e-6)
    assert not state.tof_active


def test_gcs_reports_unknown_arm_status_without_live_msp():
    node = SimpleNamespace(
        height=0.60, manual=False, notice="",
        get_namespace=lambda: "/pluto_2",
        _live_state=lambda: DroneState(state="DISCONNECTED", link_ok=False),
    )

    lines = GroundStation.display(node)

    assert "arm status unknown" in lines[2]
    assert "disarmed" not in lines[2]


def test_gcs_manual_throttle_uses_manager_profile():
    state = DroneState(state="FLYING", link_ok=True, rc_streaming=True, armed=True,
                       rc_mid=1520, alt_hold_deadband=60)
    node = SimpleNamespace(manual=True, _live_state=lambda: state, override=Mock())
    GroundStation._move(node, (0, 0, 1, 0))
    command = node.override.publish.call_args.args[0]
    assert (command.rc_roll, command.rc_pitch, command.rc_yaw) == (1520, 1520, 1520)
    assert command.rc_throttle == 1835
    state.legacy_alt_hold = True
    GroundStation._move(node, (0, 0, 1, 0))
    assert node.override.publish.call_args.args[0].rc_throttle == 1600


def test_state_reports_msp_link_health():
    manager = manager_for_manual_test()
    manager.get_clock = lambda: SimpleNamespace(now=lambda: Time(seconds=1))
    manager.drone_id = 1
    manager._tof_seen_at = manager._baro_seen_at = 0.0
    manager.pose.tof_timeout = 0.2
    manager.pose.valid = manager.pose.tof_active = manager.pose.imu_active = lambda: False
    manager.rcmd = rc.RcCommand()
    manager.client.send_rc = False
    manager.pub_state = Mock()
    manager.tel = protocol.Telemetry(status_received_at=time.monotonic() - 0.1)
    manager.client.telemetry = manager.tel
    link = LinkStats(baseline_rtt_s=0.024, lost_replies=3, polls_skipped=7)

    DroneManager._publish_state(manager, link)
    state = manager.pub_state.publish.call_args.args[0]
    assert math.isclose(state.msp_rtt_ms, 24.0, abs_tol=1e-3)
    assert (state.msp_lost_replies, state.msp_polls_skipped) == (3, 7)
    assert 0.09 <= state.msp_status_age_s < 1.0

    DroneManager._publish_state(manager)   # no link stats (disconnected)
    state = manager.pub_state.publish.call_args.args[0]
    assert math.isnan(state.msp_rtt_ms) and math.isnan(state.msp_status_age_s)
