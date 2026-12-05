from types import SimpleNamespace
from threading import RLock
from unittest.mock import Mock

import pytest

from pluto_rc_interface.drone_manager import DroneManager


def manager(mode, pad_range=None, clearance=None):
    return SimpleNamespace(takeoff_mode=mode, _takeoff_pad_range=pad_range,
                           _landing_range=lambda tel, **_: clearance)


def test_range_takeoff_climbs_on_tof_height_above_the_pad():
    tel = SimpleNamespace(alt_cm=40)
    height, source = DroneManager._takeoff_height(manager("range", 0.03, 0.45), tel)
    assert (height, source) == (pytest.approx(0.42), "ToF")


def test_range_takeoff_falls_back_to_firmware_altitude_while_tof_is_stale():
    tel = SimpleNamespace(alt_cm=40)
    assert DroneManager._takeoff_height(manager("range", 0.03, None), tel) == (0.40, "fw alt")


def test_takeoff_keeps_short_tof_readings_with_original_landing_range():
    m = SimpleNamespace(takeoff_mode="range", _takeoff_pad_range=0.02, _tof_seen_at=1.0,
                        _now=lambda: 1.0, pose=SimpleNamespace(tof_timeout=0.2))
    m._landing_range = DroneManager._landing_range.__get__(m)
    tel = SimpleNamespace(tof_mm=25, tof_cosine=1.0, alt_cm=40)
    assert m._landing_range(tel) is None
    assert DroneManager._takeoff_height(m, tel) == (pytest.approx(0.005), "ToF")


def test_baro_takeoff_ignores_tof():
    tel = SimpleNamespace(alt_cm=40)
    assert DroneManager._takeoff_height(manager("baro", 0.03, 0.45), tel) == (0.40, "fw alt")


def test_range_takeoff_holds_xy_from_the_ground_without_integrator_windup():
    from geometry_msgs.msg import PoseStamped
    from pluto_rc_interface import rc
    from pluto_rc_interface.controller import PositionController

    stamp = [0.0]

    def pose_get():
        msg = PoseStamped()
        stamp[0] += 0.04
        msg.header.stamp.sec, msg.header.stamp.nanosec = int(stamp[0]), int(stamp[0] % 1 * 1e9)
        return (1.30, 0.87, 0.03), (0.10, 0.0, 0.0), 0.0, msg   # 0.3 m +x of the pad, sliding +x

    m = SimpleNamespace(
        takeoff_mode="range", _takeoff_pad_range=0.03, _landing_range=lambda tel, **_: 0.05,
        state="TAKEOFF", _baro_target=0.60, baro_tol=0.05, takeoff_speed=0.12, ctrl=PositionController(),
        _tracking_ready=lambda: True, takeoff_xy_hold=True, pose=SimpleNamespace(get=pose_get),
        _takeoff_anchor=(1.00, 0.87, 0.0), _last_pose_stamp=None, rate_hz=50.0, fence=None,
        rcmd=rc.RcCommand.neutral(PositionController().profile), get_logger=Mock(),
        _landing_pad_z=0.03, takeoff_camera_tol=0.25, _z_grace_until=float("-inf"), _now=lambda: 0.0,
    )
    m._takeoff_height = DroneManager._takeoff_height.__get__(m)
    m._camera_takeoff_height = DroneManager._camera_takeoff_height.__get__(m)
    m._pose_step = DroneManager._pose_step.__get__(m)
    m._fenced_setpoint = DroneManager._fenced_setpoint.__get__(m)
    tel = SimpleNamespace(alt_cm=2, vario_cm_s=0)
    for _ in range(25):
        DroneManager._fly_baro(m, tel)
    assert m.rcmd.pitch < rc.RC_MID           # pitch back toward the pad (-x, nose along +x)
    assert m.rcmd.throttle > rc.RC_MID        # still climbing
    assert m.ctrl.ix == m.ctrl.iy == 0.0      # no integrator wind-up while on the floor


def takeoff_manager():
    from pluto_rc_interface.controller import PositionController

    m = SimpleNamespace(
        now=0.0, position=(1.0, 1.0, 0.0), tracking=True, takeoff_max_drift=0.20,
        ctrl=PositionController(), _lock=RLock(),
        AIRBORNE=DroneManager.AIRBORNE, TAKING_OFF=DroneManager.TAKING_OFF,
        _send=Mock(), get_logger=Mock(), pose_loss_action="baro_land", land_speed=0.18, takeoff_z_grace=1.0,
    )
    m._now = lambda: m.now
    m.pose = SimpleNamespace(get=lambda: (m.position, None, 0.0, None), valid=lambda: m.tracking)
    for name in ("_clear_motion_commands", "_start_takeoff", "_takeoff_fault", "_tracking_ready",
                 "_abort_takeoff", "_hold_here", "_land_without_pose", "_handle_msp_interruption"):
        setattr(m, name, getattr(DroneManager, name).__get__(m))
    m._start_takeoff(m.position, 0.0)
    m._baro_target = 0.6
    return m


def test_slow_climb_does_not_abort_takeoff():
    m = takeoff_manager()
    m.position, m.now = (1.0, 1.0, 0.02), 30.0
    assert m._takeoff_fault() is None


@pytest.mark.parametrize("tracking, position, message", [
    (True, (1.21, 1.0, 0.02), "drifted"),
    (False, (1.0, 1.0, 0.10), "tracking lost"),
])
def test_takeoff_abort_cancels_climb_and_starts_landing(tracking, position, message):
    from pluto_rc_interface import rc

    m = takeoff_manager()
    m.position, m.tracking = position, tracking
    fault = m._takeoff_fault()
    assert message in fault
    m._abort_takeoff(fault)
    assert m.state == "LANDING"
    assert m._baro_target is None
    assert m.rcmd.throttle == rc.RC_MID and m.rcmd.aux4 == rc.ARM_ON
    assert m._baro_landing is not tracking
    m._send.assert_called_once()


def test_takeoff_emergency_uses_abort_and_msp_loss_cancels_climb():
    m = takeoff_manager()
    DroneManager._on_swarm_safety(m, SimpleNamespace(emergency_land=True, reason="Takeoff separation"))
    assert m.state == "LANDING"
    assert m._baro_target is None

    m = takeoff_manager()
    m._handle_msp_interruption()
    assert m._land_on_reconnect
    assert m._baro_target is None


def baro_takeoff_manager(fw_alt_m, camera_z):
    from geometry_msgs.msg import PoseStamped
    from pluto_rc_interface import rc
    from pluto_rc_interface.controller import PositionController

    def pose_get():
        return (1.61, 2.15, camera_z), (0.0, 0.0, 0.0), 0.0, PoseStamped()

    m = SimpleNamespace(
        takeoff_mode="range", _takeoff_pad_range=None, _landing_range=lambda tel, **_: None,
        state="TAKEOFF", _baro_target=0.80, baro_tol=0.05, takeoff_speed=0.12, ctrl=PositionController(),
        _tracking_ready=lambda: True, takeoff_xy_hold=False, pose=SimpleNamespace(get=pose_get),
        _takeoff_anchor=(1.61, 2.17, 0.0), _last_pose_stamp=None, rate_hz=50.0, fence=None,
        rcmd=rc.RcCommand.neutral(PositionController().profile), get_logger=Mock(),
        _landing_pad_z=0.03, takeoff_camera_tol=0.25, _now=lambda: 0.0, acquire_timeout=15.0,
        _z_grace_until=float("-inf"),
        _fw_land_sent=False, _pose_lost_since=None,
    )
    for name in ("_takeoff_height", "_camera_takeoff_height"):
        setattr(m, name, getattr(DroneManager, name).__get__(m))
    return m, SimpleNamespace(alt_cm=round(fw_alt_m * 100), vario_cm_s=0)


def test_firmware_altitude_spike_does_not_end_takeoff_while_camera_sees_the_floor():
    # 18:12 hardware run: fw alt jumped 0.10 -> 0.79 m in 0.3 s while the camera saw z = 0.12.
    from pluto_rc_interface import rc

    m, tel = baro_takeoff_manager(0.79, 0.12)
    DroneManager._fly_baro(m, tel)
    assert m.state == "TAKEOFF"
    assert m.rcmd.throttle > rc.RC_MID


def test_takeoff_completes_when_camera_confirms_height():
    m, tel = baro_takeoff_manager(0.79, 0.70)
    DroneManager._fly_baro(m, tel)
    assert m.state == "FLYING"


def test_takeoff_stops_climbing_when_camera_sees_overshoot():
    m, tel = baro_takeoff_manager(0.40, 1.20)
    DroneManager._fly_baro(m, tel)
    assert m.state == "FLYING"
