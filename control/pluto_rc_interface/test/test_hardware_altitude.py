import pytest
import math
import struct
from types import SimpleNamespace
from unittest.mock import Mock

from geometry_msgs.msg import PoseStamped
from rclpy.time import Time
from pluto_msp import protocol

from pluto_rc_interface.controller import PositionController, Setpoint
from pluto_rc_interface.drone_manager import DroneManager
from pluto_rc_interface.ekf import G_ACCEL
from pluto_rc_interface.pose_source import PoseSource


class BenchNode:
    seconds = 1.0

    def get_clock(self):
        return self

    def now(self):
        return Time(nanoseconds=round(self.seconds * 1e9))

    def declare_parameter(self, name, default):
        return SimpleNamespace(value="msp" if name == "tof.input" else default)

    def create_subscription(self, *_args):
        pass

    def create_publisher(self, *_args):
        return Mock()


def test_hardware_imu_and_tof_change_the_controller_estimate(monkeypatch):
    from pluto_rc_interface import drone_manager

    node = BenchNode()
    pose = PoseSource(node, subscribe_imu=False, imu_timeout=0.2)
    monitor = Mock()
    manager = SimpleNamespace(_msp_imu_at=0.0, get_clock=node.get_clock, pose=pose, pub_imu=monitor)
    monkeypatch.setattr(drone_manager.time, "monotonic", lambda: node.seconds)

    camera = PoseStamped()
    camera.header.stamp = node.now().to_msg()
    camera.pose.position.x = 0.5
    camera.pose.position.z = 0.7
    camera.pose.orientation.z = math.sin(0.25)
    camera.pose.orientation.w = math.cos(0.25)
    pose._pose_cb(camera)

    tel = protocol.Telemetry(heading_deg=75.0, acc=(0, 0, 512))
    for seconds in (1.04, 1.08):
        node.seconds = seconds
        tel.attitude_received_at = tel.imu_received_at = seconds
        DroneManager._update_msp_imu(manager, tel)
    DroneManager._update_msp_imu(manager, tel)
    assert monitor.publish.call_count == 2
    assert pose.imu_active()
    assert math.isclose(pose.get()[1][2], 0.0, abs_tol=1e-6)
    assert math.isclose(pose.get()[2], 0.5, abs_tol=1e-6)

    tel.acc = (0, 0, 560)
    tel.attitude_received_at = tel.imu_received_at = node.seconds = 1.12
    DroneManager._update_msp_imu(manager, tel)
    assert pose.get()[1][2] > 0.0
    assert math.isclose(monitor.publish.call_args.args[0].linear_acceleration.z, 560 * G_ACCEL / 512)

    controller = PositionController()
    target = Setpoint(x=0.5, z=0.75, yaw=0.5)
    before = controller.update(target, *pose.get()[:3], 0.04, integrate_z=False)[2]
    pose.update_msp_tof(810, 1.0, 0.80, node.now().to_msg())
    after = controller.update(target, *pose.get()[:3], 0.04, integrate_z=False)[2]
    assert pose.imu_active()
    assert math.isclose(pose.get()[0][2], 0.83)
    assert after < before

    assert protocol.decode_into(tel, protocol.MSP_PLUTO_BARO_ALTITUDE, struct.pack("<iI", 80, 1120))
    pose.update_firmware_altitude(tel.baro_cm / 100, None, node.seconds)
    node.seconds += 0.25
    before = pose.get()[0][2]
    pose.update_firmware_altitude(0.9, None, node.seconds)
    assert pose.get()[0][2] > before  # Pressure corrects height once ToF expires.


def test_rejected_camera_fixes_do_not_refresh_tracking():
    node = BenchNode()
    pose = PoseSource(node, timeout=0.15, publish_filtered=False)
    msg = PoseStamped()
    msg.pose.orientation.w = 1.0

    def camera(seconds, x):
        node.seconds = seconds
        msg.header.stamp = node.now().to_msg()
        msg.pose.position.x = x
        pose._pose_cb(msg)

    camera(1.0, 0.0)
    assert pose.valid()
    camera(1.1, 5.0)
    camera(1.2, 5.0)
    assert not pose.valid()
    assert pose.camera_stamp_ns == 1_000_000_000
    camera(1.3, 5.0)
    assert pose.valid()
    assert pose.camera_stamp_ns == 1_300_000_000
    assert pose.pose_relocks == 1


def test_touchdown_requires_fresh_samples_and_near_pad_clearance(monkeypatch):
    from pluto_rc_interface import drone_manager

    clock = SimpleNamespace(now=1.0)
    monkeypatch.setattr(drone_manager.time, "monotonic", lambda: clock.now)
    manager = SimpleNamespace(_now=lambda: clock.now, _landed_since=None, _tof_seen_at=1.0, _landing_pad_range=None,
                              tof_land_z=0.0, tof_land_hold=0.2, _tof_landed_since=None, land_z=0.07, land_vario=0.05, pose=SimpleNamespace(tof_timeout=0.25))
    manager._landing_range = lambda tel: DroneManager._landing_range(manager, tel)
    tel = protocol.Telemetry(altitude_received_at=1.0, tof_mm=200, tof_cosine=1.0)
    check = DroneManager._touchdown
    assert not check(manager, tel, 0.20, 0.0, 0.7)
    assert not check(manager, tel, 0.03, 0.0, 0.7)  # The fresh range still sees 20 cm of clearance.
    tel.tof_mm = 35
    assert not check(manager, tel, 0.03, 0.08, 0.7)
    assert not check(manager, tel, 0.03, 0.0, 0.7)
    clock.now = 1.8
    assert not check(manager, tel, 0.03, 0.0, 0.7)  # A frozen sample cannot finish the dwell.
    tel.altitude_received_at = clock.now
    assert not check(manager, tel, 0.03, 0.0, 0.7)
    clock.now = tel.altitude_received_at = 2.55
    assert check(manager, tel, 0.03, 0.0, 0.7)


def test_touchdown_uses_the_tof_range_measured_on_the_pad(monkeypatch):
    from pluto_rc_interface import drone_manager

    clock = SimpleNamespace(now=1.0)
    monkeypatch.setattr(drone_manager.time, "monotonic", lambda: clock.now)
    manager = SimpleNamespace(_now=lambda: clock.now, _landed_since=None, _tof_seen_at=1.0,
                              _landing_pad_range=0.08, tof_land_z=0.0, tof_land_hold=0.2,
                              _tof_landed_since=None, land_z=0.07, land_vario=0.05,
                              pose=SimpleNamespace(tof_timeout=0.20))
    manager._landing_range = lambda tel: DroneManager._landing_range(manager, tel)
    tel = protocol.Telemetry(altitude_received_at=1.0, tof_mm=110, tof_cosine=1.0)
    check = DroneManager._touchdown
    assert not check(manager, tel, 0.06, 0.0, 1.0)
    assert manager._landed_since is None

    tel.tof_mm = 83
    assert not check(manager, tel, 0.07, 0.0, 1.0)
    assert not check(manager, tel, 0.04, 0.06, 1.0)
    assert not check(manager, tel, 0.04, 0.0, 1.0)
    for step in range(1, 11):
        clock.now = manager._tof_seen_at = tel.altitude_received_at = 1.0 + 0.1 * step
        assert check(manager, tel, 0.04, 0.0, 1.0) == (step == 10)


def test_touchdown_disarms_from_tof_alone_while_drifting(monkeypatch):
    from pluto_rc_interface import drone_manager

    clock = SimpleNamespace(now=1.0)
    monkeypatch.setattr(drone_manager.time, "monotonic", lambda: clock.now)
    manager = SimpleNamespace(_now=lambda: clock.now, _landed_since=None, _tof_landed_since=None,
                              _tof_seen_at=1.0, _landing_pad_range=None, tof_land_z=0.07, tof_land_hold=0.2,
                              land_z=0.07, land_vario=0.05, pose=SimpleNamespace(tof_timeout=0.25))
    manager._landing_range = lambda tel: DroneManager._landing_range(manager, tel)
    check = DroneManager._touchdown
    tel = protocol.Telemetry(altitude_received_at=0.0, tof_mm=90, tof_cosine=1.0)    # stale baro, 9 cm
    assert not check(manager, tel, 0.5, 0.4, 0.7)
    tel.tof_mm = 65                                                                  # <= 7 cm, still drifting
    assert not check(manager, tel, 0.5, 0.4, 0.7)                                    # dwell starts
    clock.now = manager._tof_seen_at = 1.25
    assert check(manager, tel, 0.5, 0.4, 0.7)                                        # no speed/baro gate


def test_landing_timer_fallback_sets_deadline_from_height():
    clock = SimpleNamespace(now=10.0)
    manager = SimpleNamespace(_now=lambda: clock.now, _landing_deadline=None, land_speed=0.18,
                              land_timeout_margin=1.5, land_timeout_min_h=0.15, baro_land_z=0.10,
                              _landing_min_at=0.0, _baro_landed_since=None, _require_touchdown=False)
    check = DroneManager._landing_timed_out
    assert not check(manager, 0.0)                      # first tick: deadline = 10 + 0.15/0.18 + 1.5
    assert manager._landing_deadline == pytest.approx(10.0 + 0.15 / 0.18 + 1.5)
    clock.now = 12.3
    assert not check(manager, 0.0)
    clock.now = 12.4
    assert check(manager, 0.0)
    manager._require_touchdown = True
    assert not check(manager, 0.0)


def test_barometer_touchdown_needs_low_altitude_hold_and_min_descent_time(monkeypatch):
    from pluto_rc_interface import drone_manager

    clock = SimpleNamespace(now=10.0)
    monkeypatch.setattr(drone_manager.time, "monotonic", lambda: clock.now)
    manager = SimpleNamespace(_now=lambda: clock.now, _landing_deadline=None, land_speed=0.18,
                              land_timeout_margin=1.5, land_timeout_min_h=0.15, baro_land_z=0.10,
                              baro_land_hold=0.3, _landing_min_at=0.0, _baro_landed_since=None)
    DroneManager._landing_timed_out(manager, 0.46)       # started 46 cm up: min descent 0.6*0.36/0.18 = 1.2 s
    tel = protocol.Telemetry(altitude_received_at=10.0, alt_cm=8)
    assert not DroneManager._baro_touchdown(manager, tel)   # reads 8 cm but only just started
    clock.now = tel.altitude_received_at = 11.3
    assert not DroneManager._baro_touchdown(manager, tel)   # min time passed: dwell starts
    clock.now = tel.altitude_received_at = 11.7
    assert DroneManager._baro_touchdown(manager, tel)        # held 0.3 s <= 10 cm: disarm
    tel.alt_cm = 40
    assert not DroneManager._baro_touchdown(manager, tel)


def test_pose_loss_lowers_then_lands_if_pose_does_not_return():
    from pluto_rc_interface import rc

    clock = SimpleNamespace(now=100.0)
    landed = []
    manager = SimpleNamespace(
        _tracking_ready=lambda: False, _landed_since=None, _now=lambda: clock.now, _pose_lost_since=None,
        _pl_target=None, _pl_reached_at=None, state="FLYING", pose_loss_descend=0.20, pose_loss_rate=0.15,
        pose_loss_min_h=0.25, pose_loss_regain_s=2.0, pose_loss_land_s=3.0, pose_timeout=0.3,
        get_logger=lambda: SimpleNamespace(warn=lambda m: None, info=lambda m: None),
        ctrl=SimpleNamespace(profile=rc.DEFAULT_PROFILE, g=None), rcmd=None, _fw_land_sent=False,
        _land_without_pose=landed.append)
    tel = SimpleNamespace(alt_cm=60)
    fly = DroneManager._fly
    fly(manager, tel)                                    # lost at 0.60 m: target 0.40 m, descending
    assert manager._pl_target == pytest.approx(0.40)
    assert manager.rcmd.throttle < rc.RC_MID and not landed
    clock.now, tel.alt_cm = 101.0, 40                    # reached the lower height: wait for the pose
    fly(manager, tel)
    assert manager._pl_reached_at == 101.0 and manager.rcmd.throttle == rc.RC_MID and not landed
    clock.now = 102.5
    fly(manager, tel)
    assert not landed                                    # still within the 2 s regain window
    clock.now = 103.2
    fly(manager, tel)
    assert landed == ["pose source lost"]                # not regained: land
