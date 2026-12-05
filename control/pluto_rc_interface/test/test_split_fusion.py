from collections import deque
import json
from types import SimpleNamespace
from unittest.mock import Mock

from rclpy.time import Time
from sensor_msgs.msg import Imu

from pluto_rc_interface import fusion_process, rc
from pluto_rc_interface.controller import PositionController
from pluto_rc_interface.drone_manager import DroneManager
from pluto_rc_interface.fusion_process import FusionProcess


class FusionChannel:
    def __init__(self):
        self.incoming = deque()
        self.outgoing = []

    def recv(self, _size):
        if not self.incoming:
            raise BlockingIOError
        return self.incoming.popleft()

    def send(self, packet):
        self.outgoing.append(json.loads(packet))


def fusion_for_test(monkeypatch):
    clock = SimpleNamespace(wall=10_000_000_000, monotonic=2_000_000_000)
    monkeypatch.setattr(fusion_process, "time", SimpleNamespace(monotonic_ns=lambda: clock.monotonic))
    node = SimpleNamespace(
        declare_parameter=lambda name, default: SimpleNamespace(value=default),
        resolve_topic_name=lambda topic: "/" + topic,
        get_namespace=lambda: "/pluto_2",
        get_clock=lambda: SimpleNamespace(now=lambda: Time(nanoseconds=clock.wall)),
    )
    source = FusionProcess(node, imu_topic="imu", use_imu=True, msp_imu=True, pose_timeout=0.35)
    source.socket = FusionChannel()
    return source, clock


def queue_estimate(source, clock, camera_stamp=None, *, worker_imu=True):
    sample = [clock.monotonic, camera_stamp if camera_stamp is not None else clock.wall,
              clock.wall, [1.5, 1.45, 0.6], [0.0, 0.0, 0.0], 0.0, [0.0, 0.0, 0.0, 1.0],
              True, worker_imu, False, 0]
    source.socket.incoming.append(json.dumps(sample).encode())


def test_estimate_needs_recent_worker_and_camera_samples(monkeypatch):
    source, clock = fusion_for_test(monkeypatch)
    camera_stamp = clock.wall
    queue_estimate(source, clock)
    source.refresh()
    assert source.valid()

    clock.monotonic += 351_000_000
    assert not source.valid()

    clock.wall += 351_000_000
    queue_estimate(source, clock, camera_stamp)
    source.refresh()
    assert not source.valid()
    assert source.get()[3].header.stamp == Time(nanoseconds=clock.wall).to_msg()

    clock.monotonic += 1
    queue_estimate(source, clock)
    source.refresh()
    assert source.valid()

    # A late MSP IMU sample must not drop camera tracking: the worker EKF predicts without it.
    clock.monotonic += 1
    queue_estimate(source, clock, worker_imu=False)
    source.refresh()
    assert source.valid()


def test_worker_gaps_come_from_worker_send_stamps(monkeypatch):
    source, clock = fusion_for_test(monkeypatch)
    queue_estimate(source, clock)
    clock.monotonic += 33_000_000
    queue_estimate(source, clock)
    clock.monotonic += 400_000_000
    queue_estimate(source, clock)
    source.refresh()            # one drain sees all three: only the 0.4 s spacing is a worker gap
    gaps = source.drain_worker_gaps()
    assert len(gaps) == 1 and abs(gaps[0][1] - gaps[0][0] - 0.4) < 1e-6
    assert source.drain_worker_gaps() == []


def test_msp_imu_sample_can_cross_the_process_boundary(monkeypatch):
    source, clock = fusion_for_test(monkeypatch)
    msg = Imu()
    msg.header.stamp = Time(nanoseconds=clock.wall).to_msg()
    msg.orientation.w = 1.0
    msg.orientation_covariance[0] = -1.0
    msg.linear_acceleration.z = 9.8
    source.update_imu(msg)

    assert source.socket.outgoing == [
        ["imu", clock.wall, [0.0, 0.0, 0.0, 1.0], [0.0, 0.0, 9.8], False],
    ]
    assert source.imu_active()
    clock.monotonic += 201_000_000
    assert not source.imu_active()


def test_worker_pause_keeps_the_existing_neutral_then_land_policy(monkeypatch):
    source, clock = fusion_for_test(monkeypatch)
    queue_estimate(source, clock)
    source.refresh()
    assert source.valid()

    manager = SimpleNamespace(
        state="FLYING", ctrl=PositionController(), _tracking_ready=source.valid,
        _now=lambda: clock.monotonic * 1e-9, _pose_lost_since=None, _fw_land_sent=False,
        pose_timeout=0.35, pose_loss_land_s=0.6, pose_loss_descend=0.0, pose_loss_action="baro_land", land_speed=0.22, get_logger=Mock(),
    )
    manager._land_without_pose = DroneManager._land_without_pose.__get__(manager)

    clock.monotonic += 351_000_000
    DroneManager._fly(manager, None)
    assert manager.state == "FLYING"
    assert (manager.rcmd.roll, manager.rcmd.pitch, manager.rcmd.throttle, manager.rcmd.yaw) == (rc.RC_MID,) * 4

    clock.monotonic += 601_000_000
    DroneManager._fly(manager, None)
    assert manager.state == "LANDING"
    assert manager._baro_landing
