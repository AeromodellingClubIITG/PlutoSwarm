import math
from types import SimpleNamespace
from unittest.mock import Mock

from geometry_msgs.msg import PoseStamped
from rclpy.time import Time
from sensor_msgs.msg import Imu

from pluto_rc_interface.ekf import G_ACCEL
from pluto_rc_interface.pose_source import PoseSource


class BenchNode:
    def __init__(self, **params):
        self.seconds = 1.0
        self.params = {"tof.input": "msp", **params}

    def get_clock(self):
        return self

    def now(self):
        return Time(nanoseconds=round(self.seconds * 1e9))

    def declare_parameter(self, name, default):
        return SimpleNamespace(value=self.params.get(name, default))

    def create_subscription(self, *_args):
        pass

    def create_publisher(self, *_args):
        return Mock()


def camera(node, pose, seconds, x, y=0.0, z=0.3):
    node.seconds = seconds
    msg = PoseStamped()
    msg.header.stamp = node.now().to_msg()
    msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = x, y, z
    msg.pose.orientation.w = 1.0
    pose._pose_cb(msg)


def imu(node, pose, seconds, accel_x=0.0):
    node.seconds = seconds
    msg = Imu()
    msg.header.stamp = node.now().to_msg()
    msg.orientation.w = 1.0
    msg.linear_acceleration.x = accel_x
    msg.linear_acceleration.z = G_ACCEL
    pose.update_imu(msg)


def test_imu_dead_reckoning_is_not_published_once_the_camera_is_stale():
    node = BenchNode()
    pose = PoseSource(node, subscribe_imu=False, imu_timeout=0.2, timeout=0.3)
    camera(node, pose, 1.0, 0.0)
    published = pose.pub_filtered_odom.publish
    imu(node, pose, 1.01)
    imu(node, pose, 1.02)
    assert published.call_count == 3          # camera fix plus two predictions while fresh
    for k in range(1, 30):
        imu(node, pose, 1.30 + 0.01 * k)      # camera now older than 0.3 s
    assert published.call_count == 3


def test_camera_back_after_a_gap_recovers_a_far_drifted_estimate_within_three_fixes():
    node = BenchNode()
    pose = PoseSource(node, subscribe_imu=False, imu_timeout=0.2, timeout=0.3)
    camera(node, pose, 1.0, 1.0, 1.0)
    for k in range(1, 300):                   # three seconds of biased IMU, no camera: drifts away
        imu(node, pose, 1.0 + 0.01 * k, accel_x=1.5)
    assert pose.get()[0][0] > 2.0 + pose.ekf.outlier_gate_dist
    for k in range(3):
        camera(node, pose, 4.0 + 0.033 * k, 1.0, 1.0)
    pos, vel, _, _ = pose.get()
    assert math.isclose(pos[0], 1.0, abs_tol=1e-6) and math.isclose(pos[1], 1.0, abs_tol=1e-6)
    assert math.isclose(vel[0], 0.0, abs_tol=1e-6)
    assert pose.pose_relocks == 1
    assert pose.valid()


def test_without_camera_z_the_estimate_starts_on_the_pad_and_ignores_camera_height():
    node = BenchNode(camera_z=False)
    pose = PoseSource(node, subscribe_imu=False, imu_timeout=0.2, timeout=0.3)
    camera(node, pose, 1.0, 1.0, z=0.29)      # biased camera height of a drone on the ground
    assert math.isclose(pose.get()[0][2], pose.ekf.ground_z, abs_tol=1e-6)
    camera(node, pose, 1.03, 1.0, z=0.29)
    assert math.isclose(pose.get()[0][2], pose.ekf.ground_z, abs_tol=1e-6)


def test_without_camera_z_the_estimate_starts_at_the_firmware_altitude():
    node = BenchNode(camera_z=False)
    pose = PoseSource(node, subscribe_imu=False, imu_timeout=0.2, timeout=0.3)
    pose.update_firmware_altitude(0.40, None, 0.5)   # stale (0.5 s old) but the best height we have
    camera(node, pose, 1.0, 1.0, z=0.9)
    assert math.isclose(pose.get()[0][2], 0.40 + pose.ekf.ground_z, abs_tol=1e-6)
