"""Run camera and MSP sensor fusion in a separate ROS process."""
import json
import socket
import sys
import time

import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.time import Time
from sensor_msgs.msg import Imu

from .pose_source import PoseSource


class FusionWorker(Node):
    def __init__(self, link, config):
        remaps = [arg for old, new in config["outputs"].items() for arg in ("-r", f"{old}:={new}")]
        super().__init__(
            "pose_fusion", namespace=config["namespace"], use_global_arguments=False,
            cli_args=["--ros-args", *remaps],
            parameter_overrides=[Parameter(name, value=value) for name, value in config["pose_params"].items()],
        )
        self.link = link
        self.link.setblocking(False)
        msp_imu = config["msp_imu"]
        timeout = config["pose_timeout"]
        self.pose = PoseSource(
            self, config["camera_topic"], imu_topic=config["imu_topic"], use_imu=config["use_imu"],
            timeout=timeout, ekf_timeout=timeout if msp_imu else 1.5,
            subscribe_imu=not msp_imu, imu_timeout=0.20 if msp_imu else 0.8,
            camera_queue_depth=1, max_camera_age=timeout,
        )
        self._sensor_timeouts = {
            "imu": self.pose.imu_timeout,
            "tof": self.pose.tof_timeout,
            "firmware": self.pose.tof_timeout,
            "baro": self.pose.tof_timeout,
        }
        self._last_sensor_stamp = {}
        self.create_timer(1 / 30, self._tick, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def _apply_latest_sensors(self):
        latest = {}
        # Bound work per tick and discard replayed samples after a worker pause.
        for _ in range(64):
            try:
                packet = self.link.recv(4096)
            except BlockingIOError:
                break
            kind, stamp, *values = json.loads(packet)
            age = (self.get_clock().now().nanoseconds - stamp) * 1e-9
            if (0 <= age < self._sensor_timeouts[kind]
                    and stamp > self._last_sensor_stamp.get(kind, 0)
                    and (kind not in latest or stamp > latest[kind][0])):
                latest[kind] = stamp, values

        for kind, (stamp, values) in sorted(latest.items(), key=lambda item: item[1][0]):
            self._last_sensor_stamp[kind] = stamp
            self._apply_sensor(kind, stamp, values)

    def _apply_sensor(self, kind, stamp, values):
        if kind == "imu":
            orientation, accel, orientation_valid = values
            msg = Imu()
            msg.header.stamp = Time(nanoseconds=stamp).to_msg()
            msg.orientation.x, msg.orientation.y, msg.orientation.z, msg.orientation.w = orientation
            msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z = accel
            if not orientation_valid:
                msg.orientation_covariance[0] = -1.0
            self.pose.update_imu(msg)
        elif kind == "tof":
            self.pose.update_msp_tof(*values, Time(nanoseconds=stamp).to_msg())
        elif kind == "firmware":
            self.pose.update_firmware_altitude(*values, stamp * 1e-9)
        else:
            self.pose.update_baro(*values, stamp * 1e-9)

    def _tick(self):
        self._apply_latest_sensors()
        pos, vel, yaw, msg = self.pose.get()
        if msg is None:
            stamp = 0
            orientation = (0.0, 0.0, 0.0, 1.0)
        else:
            stamp = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
            q = msg.pose.orientation
            orientation = (q.x, q.y, q.z, q.w)
        snapshot = (
            time.monotonic_ns(), self.pose.camera_stamp_ns, stamp, pos, vel, yaw, orientation,
            bool(self.pose.valid()), bool(self.pose.imu_active()), bool(self.pose.tof_active()), self.pose.pose_relocks,
        )
        try:
            self.link.send(json.dumps(snapshot, separators=(",", ":")).encode())
        except BlockingIOError:
            pass


def main():
    fd, config = sys.argv[1:]
    rclpy.init(args=[])
    with socket.socket(fileno=int(fd)) as link:
        worker = FusionWorker(link, json.loads(config))
        try:
            rclpy.spin(worker)
        except (ConnectionRefusedError, BrokenPipeError, KeyboardInterrupt, ExternalShutdownException):
            pass
        finally:
            worker.destroy_node()
            rclpy.try_shutdown()


if __name__ == "__main__":
    main()
