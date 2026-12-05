#!/usr/bin/env python3
"""
Simulation pose source: Gazebo ground truth -> /pluto_N/pose (geometry_msgs/PoseStamped).

This is the ONLY place ground truth is turned into a controller input, and it goes through the
pose-source interface (pluto_rc_interface.pose_source). On hardware the external positioning
system publishes /pluto_N/pose instead. Optional degradations make it behave more like a camera:

  rate_hz        output rate (default 60; the camera's frame rate)
  noise_xy_m     Gaussian position noise, horizontal (default 0)
  noise_z_m      Gaussian position noise, vertical (default 0)
  noise_yaw_rad  Gaussian yaw noise (default 0)
  latency_s      delay before publishing (default 0); the stamp stays the capture time

Run in the drone namespace:  ros2 run pluto_gz_sim gt_pose_source.py --ros-args -r __ns:=/pluto_1
"""
import collections
import math
import random

import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node


class GtPoseSource(Node):
    def __init__(self):
        super().__init__("gt_pose_source")
        self.rate = self.declare_parameter("rate_hz", 60.0).value
        self.nxy = self.declare_parameter("noise_xy_m", 0.0).value
        self.nz = self.declare_parameter("noise_z_m", 0.0).value
        self.nyaw = self.declare_parameter("noise_yaw_rad", 0.0).value
        self.latency = self.declare_parameter("latency_s", 0.0).value
        self.wall_time = self.declare_parameter("wall_time_stamps", False).value
        if self.wall_time and self.get_parameter("use_sim_time").value:
            raise ValueError("wall_time_stamps requires a wall-clock node")
        self.rng = random.Random(self.declare_parameter("seed", 0).value or None)
        self.pub = self.create_publisher(PoseStamped, "pose", 10)
        self.create_subscription(Odometry, "ground_truth/odom", self.cb, 20)
        self.queue = collections.deque()
        self.last_t = None
        if self.latency > 0:
            self.create_timer(0.005, self.flush)

    def cb(self, m: Odometry):
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        if self.last_t is not None and t - self.last_t < 1.0 / self.rate - 1e-6:
            return
        self.last_t = t
        out = PoseStamped()
        out.header.stamp = self.get_clock().now().to_msg() if self.wall_time else m.header.stamp
        out.header.frame_id = "world"
        out.pose = m.pose.pose
        out.pose.position.x += self.rng.gauss(0.0, self.nxy) if self.nxy else 0.0
        out.pose.position.y += self.rng.gauss(0.0, self.nxy) if self.nxy else 0.0
        out.pose.position.z += self.rng.gauss(0.0, self.nz) if self.nz else 0.0
        if self.nyaw:
            q = out.pose.orientation
            dq = self.rng.gauss(0.0, self.nyaw) / 2.0      # rotate about world Z
            c, s = math.cos(dq), math.sin(dq)
            q.w, q.x, q.y, q.z = c * q.w - s * q.z, c * q.x - s * q.y, c * q.y + s * q.x, c * q.z + s * q.w
        if self.latency > 0:
            stamp = out.header.stamp
            self.queue.append((stamp.sec + stamp.nanosec * 1e-9 + self.latency, out))
        else:
            self.pub.publish(out)

    def flush(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        while self.queue and (self.latency <= 0 or self.queue[0][0] <= now):
            self.pub.publish(self.queue.popleft()[1])


def main():
    rclpy.init()
    n = GtPoseSource()
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    n.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
