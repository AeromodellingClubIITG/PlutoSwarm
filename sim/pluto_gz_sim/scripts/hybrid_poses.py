#!/usr/bin/env python3
"""Capture physical pads at startup and mirror the live filtered poses into Gazebo."""

import argparse
from itertools import combinations
import math
import time
from pathlib import Path

import rclpy
import yaml
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.utilities import remove_ros_args
from ros_gz_interfaces.msg import Entity
from ros_gz_interfaces.srv import SetEntityPose
from std_msgs.msg import Bool


class PhysicalPoses(Node):
    def __init__(self, ids):
        super().__init__("physical_poses")
        self.ids = ids
        self.poses = {}
        for drone_id in ids:
            self.create_subscription(PoseStamped, f"/pluto_{drone_id}/filtered_pose",
                                     self.pose_callback(drone_id), 10)

    def pose_callback(self, drone_id):
        def receive(msg):
            p, q = msg.pose.position, msg.pose.orientation
            if (msg.header.frame_id == "world"
                    and all(math.isfinite(v) for v in (p.x, p.y, p.z, q.x, q.y, q.z, q.w))
                    and abs(math.hypot(q.x, q.y, q.z, q.w) - 1.0) < 0.01):
                self.poses[drone_id] = msg
        return receive

    def fresh_pose(self, drone_id):
        msg = self.poses.get(drone_id)
        if msg is None:
            return None
        stamp = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
        if 0 <= self.get_clock().now().nanoseconds - stamp < 500_000_000:
            return msg.pose
        return None


class PadCapture(PhysicalPoses):
    def __init__(self, ids):
        super().__init__(ids)
        self.floor_locked = False
        self.create_subscription(Bool, "/ceiling_camera/floor_locked", self.floor_lock,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))

    def floor_lock(self, msg):
        self.floor_locked = msg.data

    def capture(self, config, output, timeout):
        deadline = time.monotonic() + timeout
        self.get_logger().info("Waiting for RunCam floor lock and fresh poses for all physical drones")
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
            poses = {i: self.fresh_pose(i) for i in self.ids}
            if self.floor_locked and all(pose is not None for pose in poses.values()):
                pads = {}
                for drone_id, pose in poses.items():
                    p, q = pose.position, pose.orientation
                    if abs(p.z) > 0.15:
                        raise ValueError(f"Place pluto_{drone_id} on its pad before starting the hybrid launch")
                    yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y**2 + q.z**2))
                    pads[drone_id] = [p.x, p.y, max(0.0, p.z), yaw]
                min_sep = float(config["spawn_min_sep"])
                for (id_a, a), (id_b, b) in combinations(pads.items(), 2):
                    if math.dist(a[:2], b[:2]) < min_sep:
                        raise ValueError(
                            f"Place physical pads pluto_{id_a} and pluto_{id_b} at least {min_sep:g} m apart"
                        )
                config["hybrid_pads"] = pads
                output.write_text(yaml.safe_dump(config))
                self.get_logger().info(f"Captured physical pads. Run files: {output.parent}")
                return 0
        self.get_logger().error("Timed out waiting for camera floor lock and fresh physical pad poses")
        return 1


class PoseMirrors(PhysicalPoses):
    def __init__(self, ids, world):
        super().__init__(ids)
        self.client = self.create_client(SetEntityPose, f"/world/{world}/set_pose")
        self.pending = {}
        self.create_timer(0.05, self.update_models)

    def update_models(self):
        if not self.client.service_is_ready():
            return
        now = time.monotonic()
        for drone_id in self.ids:
            if drone_id in self.pending:
                future, sent_at = self.pending[drone_id]
                if future.done():
                    if not future.result().success:
                        self.get_logger().warn(f"Gazebo has not accepted the pose for pluto_{drone_id}",
                                               throttle_duration_sec=5.0)
                elif now - sent_at < 0.5:
                    continue
                else:
                    self.client.remove_pending_request(future)
                del self.pending[drone_id]
            pose = self.fresh_pose(drone_id)
            if pose is not None:
                request = SetEntityPose.Request()
                request.entity = Entity(name=f"physical_pluto_{drone_id}", type=Entity.MODEL)
                request.pose = pose
                self.pending[drone_id] = self.client.call_async(request), now


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="command", required=True)
    capture = commands.add_parser("capture")
    capture.add_argument("--ids", type=int, nargs="+", required=True)
    capture.add_argument("--config", type=Path, required=True)
    capture.add_argument("--output", type=Path, required=True)
    capture.add_argument("--timeout", type=float, default=90.0)
    mirror = commands.add_parser("mirror")
    mirror.add_argument("--ids", type=int, nargs="+", required=True)
    mirror.add_argument("--world", required=True)
    args = parser.parse_args(remove_ros_args()[1:])
    rclpy.init()
    node = PadCapture(args.ids) if args.command == "capture" else PoseMirrors(args.ids, args.world)
    try:
        if args.command == "capture":
            return node.capture(yaml.safe_load(args.config.read_text()), args.output, args.timeout)
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        return 1 if args.command == "capture" else 0
    except ValueError as error:
        node.get_logger().error(str(error))
        return 1
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
