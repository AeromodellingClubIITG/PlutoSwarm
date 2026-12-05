"""Print the fused position used by the drone manager."""
import argparse
import math
import sys
import time

from pluto_interfaces.msg import DroneState
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.utilities import remove_ros_args


class PoseMonitor(Node):
    def __init__(self, namespace):
        super().__init__("pluto_pose", namespace=namespace)
        self.state = None
        self.received_at = -math.inf
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(DroneState, "state", self._on_state, qos)
        self.create_timer(0.2, self._print_pose, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def _on_state(self, state):
        self.state = state
        self.received_at = time.monotonic()

    def _print_pose(self):
        if self.state is None or time.monotonic() - self.received_at >= 0.7:
            print("Fused XYZ unavailable (no recent manager state)", flush=True)
        elif not self.state.pose_valid:
            print("Fused XYZ unavailable (pose invalid or stale)", flush=True)
        else:
            position = self.state.pose.position
            print(f"Fused XYZ  x={position.x:+.3f} m  y={position.y:+.3f} m  z={position.z:+.3f} m", flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--namespace", default="/pluto_2")
    args = parser.parse_args(remove_ros_args(sys.argv)[1:])
    rclpy.init()
    node = PoseMonitor(args.namespace)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
