#!/usr/bin/env python3
"""
Camera link simulator (SIMULATION ONLY, doc 04 noise source 7): what happens between "the marker pose was
computed" and "the ground station has it" that neither the rendered camera nor the emulator models.

    /pluto_N/camera_pose_raw  (stamp = capture time)  ->  [drop, latency + jitter]  ->  /pluto_N/camera_pose

  drop_p             probability a detection is lost (motion blur, occlusion, glare)
  latency_ms         total capture -> available delay (USB, MJPEG decode, detection). If processing already
                     took longer, the pose is released immediately.
  latency_jitter_ms  uniform +- jitter; frames stay in order
  stamp              capture: published stamp = capture time (camera driver with exposure timestamps)
                     arrival: published stamp = release time (typical UVC driver); the EKF must then
                     subtract its camera_latency_s parameter

On hardware the estimator publishes /pluto_N/camera_pose directly and this node is not run.
Runs on sim time (use_sim_time:=true).
"""
import random

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from rclpy.time import Time

from pluto_sim_tools import noise_profile


class CameraLinkSim(Node):
    def __init__(self):
        super().__init__("camera_link_sim")
        d = self.declare_parameter
        ids = [int(v) for v in d("drone_ids", [1, 2, 3, 4]).value]
        prof = noise_profile.load(d("profile", "nominal").value)
        seed = int(d("seed", 0).value)
        self.links = {}
        for n in ids:
            c = noise_profile.per_drone(prof, n, seed)["camera"]
            self.links[n] = {
                "p": c, "rng": random.Random(c.get("seed", n)), "q": [], "last": 0.0,
                "pub": self.create_publisher(PoseStamped, f"/pluto_{n}/camera_pose", 10),
                "n_in": 0, "n_drop": 0,
            }
            self.create_subscription(PoseStamped, f"/pluto_{n}/camera_pose_raw", self._cb(n), 10)
        self.create_timer(0.002, self._flush)
        self.create_timer(10.0, self._log)
        c = self.links[ids[0]]["p"]
        self.get_logger().info(f"camera link ({prof['name']}): latency {c.get('latency_ms', 0)} +- "
                               f"{c.get('latency_jitter_ms', 0)} ms, drop {c.get('drop_p', 0)}, stamp {c.get('stamp', 'capture')}")

    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _cb(self, n):
        def cb(m: PoseStamped):
            L = self.links[n]
            p, rng = L["p"], L["rng"]
            L["n_in"] += 1
            if p.get("drop_p", 0.0) and rng.random() < p["drop_p"]:
                L["n_drop"] += 1
                return
            t_cap = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
            jit = p.get("latency_jitter_ms", 0.0)
            lat = max(0.0, p.get("latency_ms", 0.0) + (rng.uniform(-jit, jit) if jit else 0.0)) / 1000.0
            t_rel = max(t_cap + lat, self._now(), L["last"])
            L["last"] = t_rel
            L["q"].append((t_rel, m))
        return cb

    def _flush(self):
        now = self._now()
        for L in self.links.values():
            while L["q"] and L["q"][0][0] <= now:
                t_rel, m = L["q"].pop(0)
                if L["p"].get("stamp", "capture") == "arrival":
                    m.header.stamp = Time(seconds=t_rel).to_msg()
                L["pub"].publish(m)

    def _log(self):
        s = ", ".join(f"pluto_{n}: {L['n_in']} in / {L['n_drop']} dropped" for n, L in self.links.items())
        self.get_logger().info(s)


def main():
    rclpy.init()
    n = CameraLinkSim()
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    n.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
