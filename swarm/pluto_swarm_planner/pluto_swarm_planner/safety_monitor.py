#!/usr/bin/env python3
"""
Separation monitor (doc 01 layer 4). Independent of the planner: watches the estimated positions and
velocities of all drones and asks the mission node to freeze formation progress when any pair is, or is
predicted `horizon` seconds ahead to be, closer than `freeze_dist`. Released when every pair is again
farther than `release_dist` (current and predicted) for `release_hold_s`.

Subscribes /pluto_N/filtered_odom (nav_msgs/Odometry, EKF). Publishes /swarm/safety (pluto_interfaces/SwarmSafety).
Same code on hardware. Time: node clock (use_sim_time in simulation).
"""
import itertools
import math

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from std_msgs.msg import Int32MultiArray

from pluto_interfaces.msg import SwarmSafety


class SafetyMonitor(Node):
    def __init__(self):
        super().__init__("safety_monitor")
        d = self.declare_parameter
        self.ids = [int(v) for v in d("drone_ids", [1, 2, 3, 4]).value]
        self.auto_discover = bool(d("auto_discover", True).value)
        self.critical_land_dist = float(d("critical_land_dist", 0.25).value)
        self.freeze_dist = float(d("freeze_dist", 0.50).value)
        self.release_dist = float(d("release_dist", 0.55).value)
        # Repel when the CURRENT distance is < freeze_dist, or the distance predicted 'horizon' s ahead
        # is < freeze_pred_dist. The prediction uses noisy velocities, so it gets a few cm of slack
        # instead of re-triggering recovery at 0.50 m while the drones are really 0.55-0.58 m apart.
        self.freeze_pred_dist = float(d("freeze_pred_dist", 0.42).value)
        self.max_sep_dist = float(d("max_sep_dist", 1.50).value)
        self.max_sep_pred_dist = float(d("max_sep_pred_dist", 1.80).value)
        self.repel_gain = float(d("repel_gain", 0.50).value)
        self.cohesion_gain = float(d("cohesion_gain", 0.30).value)
        self.cohesion_skip_terminals = bool(d("cohesion_skip_terminals", True).value)
        self.max_safety_vel = float(d("max_safety_vel", 0.25).value)
        self.horizon = float(d("horizon", 0.3).value)
        self.release_hold = float(d("release_hold_s", 0.5).value)
        self.stale_s = float(d("stale_s", 0.5).value)
        self.min_z = float(d("min_z", 0.15).value)          # pairs on the ground (pads) are ignored
        self.odom = {}
        self.odom_subs = {}
        self.vel_pubs = {}
        for i in self.ids:
            self._register_drone(i)
        if self.auto_discover:
            self.create_subscription(
                Int32MultiArray, "/ceiling_camera/detected_drones", self._on_detected_drones,
                QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
            )
        self.pub = self.create_publisher(SwarmSafety, "/swarm/safety", 10)
        self.freeze = False
        self._clear_since = None
        self.create_timer(1.0 / float(d("rate_hz", 30.0).value), self._tick)
        self.get_logger().info(
            f"separation monitor: land < {self.critical_land_dist} m pred, freeze < {self.freeze_dist} m, "
            f"release > {self.release_dist} m, cohesion > {self.max_sep_dist} m (pred > {self.max_sep_pred_dist} m)"
        )

    def _register_drone(self, i: int):
        if i in self.odom_subs:
            return
        if i not in self.ids:
            self.ids.append(i)
            self.ids.sort()
        self.odom_subs[i] = self.create_subscription(Odometry, f"/pluto_{i}/filtered_odom", self._cb(i), 10)
        self.vel_pubs[i] = self.create_publisher(Twist, f"/pluto_{i}/safety_vel", 10)

    def _on_detected_drones(self, msg: Int32MultiArray):
        new_ids = [int(v) for v in msg.data]
        if not new_ids:
            return
        for i in new_ids:
            if i not in self.odom_subs:
                self._register_drone(i)
                self.get_logger().info(f"SafetyMonitor discovered drone pluto_{i}")

    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _cb(self, i):
        def cb(m):
            p, v = m.pose.pose.position, m.twist.twist.linear
            stamp = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
            self.odom[i] = (stamp, (p.x, p.y, p.z), (v.x, v.y, v.z))
        return cb

    def _tick(self):
        if not rclpy.ok():          # shutting down: publishing would raise
            return
        now = self._now()
        live = {i: o for i, o in self.odom.items() if -0.05 <= now - o[0] < self.stale_s and o[1][2] > self.min_z}
        dmin, dpred, pair = math.inf, math.inf, (0, 0)
        dmax, dmax_pred, far_pair = -1.0, -1.0, (0, 0)
        repel_vel = {i: [0.0, 0.0] for i in live}
        cohesion_vel = {i: [0.0, 0.0] for i in live}
        cohesion_terms = []

        for a, b in itertools.combinations(sorted(live), 2):
            pa, va = live[a][1], live[a][2]
            pb, vb = live[b][1], live[b][2]
            d0 = math.dist(pa, pb)
            # minimum distance over [0, horizon] for constant velocities
            dp = [pa[k] - pb[k] for k in range(3)]
            dv = [va[k] - vb[k] for k in range(3)]
            vv = sum(x * x for x in dv)
            s = 0.0 if vv < 1e-9 else min(self.horizon, max(0.0, -sum(dp[k] * dv[k] for k in range(3)) / vv))
            d1 = math.sqrt(sum((dp[k] + s * dv[k]) ** 2 for k in range(3)))
            d_end = math.sqrt(sum((dp[k] + self.horizon * dv[k]) ** 2 for k in range(3)))

            if min(d0, d1) < min(dmin, dpred):
                pair = (a, b)
            dmin, dpred = min(dmin, d0), min(dpred, d1)

            if max(d0, d_end) > max(dmax, dmax_pred):
                far_pair = (a, b)
            dmax, dmax_pred = max(dmax, d0), max(dmax_pred, d_end)

            # Horizontal unit vector from b -> a
            dxy = math.hypot(dp[0], dp[1])
            ux, uy = (dp[0] / dxy, dp[1] / dxy) if dxy > 1e-6 else (1.0, 0.0)

            # Repulsion applies between the configured emergency and freeze thresholds.
            d_close = min(d0, d1)
            if (d0 < self.freeze_dist or d1 < self.freeze_pred_dist) and d1 >= self.critical_land_dist:
                mag = min(self.max_safety_vel, self.repel_gain * (self.freeze_dist - d_close) / self.freeze_dist + 0.08)
                repel_vel[a][0] += ux * mag
                repel_vel[a][1] += uy * mag
                repel_vel[b][0] -= ux * mag
                repel_vel[b][1] -= uy * mag

            # Cohesion uses the configured current and predicted limits.
            if d0 > self.max_sep_dist or d_end > self.max_sep_pred_dist:
                excess = max(d0 - self.max_sep_dist, d_end - self.max_sep_pred_dist)
                mag = min(self.max_safety_vel, self.cohesion_gain * excess + 0.06)
                cohesion_terms.append((a, b, ux, uy, mag))

        # The two drones farthest apart are the ends of the formation (e.g. a line). They ignore
        # cohesion: pulling them in fights the planned span and makes them drift off their slots.
        terminals = set(far_pair) if self.cohesion_skip_terminals and far_pair[0] != far_pair[1] else set()
        for a, b, ux, uy, mag in cohesion_terms:
            if a not in terminals:
                cohesion_vel[a][0] -= ux * mag
                cohesion_vel[a][1] -= uy * mag
            if b not in terminals:
                cohesion_vel[b][0] += ux * mag
                cohesion_vel[b][1] += uy * mag

        missing = [i for i in self.ids if i not in self.odom or not -0.05 <= now - self.odom[i][0] < self.stale_s]
        reason = ""
        emergency_land = False
        bring_closer = dmax > self.max_sep_dist or dmax_pred > self.max_sep_pred_dist

        if len(live) >= 2 and dpred < self.critical_land_dist:
            emergency_land = True
            self.freeze, self._clear_since = True, None
            reason = f"CRITICAL: pluto_{pair[0]}/pluto_{pair[1]} predicted {dpred:.3f} m < {self.critical_land_dist} m -> safe land"
            self.get_logger().error(reason, throttle_duration_sec=1.0)
        elif missing and self.ids:
            self.freeze, self._clear_since = True, None
            pair = (0, 0)
            reason = f"fused odometry unavailable or stale for {missing}"
        elif dmin < self.freeze_dist or dpred < self.freeze_pred_dist:
            if not self.freeze:
                self.get_logger().warn(f"FREEZE/REPEL: pluto_{pair[0]} - pluto_{pair[1]} distance {dmin:.3f} m "
                                       f"(< {self.freeze_dist} m) or predicted {dpred:.3f} m (< {self.freeze_pred_dist} m)")
            self.freeze, self._clear_since = True, None
            reason = f"pluto_{pair[0]}/pluto_{pair[1]} {min(dmin, dpred):.3f} m"
        elif self.freeze:
            if min(dmin, dpred) > self.release_dist:
                self._clear_since = self._clear_since or now
                if now - self._clear_since >= self.release_hold:
                    self.freeze = False
                    self.get_logger().info("separation restored: releasing freeze")
            else:
                self._clear_since = None

        # Give close-pair recovery priority over pulls from more distant drones.
        adjustments = repel_vel if self.freeze else cohesion_vel
        for i in self.ids:
            if i in self.vel_pubs:
                t = Twist()
                if i in adjustments and not (emergency_land or missing):
                    vx, vy = adjustments[i]
                    spd = math.hypot(vx, vy)
                    if spd > self.max_safety_vel:
                        vx, vy = vx * self.max_safety_vel / spd, vy * self.max_safety_vel / spd
                    t.linear.x = float(vx)
                    t.linear.y = float(vy)
                self.vel_pubs[i].publish(t)

        m = SwarmSafety()
        m.header.stamp = Time(seconds=now).to_msg()
        m.freeze = self.freeze
        m.min_sep_m = float(dmin if dmin < math.inf else -1.0)
        m.min_sep_pred_m = float(dpred if dpred < math.inf else -1.0)
        m.drone_a, m.drone_b = pair
        m.reason = reason
        m.emergency_land = emergency_land
        m.max_sep_m = float(dmax if dmax >= 0.0 else -1.0)
        m.max_sep_pred_m = float(dmax_pred if dmax_pred >= 0.0 else -1.0)
        m.far_drone_a, m.far_drone_b = far_pair
        m.bring_closer = bring_closer
        self.pub.publish(m)


def main():
    rclpy.init()
    n = SafetyMonitor()
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    n.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
