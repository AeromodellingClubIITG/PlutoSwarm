#!/usr/bin/env python3
"""
Multi-drone test: N simulated Pluto 1.2 drones, each running its own Magis V2 SITL,
flown simultaneously over their own MSP endpoints (msp_base + N).

Checks independent arming, independent flight (each drone climbs to a DIFFERENT
altitude), no cross-talk (an unarmed drone stays on the ground), and reports the
Gazebo real-time factor while all drones fly.

  ros2 run pluto_gz_sim multi_drone_test.py --count 4
"""
import argparse
import math
import re
import subprocess
import sys
import threading
import time

import rclpy
import rclpy.executors
from nav_msgs.msg import Odometry
from rclpy.node import Node

from pluto_msp import MspClient


class Truths(Node):
    def __init__(self, ids):
        super().__init__("multi_drone_test")
        self.z = {i: None for i in ids}
        self.xy = {i: None for i in ids}
        for i in ids:
            self.create_subscription(Odometry, f"/pluto_{i}/ground_truth/odom", self._cb(i), 10)

    def _cb(self, i):
        def cb(m):
            self.z[i] = m.pose.pose.position.z
            self.xy[i] = (m.pose.pose.position.x, m.pose.pose.position.y)
        return cb


def rtf(samples=5):
    vals = []
    for _ in range(samples):
        out = subprocess.run(["gz", "topic", "-e", "-n", "1", "-t", "/stats"], capture_output=True, text=True,
                             timeout=10).stdout
        m = re.search(r"real_time_factor: ([\d.e-]+)", out)
        if m:
            vals.append(float(m.group(1)))
        time.sleep(0.3)
    return sum(vals) / len(vals) if vals else float("nan")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--count", type=int, default=4)
    ap.add_argument("--msp-base", type=int, default=5760)
    ap.add_argument("--leave-one-disarmed", action="store_true", default=True)
    a = ap.parse_args()
    ids = list(range(1, a.count + 1))

    rclpy.init()
    node = Truths(ids)
    ex = rclpy.executors.SingleThreadedExecutor()
    ex.add_node(node)
    th = threading.Thread(target=ex.spin, daemon=True)
    th.start()

    print(f"RTF idle ({a.count} drones spawned, disarmed): {rtf():.3f}")
    clients = {i: MspClient("127.0.0.1", a.msp_base + i).start() for i in ids}
    for c in clients.values():
        c.set_rc(1500, 1500, 1000, 1500, 1500, 1000, 1500, 1000)
    time.sleep(3.0)

    flyers = ids[:-1] if (a.leave_one_disarmed and len(ids) > 1) else ids
    idle = [i for i in ids if i not in flyers]
    for i in flyers:
        clients[i].set_rc(aux4=1500)
    time.sleep(1.5)
    armed = {i: clients[i].telemetry.armed for i in ids}
    # each drone climbs for a different time -> different hold altitude (independence check)
    for i in flyers:
        clients[i].set_rc(throttle=1700)
    t0 = time.time()
    climb = {i: 1.0 + 0.4 * (k % 4) for k, i in enumerate(flyers)}
    while time.time() - t0 < max(climb.values()):
        for i in flyers:
            if time.time() - t0 >= climb[i]:
                clients[i].set_rc(throttle=1500)
        time.sleep(0.05)
    for i in flyers:
        clients[i].set_rc(throttle=1500)
    time.sleep(4.0)
    rtf_fly = rtf()
    z_hold = {i: node.z[i] for i in ids}

    for i in flyers:
        clients[i].set_rc(throttle=1300)
    time.sleep(5.0)
    for i in flyers:
        clients[i].set_rc(throttle=1300, aux4=1200)
    time.sleep(1.5)
    disarmed = {i: not clients[i].telemetry.armed for i in ids}
    for c in clients.values():
        c.stop()

    print(f"RTF while {len(flyers)} drones fly: {rtf_fly:.3f}")
    for i in ids:
        print(f"  pluto_{i}: armed={armed[i]} climb={climb.get(i, 0):.1f}s hold_z={z_hold[i]:.2f} m disarmed_at_end={disarmed[i]}")
    checks = {
        "all flyers armed independently": all(armed[i] for i in flyers),
        "idle drone NOT armed (no cross-talk)": all(not armed[i] for i in idle),
        "all flyers airborne (> 0.3 m)": all((z_hold[i] or 0) > 0.3 for i in flyers),
        "idle drone stayed on ground": all(abs(z_hold[i] or 0) < 0.05 for i in idle),
        "altitudes differ as commanded": len(flyers) < 2 or (max(z_hold[i] for i in flyers) - min(z_hold[i] for i in flyers)) > 0.2,
        "all disarmed at end": all(disarmed.values()),
    }
    for k, v in checks.items():
        print(f"  [{'PASS' if v else 'FAIL'}] {k}")
    ex.shutdown()
    node.destroy_node()
    rclpy.try_shutdown()
    th.join(timeout=2)
    return 0 if all(checks.values()) else 1


if __name__ == "__main__":
    sys.exit(main())
