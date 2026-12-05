#!/usr/bin/env python3
"""
Swarm test through the ROS 2 interfaces only: take off N drones together via /pluto_N/takeoff,
hold, land via /pluto_N/land. Lightweight (one process, /pluto_N/state only) so it can run with
10 drones. Altitude/drift are evaluated from the pose-source pose reported in /pluto_N/state
(ground truth when the default noise-free gt_pose_source is used). Not a swarm algorithm: every
drone just holds its own take-off point.

  ros2 launch pluto_gz_sim sim.launch.py config:=<swarm_N.yaml> gui:=false managers:=true
  ros2 run pluto_gz_sim swarm_ros_test.py --count N [--hold 20]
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
from rclpy.node import Node
from std_srvs.srv import Trigger

from pluto_interfaces.msg import DroneState
from pluto_interfaces.srv import Takeoff


def rtf(samples=5):
    out = subprocess.run(["gz", "topic", "-e", "-n", str(samples), "-t", "/stats"], capture_output=True, text=True,
                         timeout=30).stdout
    v = [float(x) for x in re.findall(r"real_time_factor: ([\d.]+)", out)]
    return sum(v) / len(v) if v else float("nan")


class Swarm(Node):
    def __init__(self, ids):
        super().__init__("swarm_ros_test")
        self.ids = ids
        self.lock = threading.Lock()
        self.st = {i: None for i in ids}
        self.log = {i: [] for i in ids}
        self.recording = False
        for i in ids:
            self.create_subscription(DroneState, f"/pluto_{i}/state", self._cb(i), 10)
        self.takeoff = {i: self.create_client(Takeoff, f"/pluto_{i}/takeoff") for i in ids}
        self.land = {i: self.create_client(Trigger, f"/pluto_{i}/land") for i in ids}

    def _cb(self, i):
        def cb(m):
            with self.lock:
                self.st[i] = m
                if self.recording and m.pose_valid:
                    p = m.pose.position
                    self.log[i].append((p.x, p.y, p.z, m.target.x, m.target.y, m.target.z))
        return cb

    def states(self):
        with self.lock:
            return {i: (s.state if s else None) for i, s in self.st.items()}


def call_all(clients, req, timeout=30.0):
    futs = {i: c.call_async(req) for i, c in clients.items() if c.wait_for_service(timeout_sec=10.0)}
    end = time.time() + timeout
    while time.time() < end and not all(f.done() for f in futs.values()):
        time.sleep(0.05)
    return {i: (f.result() if f.done() else None) for i, f in futs.items()}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--count", type=int, default=4)
    ap.add_argument("--hold", type=float, default=20.0)
    ap.add_argument("--alt", type=float, default=1.0)
    a = ap.parse_args()
    ids = list(range(1, a.count + 1))
    rclpy.init()
    s = Swarm(ids)
    ex = rclpy.executors.MultiThreadedExecutor(num_threads=4)
    ex.add_node(s)
    th = threading.Thread(target=ex.spin, daemon=True)
    th.start()

    def wait_all(state, timeout):
        end = time.time() + timeout
        while time.time() < end:
            if all(v == state for v in s.states().values()):
                return True
            time.sleep(0.2)
        return False

    checks = {}
    checks[f"all {a.count} drone_managers IDLE"] = wait_all("IDLE", 60)
    print("states:", s.states())
    time.sleep(3.0)
    res = call_all(s.takeoff, Takeoff.Request(altitude_m=a.alt))
    print("takeoff:", {i: (r.success, r.message) if r else None for i, r in res.items()})
    checks["all takeoff calls succeed"] = all(r and r.success for r in res.values()) and len(res) == a.count
    checks["all reach FLYING"] = wait_all("FLYING", 30)
    print("states:", s.states())
    time.sleep(8.0)
    s.recording = True
    rtf_fly = rtf()
    time.sleep(a.hold)
    s.recording = False
    worst_rms, worst_dev = 0.0, 0.0
    for i in ids:
        L = s.log[i]
        if not L:
            print(f"  pluto_{i}: no pose samples")
            worst_rms = worst_dev = float("inf")
            continue
        rms = math.sqrt(sum((p[2] - p[5]) ** 2 for p in L) / len(L))
        dev = max(math.hypot(p[0] - p[3], p[1] - p[4]) for p in L)
        worst_rms, worst_dev = max(worst_rms, rms), max(worst_dev, dev)
        print(f"  pluto_{i}: alt err RMS {rms * 100:.1f} cm, max horizontal dev {dev * 100:.1f} cm, {len(L)} samples")
    print(f"RTF while {a.count} drones hover: {rtf_fly:.3f}")
    checks[f"{a.hold:.0f} s hover: worst altitude error RMS < 5 cm"] = worst_rms < 0.05
    checks[f"{a.hold:.0f} s hover: worst horizontal drift < 20 cm"] = worst_dev < 0.20
    res = call_all(s.land, Trigger.Request())
    checks["all land calls succeed"] = all(r and r.success for r in res.values()) and len(res) == a.count
    checks["all touch down and disarm (IDLE)"] = wait_all("IDLE", 30)
    print("states:", s.states())
    ex.shutdown()
    s.destroy_node()
    rclpy.try_shutdown()
    th.join(timeout=2.0)
    for k, v in checks.items():
        print(f"  [{'PASS' if v else 'FAIL'}] {k}")
    return 0 if all(checks.values()) else 1


if __name__ == "__main__":
    sys.exit(main())
