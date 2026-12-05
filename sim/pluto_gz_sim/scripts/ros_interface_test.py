#!/usr/bin/env python3
"""
Stage-5 test: fly one simulated Pluto 1.2 ONLY through the ROS 2 interfaces of
pluto_rc_interface/drone_manager (services + topics), exactly as on hardware. The controller gets
its position from /pluto_N/pose (pose source); Gazebo ground truth is used here ONLY to evaluate.

  ros2 launch pluto_gz_sim sim.launch.py gui:=false managers:=true     # another terminal
  ros2 run pluto_gz_sim ros_interface_test.py --drone 1 [--hold 30]

Sequence: arm/disarm on the ground, takeoff(1.0 m), hold (acceptance: altitude error < 5 cm,
horizontal drift < 20 cm), cmd_vel +x 0.3 m/s for 3 s, cmd_pose (+0.5 m y, yaw +90 deg), land.
"""
import argparse
import math
import sys
import threading
import time

import rclpy
import rclpy.executors
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_srvs.srv import Trigger

from pluto_interfaces.msg import DroneState
from pluto_interfaces.srv import Takeoff


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class Tester(Node):
    def __init__(self, ns):
        super().__init__(f"{ns}_ros_interface_test")
        self.ns = ns
        self.lock = threading.Lock()
        self.truth = None          # (x, y, z, yaw)  evaluation only
        self.state = None
        self.create_subscription(Odometry, f"/{ns}/ground_truth/odom", self._truth, 10)
        self.create_subscription(DroneState, f"/{ns}/state", self._state, 10)
        self.cmd_vel = self.create_publisher(Twist, f"/{ns}/cmd_vel", 10)
        self.cmd_pose = self.create_publisher(PoseStamped, f"/{ns}/cmd_pose", 10)
        self.srv = {k: self.create_client(Trigger, f"/{ns}/{k}") for k in ("arm", "disarm", "land")}
        self.takeoff = self.create_client(Takeoff, f"/{ns}/takeoff")

    def _truth(self, m):
        p, q = m.pose.pose.position, m.pose.pose.orientation
        with self.lock:
            self.truth = (p.x, p.y, p.z, yaw_of(q))

    def _state(self, m):
        with self.lock:
            self.state = m

    def get(self):
        with self.lock:
            return self.truth, self.state

    def call(self, client, req, timeout=20.0):
        if not client.wait_for_service(timeout_sec=10.0):
            return None
        fut = client.call_async(req)
        end = time.time() + timeout
        while not fut.done() and time.time() < end:
            time.sleep(0.05)
        return fut.result() if fut.done() else None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--drone", type=int, default=1)
    ap.add_argument("--hold", type=float, default=30.0)
    ap.add_argument("--alt", type=float, default=1.0)
    a = ap.parse_args()
    ns = f"pluto_{a.drone}"
    rclpy.init()
    t = Tester(ns)
    ex = rclpy.executors.MultiThreadedExecutor(num_threads=2)
    ex.add_node(t)
    th = threading.Thread(target=ex.spin, daemon=True)
    th.start()
    t0 = time.time()
    r, checks = {}, {}

    def log(tag):
        tr, st = t.get()
        if tr and st:
            print(f"[{time.time() - t0:6.1f}] {tag:9s} state={st.state:8s} truth=({tr[0]:+.3f},{tr[1]:+.3f},{tr[2]:.3f}) "
                  f"yaw={math.degrees(tr[3]):+6.1f} target=({st.target.x:+.2f},{st.target.y:+.2f},{st.target.z:.2f}) "
                  f"rc={list(st.rc_sent[:4])} fw_alt={st.fw_alt_m:.2f}", flush=True)

    def wait_state(name, timeout):
        end = time.time() + timeout
        while time.time() < end:
            _, st = t.get()
            if st and st.state == name:
                return True
            time.sleep(0.1)
        return False

    def record(sec, tag, every=2.0):
        out, end, nxt = [], time.time() + sec, 0
        while time.time() < end:
            tr, _ = t.get()
            if tr:
                out.append(tr)
            if time.time() >= nxt:
                log(tag)
                nxt = time.time() + every
            time.sleep(0.02)
        return out

    # 0. ready
    checks["drone_manager reports IDLE"] = wait_state("IDLE", 30)
    end = time.time() + 20
    while time.time() < end and not (t.get()[1] and t.get()[1].ok_to_arm):
        time.sleep(0.2)
    # 1. arm / disarm on the ground
    res = t.call(t.srv["arm"], Trigger.Request())
    time.sleep(0.5)  # /state is not published while the manager's arm service waits for the firmware
    checks["arm service arms the firmware"] = bool(res and res.success and t.get()[1].armed)
    print("arm:", res)
    time.sleep(1.0)
    res = t.call(t.srv["disarm"], Trigger.Request())
    time.sleep(0.5)
    checks["disarm service disarms"] = bool(res and res.success and not t.get()[1].armed)
    print("disarm:", res)
    time.sleep(1.0)

    # 2. take-off
    res = t.call(t.takeoff, Takeoff.Request(altitude_m=a.alt))
    print("takeoff:", res)
    checks["takeoff service accepted"] = bool(res and res.success)
    checks["reaches FLYING"] = wait_state("FLYING", 20)
    record(8.0, "settle")

    # 3. hold
    _, st = t.get()
    target = (st.target.x, st.target.y, st.target.z)
    hold = record(a.hold, "hold")
    zs = [p[2] for p in hold]
    zerr = [z - target[2] for z in zs]
    rms = math.sqrt(sum(e * e for e in zerr) / len(zerr))
    hdev = [math.hypot(p[0] - target[0], p[1] - target[1]) for p in hold]
    r.update(hold_target=tuple(round(v, 3) for v in target), alt_err_rms_m=round(rms, 4),
             alt_err_max_m=round(max(abs(e) for e in zerr), 4), alt_mean_m=round(sum(zs) / len(zs), 4),
             horiz_dev_max_m=round(max(hdev), 4), horiz_dev_rms_m=round(math.sqrt(sum(d * d for d in hdev) / len(hdev)), 4))
    checks[f"{a.hold:.0f} s hover: altitude error RMS < 5 cm"] = rms < 0.05
    checks[f"{a.hold:.0f} s hover: horizontal drift (max) < 20 cm"] = max(hdev) < 0.20

    # 4. cmd_vel: +x world 0.3 m/s for 3 s
    p0 = t.get()[0]
    end = time.time() + 3.0
    while time.time() < end:
        m = Twist()
        m.linear.x = 0.3
        t.cmd_vel.publish(m)
        time.sleep(0.05)
    p1 = t.get()[0]
    record(4.0, "stop")
    p2 = t.get()[0]
    r.update(cmd_vel_dx=round(p1[0] - p0[0], 3), cmd_vel_dy=round(p1[1] - p0[1], 3),
             drift_after_stop=round(math.hypot(p2[0] - p1[0], p2[1] - p1[1]), 3))
    checks["cmd_vel +x 0.3 m/s x 3 s moves +x 0.5-1.3 m"] = 0.5 < p1[0] - p0[0] < 1.3 and abs(p1[1] - p0[1]) < 0.25

    # 5. cmd_pose: +0.5 m in y, yaw +90 deg
    goal = (p2[0], p2[1] + 0.5, a.alt, p2[3] + math.pi / 2)
    m = PoseStamped()
    m.header.frame_id = "world"
    m.pose.position.x, m.pose.position.y, m.pose.position.z = goal[:3]
    m.pose.orientation.z, m.pose.orientation.w = math.sin(goal[3] / 2), math.cos(goal[3] / 2)
    t.cmd_pose.publish(m)
    record(10.0, "goto")
    p3 = t.get()[0]
    perr = math.dist(p3[:3], goal[:3])
    yerr = math.degrees(math.atan2(math.sin(p3[3] - goal[3]), math.cos(p3[3] - goal[3])))
    r.update(cmd_pose_err_m=round(perr, 3), cmd_pose_yaw_err_deg=round(yerr, 1))
    checks["cmd_pose reached within 15 cm"] = perr < 0.15
    checks["cmd_pose yaw within 15 deg"] = abs(yerr) < 15

    # 6. land
    res = t.call(t.srv["land"], Trigger.Request())
    print("land:", res)
    landed = wait_state("IDLE", 20)
    record(1.0, "landed")
    tr, st = t.get()
    r.update(final_z=round(tr[2], 3), final_state=st.state, final_armed=st.armed)
    checks["land: touchdown and disarm"] = landed and tr[2] < 0.05 and not st.armed

    ex.shutdown()
    t.destroy_node()
    rclpy.try_shutdown()
    th.join(timeout=2.0)
    print("\nRESULTS")
    for k, v in r.items():
        print(f"  {k}: {v}")
    for k, v in checks.items():
        print(f"  [{'PASS' if v else 'FAIL'}] {k}")
    return 0 if all(checks.values()) else 1


if __name__ == "__main__":
    sys.exit(main())
