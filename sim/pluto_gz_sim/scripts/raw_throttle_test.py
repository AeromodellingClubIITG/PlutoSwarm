#!/usr/bin/env python3
"""
Raw-throttle (no altitude hold) flight test of the REAL Magis V2 firmware (magis_sitl).

AUX3 = 1000 (below the BARO range 1300-2100) -> throttle stick goes straight to the motor base
command through the firmware's throttle expo. Sequence: arm at throttle 1000, ramp the throttle
until lift-off, keep climbing to ~0.6 m, cut the throttle below hover to descend, disarm.
Ground truth is used ONLY to decide when to change phase and to evaluate.

  ros2 launch pluto_gz_sim sim.launch.py gui:=false      # another terminal
  ros2 run pluto_gz_sim raw_throttle_test.py --drone 1
"""
import argparse
import math
import sys
import threading
import time

import rclpy
import rclpy.executors
from nav_msgs.msg import Odometry
from rclpy.node import Node

from pluto_msp import MspClient
from pluto_msp import protocol as P


class Truth(Node):
    def __init__(self, ns):
        super().__init__(f"{ns}_raw_test")
        self.lock = threading.RLock()  # re-entrant: tick() reads z() while holding it
        self.z = None
        self.tilt = 0.0
        self.create_subscription(Odometry, f"/{ns}/ground_truth/odom", self.cb, 10)

    def cb(self, m):
        q = m.pose.pose.orientation
        with self.lock:
            self.z = m.pose.pose.position.z
            # angle between body +Z and world +Z
            self.tilt = math.degrees(math.acos(max(-1.0, min(1.0, 1 - 2 * (q.x * q.x + q.y * q.y)))))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--drone", type=int, default=1)
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--msp-base", type=int, default=5760)
    a = ap.parse_args()
    ns = f"pluto_{a.drone}"

    rclpy.init()
    truth = Truth(ns)
    ex = rclpy.executors.SingleThreadedExecutor()
    ex.add_node(truth)
    th = threading.Thread(target=ex.spin, daemon=True)
    th.start()

    c = MspClient(a.host, a.msp_base + a.drone,
                  poll=(P.MSP_STATUS, P.MSP_ATTITUDE, P.MSP_ALTITUDE, P.MSP_MOTOR, P.MSP_RC)).start()
    # AUX3 1000: altitude hold OFF (raw throttle). AUX1 1500 headfree (plutocontrol default).
    c.set_rc(1500, 1500, 1000, 1500, 1500, 1000, 1000, 1000)
    t0 = time.time()
    r = {}
    max_tilt = 0.0

    def z():
        with truth.lock:
            return truth.z if truth.z is not None else 0.0

    def tick(tag, thr):
        nonlocal max_tilt
        with truth.lock:
            if z() > 0.05:
                max_tilt = max(max_tilt, truth.tilt)
        m = c.telemetry.motors[:4]
        print(f"[{time.time() - t0:6.2f}] {tag:8s} thr={thr} z={z():.3f} motors={m} armed={c.telemetry.armed}", flush=True)

    time.sleep(2.0)
    end = time.time() + 20
    while time.time() < end and not c.telemetry.ok_to_arm:
        time.sleep(0.1)
    r["ok_to_arm"] = c.telemetry.ok_to_arm
    c.set_rc(aux4=1500, throttle=1000)
    time.sleep(1.5)
    r["armed"] = c.telemetry.armed

    # ramp: +10 us every 0.2 s until lift-off (z > 10 cm); record motor command vs throttle
    thr, liftoff, motor_curve = 1100, None, []
    while thr <= 1900:
        c.set_rc(throttle=thr)
        time.sleep(0.2)
        m = c.telemetry.motors[:4]
        if m:
            motor_curve.append((thr, sum(m) / 4))
        if thr % 50 == 0:
            tick("ramp", thr)
        if z() > 0.10:
            liftoff = thr
            break
        thr += 10
    r["liftoff_throttle"] = liftoff
    r["liftoff_motor_mean"] = motor_curve[-1][1] if motor_curve else None
    # keep the lift-off throttle: without altitude hold the drone keeps accelerating upward
    climb_t0, z0 = time.time(), z()
    while z() < 0.6 and time.time() - climb_t0 < 6:
        time.sleep(0.25)
        tick("climb", thr)
    r["climbed_m"] = round(z() - z0, 3)
    r["peak_z_m"] = round(z(), 3)

    # descend: throttle well below hover
    down = (liftoff or 1500) - 120
    c.set_rc(throttle=down)
    d_t0 = time.time()
    while z() > 0.03 and time.time() - d_t0 < 10:
        time.sleep(0.25)
        tick("descend", down)
    r["landed_z_m"] = round(z(), 3)
    time.sleep(1.0)
    c.set_rc(throttle=1000, aux4=1200)
    time.sleep(1.5)
    r["disarmed"] = not c.telemetry.armed
    r["max_tilt_deg"] = round(max_tilt, 1)
    c.stop()
    ex.shutdown()
    truth.destroy_node()
    rclpy.try_shutdown()
    th.join(timeout=2.0)

    # single MSP_MOTOR samples can catch a transient; judge monotonicity on a 3-point running median
    drops = [(a_, b) for a_, b in zip(motor_curve, motor_curve[1:]) if b[1] < a_[1] - 1]
    med = [sorted(v[1] for v in motor_curve[i:i + 3])[1] for i in range(len(motor_curve) - 2)]
    mono = all(b >= a_ - 1 for a_, b in zip(med, med[1:]))
    print("\nRESULTS")
    for k, v in r.items():
        print(f"  {k}: {v}")
    print(f"  motor curve (throttle -> mean motor): {motor_curve}")
    print(f"  raw single-sample decreases (informational): {drops}")
    checks = {
        "OK_TO_ARM reached": r["ok_to_arm"],
        "arms in raw mode (AUX3 1000)": r["armed"],
        "motor command rises monotonically with throttle (3-pt median)": mono and len(motor_curve) > 5,
        "lifts off below throttle 1900": liftoff is not None,
        "keeps climbing at constant throttle (no alt hold)": r["climbed_m"] > 0.3,
        "descends and lands when throttle reduced": r["landed_z_m"] < 0.05,
        "attitude stays level (tilt < 15 deg)": max_tilt < 15,
        "disarms via AUX4": r["disarmed"],
    }
    for k, v in checks.items():
        print(f"  [{'PASS' if v else 'FAIL'}] {k}")
    return 0 if all(checks.values()) else 1


if __name__ == "__main__":
    sys.exit(main())
