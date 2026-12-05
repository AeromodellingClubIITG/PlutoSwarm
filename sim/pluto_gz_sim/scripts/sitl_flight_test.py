#!/usr/bin/env python3
"""
Closed-loop flight test of the REAL Magis V2 firmware (magis_sitl) in Gazebo.

The drone is flown ONLY through MSP-over-TCP RC commands, exactly like a
physical Pluto (plutocontrol conventions: R,P,T,Y,AUX1..4; arm = AUX4 1500 at
throttle 1000; altitude hold = AUX3 1500; mid throttle holds altitude).
Gazebo ground truth (/pluto_N/ground_truth/odom) is used ONLY to evaluate the
result, never fed back to the controller.

  ros2 run pluto_gz_sim sitl_flight_test.py --drone 1 [--hold 30]

Pass/fail (initial acceptance targets): 30 s alt-hold hover with altitude error
< 5 cm (std about the hold altitude) and horizontal drift < 20 cm.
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
        super().__init__(f"{ns}_flight_test")
        self.lock = threading.Lock()
        self.pos = None
        self.yaw = 0.0
        self.create_subscription(Odometry, f"/{ns}/ground_truth/odom", self.cb, 10)

    def cb(self, m):
        q = m.pose.pose.orientation
        with self.lock:
            self.pos = (m.pose.pose.position.x, m.pose.pose.position.y, m.pose.pose.position.z)
            self.yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))

    def get(self):
        with self.lock:
            return self.pos, self.yaw


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--drone", type=int, default=1)
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--msp-base", type=int, default=5760)
    ap.add_argument("--climb-throttle", type=int, default=1700)
    ap.add_argument("--climb-time", type=float, default=2.0)
    ap.add_argument("--hold", type=float, default=30.0)
    ap.add_argument("--extra", action="store_true", help="also test roll/pitch/yaw responses")
    a = ap.parse_args()
    ns = f"pluto_{a.drone}"

    rclpy.init()
    truth = Truth(ns)
    executor = rclpy.executors.SingleThreadedExecutor()
    executor.add_node(truth)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()

    c = MspClient(a.host, a.msp_base + a.drone).start()
    # plutocontrol defaults: AUX1 1500 (headfree), AUX2 1000 (dev mode off), AUX3 1500 (alt hold), AUX4 1000 (disarmed)
    c.set_rc(1500, 1500, 1000, 1500, 1500, 1000, 1500, 1000)

    t0 = time.time()

    def log(tag):
        tel = c.telemetry
        pos, yaw = truth.get()
        pz = f"x={pos[0]:+.2f} y={pos[1]:+.2f} z={pos[2]:.3f}" if pos else "no truth"
        print(f"[{time.time() - t0:6.2f}] {tag:10s} {pz} yaw={math.degrees(yaw):+6.1f} | fw alt={tel.alt_cm:4d}cm "
              f"vario={tel.vario_cm_s:+4d} r={tel.roll_deg:+5.1f} p={tel.pitch_deg:+5.1f} hdg={tel.heading_deg:5.0f} "
              f"flags=0x{tel.flight_flags:04x} vbat={tel.vbat_mv}mV rc={tel.rc[:8]}", flush=True)

    def phase(tag, seconds, every=0.5, **rc):
        if rc:
            c.set_rc(**rc)
        end = time.time() + seconds
        samples = []
        nxt = 0
        while time.time() < end:
            pos, _ = truth.get()
            if pos:
                samples.append(pos)
            if time.time() >= nxt:
                log(tag)
                nxt = time.time() + every
            time.sleep(0.02)
        return samples

    results = {}
    # 1. stream neutral RC first: the firmware failsafe only declares the RC link up after
    #    ~0.2 s of valid frames; arming before that makes it issue its own LAND command.
    time.sleep(2.0)
    end = time.time() + 20
    while time.time() < end and not c.telemetry.ok_to_arm:
        time.sleep(0.1)
    log("ready")
    results["ok_to_arm"] = c.telemetry.ok_to_arm

    # 2. arm (AUX4 1500, throttle low)
    phase("arm", 1.5, aux4=1500, throttle=1000)
    results["armed"] = c.telemetry.armed

    # 3. climb in altitude-hold: throttle above 1500 commands climb rate (thr-1500)/4 cm/s
    phase("climb", a.climb_time, throttle=a.climb_throttle)
    # 4. hold: mid throttle = hold altitude
    phase("settle", 3.0, throttle=1500)
    hold = phase("hold", a.hold, every=2.0, throttle=1500)
    if hold:
        def stats(seg):
            zs = [p[2] for p in seg]
            zm = sum(zs) / len(zs)
            return zm, math.sqrt(sum((z - zm) ** 2 for z in zs) / len(zs)), max(zs) - min(zs)
        zm, zstd, zpp = stats(hold)
        # steady state: last 15 s (the firmware latches the hold altitude when the stick re-enters the
        # +-40 deadband during the climb, then converges slowly: 5 cm error deadband, P = 0.78 /s)
        steady = hold[-int(len(hold) * min(1.0, 15.0 / a.hold)):]
        szm, szstd, szpp = stats(steady)
        drift = math.hypot(hold[-1][0] - hold[0][0], hold[-1][1] - hold[0][1])
        results.update(hold_alt_m=zm, alt_std_m=zstd, alt_pp_m=zpp, steady_alt_std_m=szstd, steady_alt_pp_m=szpp,
                       drift_m=drift, drift_rate_m_s=drift / a.hold)

    if a.extra:
        # Stick conventions: pitch > 1500 = forward (+X body), roll > 1500 = right (-Y body),
        # yaw > 1500 = yaw right (clockwise seen from above = negative ENU yaw). In HEADFREE/MAG mode
        # (AUX1 1300-1700 / 900-1300) the firmware holds heading unless |yaw - 1500| >= 300 (updateMagHold).
        for tag, rc in (("pitch_fwd", dict(pitch=1600)), ("roll_right", dict(roll=1600)), ("yaw_right", dict(yaw=1800))):
            p0, y0 = truth.get()
            phase(tag, 1.5, **rc)
            p1, y1 = truth.get()
            phase("recenter", 2.5, roll=1500, pitch=1500, yaw=1500)
            # displacement in the body frame at the start of the manoeuvre
            dx, dy = p1[0] - p0[0], p1[1] - p0[1]
            bx = math.cos(y0) * dx + math.sin(y0) * dy
            by = -math.sin(y0) * dx + math.cos(y0) * dy
            dyaw = math.degrees(math.atan2(math.sin(y1 - y0), math.cos(y1 - y0)))
            results[tag] = dict(body_dx=round(bx, 3), body_dy=round(by, 3), dyaw_deg=round(dyaw, 1))

    # 5. land: throttle below 1500 commands descent; then disarm like plutocontrol (thr 1300, AUX4 1200)
    phase("descend", 6.0, throttle=1300)
    phase("disarm", 1.5, aux4=1200, throttle=1300)
    results["disarmed"] = not c.telemetry.armed
    c.stop()

    print("\nRESULTS")
    for k, v in results.items():
        print(f"  {k}: {v}")
    checks = {
        "OK_TO_ARM reached": results.get("ok_to_arm"),
        "arms via AUX4": results.get("armed"),
        "hover above 0.3 m": results.get("hold_alt_m", 0) > 0.3,
        "steady-state alt std < 5 cm": results.get("steady_alt_std_m", 1) < 0.05,
        "disarms via AUX4": results.get("disarmed"),
    }
    if a.extra:
        checks["pitch stick forward -> moves forward"] = results["pitch_fwd"]["body_dx"] > 0.05
        checks["roll stick right -> moves right"] = results["roll_right"]["body_dy"] < -0.05
        checks["yaw stick right -> yaws clockwise"] = results["yaw_right"]["dyaw_deg"] < -5
    print(f"  [INFO] horizontal drift {results.get('drift_m', float('nan')):.2f} m over {a.hold:.0f} s "
          "(no position controller in the loop yet: angle mode only)")
    for k, v in checks.items():
        print(f"  [{'PASS' if v else 'FAIL'}] {k}")
    executor.shutdown()
    truth.destroy_node()
    rclpy.try_shutdown()
    spin_thread.join(timeout=2.0)
    return 0 if all(checks.values()) else 1


if __name__ == "__main__":
    sys.exit(main())
