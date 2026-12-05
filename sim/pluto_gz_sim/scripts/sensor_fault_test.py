#!/usr/bin/env python3
"""
Sensor-loss test for the REAL Magis V2 firmware (magis_sitl), using the SITL fault-injection
test hook: writing a device name into /tmp/pluto_sim/pluto_N.faults makes that simulated chip
stop answering on the I2C bus, like a disconnected sensor. Everything after that is the
unmodified firmware's own reaction.

Sequence: arm, alt-hold climb to ~1 m, hold, inject the fault, observe, clear the fault, land.

  ros2 launch pluto_gz_sim sim.launch.py gui:=false      # fresh sim for each fault
  ros2 run pluto_gz_sim sensor_fault_test.py --drone 1 --fault baro   # baro | mag | imu

"Handled safely" here means: the firmware keeps running and reporting over MSP, the I2C error
counter shows the loss, the drone does not fly away (stays below hold altitude + 1.5 m) and stays
upright. A FAIL is a finding about the firmware (it has no sensor-failure detection), not a sim bug.
The observed firmware behaviour (keeps holding, drifts, lands, disarms, crashes) is printed and
must be read; it is the real firmware's behaviour, not something this test chooses.
"""
import argparse
import math
import os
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
        super().__init__(f"{ns}_fault_test")
        self.lock = threading.Lock()
        self.z, self.tilt = 0.0, 0.0
        self.create_subscription(Odometry, f"/{ns}/ground_truth/odom", self.cb, 10)

    def cb(self, m):
        q = m.pose.pose.orientation
        with self.lock:
            self.z = m.pose.pose.position.z
            self.tilt = math.degrees(math.acos(max(-1.0, min(1.0, 1 - 2 * (q.x * q.x + q.y * q.y)))))

    def get(self):
        with self.lock:
            return self.z, self.tilt


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--drone", type=int, default=1)
    ap.add_argument("--fault", choices=["baro", "mag", "imu"], required=True)
    ap.add_argument("--observe", type=float, default=15.0)
    ap.add_argument("--run-dir", default="/tmp/pluto_sim")
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--msp-base", type=int, default=5760)
    a = ap.parse_args()
    ns = f"pluto_{a.drone}"
    fault_file = os.path.join(a.run_dir, f"{ns}.faults")
    if not os.path.exists(fault_file):
        print(f"{fault_file} not found: start the sim with the current sim.launch.py")
        return 2

    rclpy.init()
    truth = Truth(ns)
    ex = rclpy.executors.SingleThreadedExecutor()
    ex.add_node(truth)
    th = threading.Thread(target=ex.spin, daemon=True)
    th.start()
    c = MspClient(a.host, a.msp_base + a.drone).start()
    c.set_rc(1500, 1500, 1000, 1500, 1500, 1000, 1500, 1000)
    t0 = time.time()

    def log(tag):
        z, tilt = truth.get()
        t = c.telemetry
        print(f"[{time.time() - t0:6.2f}] {tag:8s} z={z:.3f} tilt={tilt:5.1f} fw_alt={t.alt_cm}cm "
              f"att=({t.roll_deg:+.1f},{t.pitch_deg:+.1f},{t.heading_deg:.0f}) i2c_err={t.i2c_errors} "
              f"flags=0x{t.flight_flags:04x} armed={t.armed} age={time.time() - t.stamp:.2f}s", flush=True)

    def phase(tag, sec, every=1.0, **rc):
        if rc:
            c.set_rc(**rc)
        zs, end, nxt = [], time.time() + sec, 0
        while time.time() < end:
            zs.append(truth.get())
            if time.time() >= nxt:
                log(tag)
                nxt = time.time() + every
            time.sleep(0.05)
        return zs

    r = {}
    time.sleep(2.0)
    end = time.time() + 20
    while time.time() < end and not c.telemetry.ok_to_arm:
        time.sleep(0.1)
    phase("arm", 1.5, aux4=1500, throttle=1000)
    r["armed"] = c.telemetry.armed
    phase("climb", 2.0, throttle=1700)
    phase("hold", 6.0, throttle=1500)
    z_hold = truth.get()[0]
    err0 = c.telemetry.i2c_errors

    with open(fault_file, "w") as f:
        f.write(a.fault + "\n")
    print(f"*** injected fault: {a.fault} ***")
    obs = phase("FAULT", a.observe)
    err1 = c.telemetry.i2c_errors
    fw_alive = time.time() - c.telemetry.stamp < 1.0
    armed_during = c.telemetry.armed
    with open(fault_file, "w") as f:
        f.write("")
    print("*** fault cleared ***")
    phase("cleared", 3.0)
    phase("descend", 8.0, throttle=1300)
    phase("disarm", 1.5, aux4=1200, throttle=1300)
    z_end, _ = truth.get()
    c.stop()
    ex.shutdown()
    truth.destroy_node()
    rclpy.try_shutdown()
    th.join(timeout=2.0)

    zmax = max(z for z, _ in obs)
    tmax = max(t for _, t in obs)
    r.update(fault=a.fault, hold_z_m=round(z_hold, 3), max_z_during_fault_m=round(zmax, 3),
             min_z_during_fault_m=round(min(z for z, _ in obs), 3), final_z_during_fault_m=round(obs[-1][0], 3),
             max_tilt_during_fault_deg=round(tmax, 1), i2c_errors_before=err0, i2c_errors_after=err1,
             still_armed_after_fault=armed_during, final_z_m=round(z_end, 3))
    print("\nRESULTS (observed firmware behaviour)")
    for k, v in r.items():
        print(f"  {k}: {v}")
    checks = {
        "armed and holding before the fault": r["armed"] and z_hold > 0.3,
        "firmware keeps running / answering MSP during the fault": fw_alive,
        "I2C error counter shows the lost device": err1 > err0,
        "no fly-away (z < hold + 1.5 m)": zmax < z_hold + 1.5,
        "stays upright (tilt < 60 deg)": tmax < 60,
    }
    for k, v in checks.items():
        print(f"  [{'PASS' if v else 'FAIL'}] {k}")
    return 0 if all(checks.values()) else 1


if __name__ == "__main__":
    sys.exit(main())
