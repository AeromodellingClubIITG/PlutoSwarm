#!/usr/bin/env python3
"""
Stage-1 model validation for one spawned Pluto 1.2 (any backend), with PASS/FAIL per check.

  ros2 launch pluto_gz_sim sim.launch.py gui:=false        # in another terminal
  ros2 run pluto_gz_sim model_check.py --drone 1

Checks: generated SDF (mass, inertia, rotor positions / numbering / spin directions, meshes resolve),
the 4 motor-model plugins are loaded (their motor_speed topics exist), IMU and odometry rates measured
in SIMULATION time (independent of the real-time factor), IMU orientation at rest (+Z up, REP-103).
The drone must be on the ground, disarmed.
"""
import argparse
import os
import subprocess
import sys
import threading
import time
import xml.etree.ElementTree as ET

import rclpy
import rclpy.executors
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import Imu

# Company Pluto 1.2 SDF numbering (+X forward): index -> (x sign, y sign, spin [spin ASSUMED, not in company SDF])
EXPECTED_ROTORS = {0: (+1, -1, "ccw"), 1: (+1, +1, "cw"), 2: (-1, +1, "ccw"), 3: (-1, -1, "cw")}
# Magis V2 mixerQuadX (flight/mixer.cpp): firmware motor index -> (x sign, y sign, spin) the mixer row assumes
FIRMWARE_MOTORS = {0: (-1, -1, "cw"), 1: (+1, -1, "ccw"), 2: (-1, +1, "ccw"), 3: (+1, +1, "cw")}


class Rates(Node):
    def __init__(self, ns):
        super().__init__(f"{ns}_model_check")
        self.lock = threading.Lock()
        self.imu, self.odom = [], []
        self.acc = []
        self.create_subscription(Imu, f"/{ns}/imu", self.imu_cb, 50)
        self.create_subscription(Odometry, f"/{ns}/ground_truth/odom", self.odom_cb, 50)

    @staticmethod
    def stamp(m):
        return m.header.stamp.sec + m.header.stamp.nanosec * 1e-9

    def imu_cb(self, m):
        with self.lock:
            self.imu.append(self.stamp(m))
            a = m.linear_acceleration
            self.acc.append((a.x, a.y, a.z))

    def odom_cb(self, m):
        with self.lock:
            self.odom.append(self.stamp(m))


def rate(stamps):
    """messages per simulated second, from the message header stamps"""
    s = sorted(set(stamps))
    if len(s) < 10 or s[-1] <= s[0]:
        return 0.0
    return (len(s) - 1) / (s[-1] - s[0])


def check_sdf(path, mesh_root):
    out = {}
    root = ET.parse(path).getroot()
    model = root.find("model")
    mass = 0.0
    for link in model.findall("link"):
        mass += float(link.find("inertial/mass").text)
    out["total mass 50-58 g"] = (0.050 <= mass <= 0.058, f"{mass * 1000:.1f} g")
    inr = model.find("link[@name='base_link']/inertial/inertia")
    ixx, iyy, izz = (float(inr.find(k).text) for k in ("ixx", "iyy", "izz"))
    tri = ixx + iyy >= izz and ixx + izz >= iyy and iyy + izz >= ixx
    out["base inertia positive, triangle inequality"] = (min(ixx, iyy, izz) > 0 and tri,
                                                         f"ixx={ixx:.3g} iyy={iyy:.3g} izz={izz:.3g}")
    spins = {}
    for p in model.findall("plugin"):
        if p.get("name", "").endswith("MulticopterMotorModel"):
            spins[int(p.find("actuator_number").text)] = (p.find("linkName").text, p.find("turningDirection").text)
    out["4 MulticopterMotorModel plugins in SDF"] = (sorted(spins) == [0, 1, 2, 3], str(sorted(spins)))
    ok, detail = True, []
    for i, (sx, sy, spin) in EXPECTED_ROTORS.items():
        link = model.find(f"link[@name='rotor_{i}']")
        x, y = (float(v) for v in link.find("pose").text.split()[:2])
        good = (x * sx > 0 and y * sy > 0 and spins.get(i, ("", ""))[1] == spin and spins[i][0] == f"rotor_{i}")
        ok &= good
        detail.append(f"{i}:({x:+.3f},{y:+.3f},{spins.get(i, ('', '?'))[1]})")
    out["rotor positions/spins = company numbering"] = (ok, " ".join(detail))
    joints_ok = all(model.find(f"joint[@name='rotor_{i}_joint']/child") is not None and
                    model.find(f"joint[@name='rotor_{i}_joint']/child").text == f"rotor_{i}" for i in range(4))
    out["rotor_i_joint -> rotor_i"] = (joints_ok, "")
    bridge = [p for p in model.findall("plugin") if p.get("name", "").endswith("PlutoSitlBridge")]
    if bridge:
        mm = [int(v) for v in bridge[0].find("motor_map").text.split()]
        perm = sorted(mm) == [0, 1, 2, 3]
        ok, detail = perm, []
        for i, (sx, sy, spin) in FIRMWARE_MOTORS.items():
            r = mm[i] if perm else -1
            link = model.find(f"link[@name='rotor_{r}']")
            x, y = (float(v) for v in link.find("pose").text.split()[:2]) if link is not None else (0.0, 0.0)
            good = link is not None and x * sx > 0 and y * sy > 0 and spins.get(r, ("", ""))[1] == spin
            ok &= good
            detail.append(f"fw{i}->rotor_{r}")
        out["bridge motor_map matches mixerQuadX position/spin"] = (ok, " ".join(detail))
    meshes = [u.text for u in model.iter("uri")]
    missing = [m for m in meshes if not os.path.exists(os.path.join(mesh_root, m.replace("model://", "")))]
    out["all mesh URIs resolve"] = (not missing, f"{len(meshes)} meshes" + (f", missing {missing}" if missing else ""))
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--drone", type=int, default=1)
    ap.add_argument("--run-dir", default="/tmp/pluto_sim")
    ap.add_argument("--seconds", type=float, default=10.0, help="wall-clock measurement window")
    a = ap.parse_args()
    ns = f"pluto_{a.drone}"
    results = {}

    from ament_index_python.packages import get_package_share_directory
    mesh_root = os.path.join(get_package_share_directory("pluto_description"), "models")
    sdf_path = os.path.join(a.run_dir, f"{ns}.sdf")
    results.update(check_sdf(sdf_path, mesh_root))
    odom_expected = float(ET.parse(sdf_path).getroot().find(".//odom_publish_frequency").text)

    # each loaded MulticopterMotorModel subscribes once to the namespaced Actuators command topic
    # (in Harmonic the per-motor motorSpeedPubTopic is not advertised, so it cannot be used here)
    info = subprocess.run(["gz", "topic", "-i", "-t", f"/{ns}/gazebo/command/motor_speed"],
                          capture_output=True, text=True, timeout=20).stdout
    n_sub = info.count("gz.msgs.Actuators")
    results["4 motor plugins loaded (Actuators subscribers)"] = (n_sub == 4, f"{n_sub} subscribers")

    rclpy.init()
    node = Rates(ns)
    ex = rclpy.executors.SingleThreadedExecutor()
    ex.add_node(node)
    th = threading.Thread(target=ex.spin, daemon=True)
    th.start()
    time.sleep(1.0)  # discovery
    time.sleep(a.seconds)
    with node.lock:
        imu_hz, odom_hz = rate(node.imu), rate(node.odom)
        acc = list(node.acc)
    results["IMU rate 250 Hz +-5 % (sim time)"] = (237.5 <= imu_hz <= 262.5, f"{imu_hz:.1f} Hz, {len(acc)} msgs")
    exp = odom_expected
    results[f"odometry rate {exp:.0f} Hz +-5 % (sim time)"] = (0.95 * exp <= odom_hz <= 1.05 * exp, f"{odom_hz:.1f} Hz")
    if acc:
        mx, my, mz = (sum(v[k] for v in acc) / len(acc) for k in range(3))
        results["IMU at rest reads +g on +Z (REP-103 frame)"] = (abs(mz - 9.80665) < 0.3 and abs(mx) < 0.3 and abs(my) < 0.3,
                                                              f"acc=({mx:+.2f},{my:+.2f},{mz:+.2f}) m/s2")
    else:
        results["IMU at rest reads +g on +Z (REP-103 frame)"] = (False, "no IMU messages")

    ex.shutdown()
    node.destroy_node()
    rclpy.try_shutdown()
    th.join(timeout=2.0)
    print(f"\nMODEL CHECK {ns}")
    for k, (ok, detail) in results.items():
        print(f"  [{'PASS' if ok else 'FAIL'}] {k}: {detail}")
    return 0 if all(ok for ok, _ in results.values()) else 1


if __name__ == "__main__":
    sys.exit(main())
