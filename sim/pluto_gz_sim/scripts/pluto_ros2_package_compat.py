#!/usr/bin/env python3
"""
Compatibility test: Drona's UNMODIFIED pluto_ros2_package node (plutodrone.PlutoNode) flies a
simulated Pluto 1.2 running the real Magis V2 firmware.

The upstream package hard-codes the drone address as module constants
(plutodrone/Common.py: IP_ADDRESS = "192.168.4.1", PORT = 23). The only thing this wrapper changes
is those two values, at runtime, before the node connects; no upstream file is edited. The drone
is then flown by publishing custom_msgs/PlutoMsg on /drone_command, exactly as a user would.

  ros2 launch pluto_gz_sim sim.launch.py gui:=false      # another terminal
  ros2 run pluto_gz_sim pluto_ros2_package_compat.py --drone 1

Evaluation uses Gazebo ground truth and the SITL bridge state (armed flag) via the gz CLI.
Note: the upstream node runs non-daemon threads forever, so this script ends with os._exit().
"""
import argparse
import os
import re
import subprocess
import sys
import threading
import time

import rclpy
import rclpy.executors


def gz_once(topic):
    return subprocess.run(["gz", "topic", "-e", "-n", "1", "-t", topic], capture_output=True, text=True,
                          timeout=10).stdout


def truth_z(ns):
    m = re.search(r"pose \{\s*position \{[^}]*?z: ([-\d.e]+)", gz_once(f"/{ns}/ground_truth/odom"), re.S)
    return float(m.group(1)) if m else 0.0


def armed(ns):
    vals = re.findall(r"data: ([-\d.e]+)", gz_once(f"/{ns}/sitl/state"))
    return bool(int(float(vals[1])) & 1) if len(vals) > 1 else False


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--drone", type=int, default=1)
    ap.add_argument("--msp-base", type=int, default=5760)
    a = ap.parse_args()
    ns = f"pluto_{a.drone}"

    import plutodrone.Common as common          # upstream, unmodified
    common.IP_ADDRESS = "127.0.0.1"             # the ONLY change: address of the simulated drone
    common.PORT = a.msp_base + a.drone
    from plutodrone.PlutoNode import PlutoNode  # upstream, unmodified
    from custom_msgs.msg import PlutoMsg

    rclpy.init()
    node = PlutoNode()
    node.create_socket()                        # upstream: connect + writer/reader/service threads
    pub_node = rclpy.create_node("pluto_ros2_package_compat")
    pub = pub_node.create_publisher(PlutoMsg, "/drone_command", 10)
    ex = rclpy.executors.MultiThreadedExecutor()
    ex.add_node(node)
    ex.add_node(pub_node)
    threading.Thread(target=ex.spin, daemon=True).start()

    def send(sec, thr, aux4, command=0):
        """publish PlutoMsg at 20 Hz for sec seconds (AUX1 1500 headfree, AUX3 1500 alt hold)"""
        end = time.time() + sec
        first = True
        while time.time() < end:
            m = PlutoMsg()
            m.rc_roll, m.rc_pitch, m.rc_yaw, m.rc_throttle = 1500, 1500, 1500, thr
            m.rc_aux1, m.rc_aux2, m.rc_aux3, m.rc_aux4 = 1500, 1000, 1500, aux4
            m.command_type = command if first else 0
            first = False
            pub.publish(m)
            time.sleep(0.05)

    res = {}
    send(4.0, 1000, 1000)                      # stream neutral RC (link up + gyro calibration)
    send(2.0, 1000, 1500)                      # arm: AUX4 1500, throttle low
    res["armed_after_arm"] = armed(ns)
    send(2.0, 1700, 1500)                      # alt-hold climb
    send(4.0, 1500, 1500)                      # hold
    res["truth_z_hover_m"] = round(truth_z(ns), 3)
    send(1.0, 1500, 1500, command=2)           # PlutoMsg.command_type LAND -> MSP_SET_COMMAND 2
    send(10.0, 1500, 1500)
    res["truth_z_after_land_m"] = round(truth_z(ns), 3)
    res["armed_after_land"] = armed(ns)
    send(1.5, 1000, 1200)                      # disarm (no-op if the firmware already did)
    res["armed_after_disarm"] = armed(ns)

    for k, v in res.items():
        print(f"  {k}: {v}")
    checks = {
        "PlutoMsg AUX4 1500 arms the firmware": res["armed_after_arm"],
        "alt-hold climb above 0.3 m": res["truth_z_hover_m"] > 0.3,
        "command_type LAND lands (z < 5 cm)": res["truth_z_after_land_m"] < 0.05,
        "disarmed at the end": not res["armed_after_disarm"],
    }
    for k, v in checks.items():
        print(f"  [{'PASS' if v else 'FAIL'}] {k}", flush=True)
    os._exit(0 if all(checks.values()) else 1)


if __name__ == "__main__":
    main()
