#!/usr/bin/env python3
"""
Compatibility test: the UNMODIFIED plutocontrol library (Drona Aviation, PyPI) flies a
simulated Pluto 1.2 running the real Magis V2 firmware, changing only IP and port.

  pip install --user plutocontrol            # (not vendored in this workspace)
  ros2 launch pluto_gz_sim sim.launch.py gui:=false &
  python3 plutocontrol_compat.py --drone 1

Evaluation uses Gazebo ground truth and the SITL bridge state (armed flag) via the gz CLI.
"""
import argparse
import re
import subprocess
import sys
import time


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
    ap.add_argument("--plutocontrol-path", default=None, help="optional dir containing the plutocontrol package")
    ap.add_argument("--drone", type=int, default=1)
    ap.add_argument("--msp-base", type=int, default=5760)
    a = ap.parse_args()
    if a.plutocontrol_path:
        sys.path.insert(0, a.plutocontrol_path)
    from plutocontrol import Pluto  # unmodified library

    ns = f"pluto_{a.drone}"
    p = Pluto("127.0.0.1", a.msp_base + a.drone)  # only IP/port differ from a physical drone
    p.connect()
    time.sleep(3.0)  # stream neutral RC first (firmware failsafe needs a valid link before arming)
    res = {}
    p.arm()
    time.sleep(2.0)
    res["armed_after_arm()"] = armed(ns)
    p.take_off()  # plutocontrol: disarm -> box_arm (thr 1800) -> MSP_SET_COMMAND TAKE_OFF
    time.sleep(1.5)
    p.reset()  # throttle 1500 = hold altitude
    time.sleep(5.0)
    res["truth_z_hover_m"] = round(truth_z(ns), 3)
    res["plutocontrol_get_height_cm"] = p.get_height()
    p.land()  # MSP_SET_COMMAND LAND: firmware descends and disarms on touchdown
    time.sleep(10.0)
    res["truth_z_after_land_m"] = round(truth_z(ns), 3)
    res["armed_after_land()"] = armed(ns)
    p.disarm()
    time.sleep(1.0)
    p.disconnect()
    for k, v in res.items():
        print(f"  {k}: {v}")
    checks = {
        "arm() arms the firmware": res["armed_after_arm()"],
        "take_off() climbs above 0.3 m": res["truth_z_hover_m"] > 0.3,
        "land() lands (z < 5 cm)": res["truth_z_after_land_m"] < 0.05,
        "firmware disarmed itself after land()": not res["armed_after_land()"],
    }
    for k, v in checks.items():
        print(f"  [{'PASS' if v else 'FAIL'}] {k}")
    return 0 if all(checks.values()) else 1


if __name__ == "__main__":
    sys.exit(main())
