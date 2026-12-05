"""Terminal controls and live telemetry for one Pluto drone."""
import argparse
import curses
import math
import sys
import time

import rclpy
from custom_msgs.msg import PlutoMsg
from geometry_msgs.msg import Twist
from pluto_interfaces.msg import DroneState
from pluto_interfaces.srv import Takeoff
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.utilities import remove_ros_args
from std_srvs.srv import Trigger

from . import rc


# Positive X is forward, positive Y is left, positive Z is up, positive yaw is CCW.
DIRECTIONS = {
    curses.KEY_UP: (1, 0, 0, 0),
    curses.KEY_DOWN: (-1, 0, 0, 0),
    curses.KEY_LEFT: (0, 1, 0, 0),
    curses.KEY_RIGHT: (0, -1, 0, 0),
    ord("u"): (0, 0, 1, 0),
    ord("d"): (0, 0, -1, 0),
    ord("j"): (0, 0, 0, 1),
    ord("k"): (0, 0, 0, -1),
}


class GroundStation(Node):
    def __init__(self, namespace, height):
        super().__init__("pluto_gcs", namespace=namespace)
        self.height = height
        self.manual = False
        self.state = None
        self.state_at = -math.inf
        self.notice = "Waiting for the drone manager"
        self.pending = None
        self.create_subscription(DroneState, "state", self._on_state, 10)
        self.velocity = self.create_publisher(Twist, "cmd_vel", 1)
        self.override = self.create_publisher(
            PlutoMsg, "rc_override", QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.actions = {name: self.create_client(Trigger, name) for name in ("arm", "hold", "land", "disarm")}
        self.takeoff = self.create_client(Takeoff, "takeoff")

    def _on_state(self, state):
        self.state, self.state_at = state, time.monotonic()

    def _live_state(self):
        return self.state if time.monotonic() - self.state_at < 0.7 else None

    def _call(self, name):
        if self.pending is not None and not self.pending.done():
            self.notice = "Waiting for the previous command"
            return
        if name == "takeoff":
            client = self.takeoff
            request = Takeoff.Request(altitude_m=self.height)
        else:
            client, request = self.actions[name], Trigger.Request()
        if not client.service_is_ready():
            self.notice = f"{name} unavailable. Check the manager and telemetry_only setting."
            return
        self.notice = f"{name} requested"
        self.pending = client.call_async(request)
        self.pending.add_done_callback(lambda result: self._show_reply(name, result))

    def _show_reply(self, name, future):
        try:
            reply = future.result()
            self.notice = reply.message if reply.success else f"{name} rejected: {reply.message}"
        except Exception as error:
            self.notice = f"{name} failed: {error}"

    def _move(self, direction):
        state = self._live_state()
        if state is None or not state.link_ok or not state.rc_streaming or not state.armed:
            self.notice = "Movement needs a live RC stream and an armed drone"
            return
        x, y, z, yaw = direction
        if self.manual:
            if state.state not in ("TAKEOFF", "ACQUIRING", "FLYING", "LANDING", "MANUAL"):
                self.notice = "Manual override is available in flight"
                return
            profile = rc.RcProfile(
                legacy_alt_hold=state.legacy_alt_hold, alt_hold_deadband=state.alt_hold_deadband,
                midrc=state.rc_mid, roll_pitch_deadband=state.roll_pitch_deadband,
                rate8=state.rc_rate, expo8=state.rc_expo, max_angle_deg=state.max_angle_deg,
            )
            tilt = rc.angle_to_stick(6.0, profile.max_angle_deg, profile)
            self.override.publish(PlutoMsg(
                rc_roll=profile.midrc - y * tilt, rc_pitch=profile.midrc + x * tilt,
                rc_throttle=rc.climb_rate_to_throttle(z * 0.25, profile),
                rc_yaw=profile.midrc - yaw * 350,
                rc_aux1=rc.AUX1_MAG, rc_aux2=rc.AUX2_DEV_OFF,
                rc_aux3=rc.AUX3_ALT_HOLD, rc_aux4=rc.ARM_ON))
        elif state.state == "FLYING" and state.pose_valid:
            cmd = Twist()
            cmd.linear.x, cmd.linear.y, cmd.linear.z = x * 0.22, y * 0.22, z * 0.20
            cmd.angular.z = yaw * 0.55
            self.velocity.publish(cmd)
        else:
            self.notice = "Stabilized movement needs FLYING and valid pose"

    def key(self, key):
        if key in DIRECTIONS:
            self._move(DIRECTIONS[key])
            return
        if key == ord("m"):
            self.manual = not self.manual
            self.notice = "Manual keys ready" if self.manual else "Stabilized keys ready"
            state = self._live_state()
            if not self.manual and state is not None and state.state == "MANUAL":
                self._call("hold")
            return
        action = {ord("r"): "arm", ord("t"): "takeoff", ord("h"): "hold",
                  ord("l"): "land", ord("X"): "disarm"}.get(key)
        if action:
            self._call(action)

    def display(self):
        mode = "Manual (body axes)" if self.manual else "Stabilized (arena axes)"
        lines = [f"Pluto ground station {self.get_namespace()}", f"Movement keys: {mode}"]
        state = self._live_state()
        if state is None:
            lines.append("No recent manager state")
        else:
            arm_status = "ARMED" if state.armed else "disarmed"
            if not state.link_ok:
                arm_status = "arm status unknown"
            lines.append(f"MSP: {'connected' if state.link_ok else 'waiting'}   "
                         f"RC: {'streaming' if state.rc_streaming else 'off'}   "
                         f"{state.state}   {arm_status}")
            if state.link_ok:
                pose = state.pose.position
                lines.extend([
                    f"Battery {state.vbat_v:.2f} V ({state.battery_pct}%)   I2C errors {state.i2c_errors}   "
                    f"firmware flags 0x{state.flight_flags:04x}",
                    f"Roll {state.roll_deg:+.1f}°   pitch {state.pitch_deg:+.1f}°   heading {state.heading_deg:.0f}°",
                    f"ToF {metres(state.tof_range_m)} ({'fused' if state.tof_active else 'inactive'})   "
                    f"baro {metres(state.baro_alt_m)}   onboard Z {metres(state.fw_alt_m)}   "
                    f"IMU {'fresh' if state.imu_active else 'waiting'}",
                    f"Fused XYZ {xyz(pose) if state.pose_valid else 'waiting for camera pose'}   "
                    f"target {xyz(state.target) if state.state in ('TAKEOFF', 'FLYING', 'LANDING') else '—'}",
                ])
                if state.rc_streaming:
                    lines.append(f"RC out (roll pitch throttle yaw AUX1–4): {' '.join(map(str, state.rc_sent))}")
        lines.extend(["", "Arrows: move   U/D: climb/descend   J/K: yaw   M: toggle manual",
                      f"R: arm   T: take off ({self.height:g} m)   H: hold   L: land   Shift+X: disarm   Esc: exit",
                      "Movement keys send commands while repeating. Release to stop moving.", "", self.notice])
        return lines


def metres(value):
    return f"{value:.2f} m" if math.isfinite(value) else "—"


def xyz(point):
    return f"{point.x:+.2f}, {point.y:+.2f}, {point.z:+.2f} m"


def console(screen, node):
    screen.nodelay(True)
    screen.keypad(True)
    curses.flushinp()
    next_draw = 0.0
    while rclpy.ok():
        rclpy.spin_once(node, timeout_sec=0.0)
        key = screen.getch()
        if key == 27:
            break
        if key != -1:
            node.key(key)
        now = time.monotonic()
        if now >= next_draw:
            screen.erase()
            rows, cols = screen.getmaxyx()
            for row, line in enumerate(node.display()[:rows - 1]):
                screen.addnstr(row, 0, line, max(0, cols - 1))
            screen.refresh()
            next_draw = now + 0.15
        time.sleep(0.02)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--namespace", default="/pluto_2")
    parser.add_argument("--takeoff-height", type=float, default=0.60, help="Height gain in metres")
    args = parser.parse_args(remove_ros_args(sys.argv)[1:])
    if not math.isfinite(args.takeoff_height) or args.takeoff_height <= 0.0:
        parser.error("--takeoff-height must be positive and finite")
    rclpy.init()
    node = GroundStation(args.namespace, args.takeoff_height)
    try:
        curses.wrapper(console, node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
