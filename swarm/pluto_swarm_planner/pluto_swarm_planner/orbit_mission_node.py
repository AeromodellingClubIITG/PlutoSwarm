#!/usr/bin/env python3
"""Two-drone diametric orbit mission.

Two Pluto drones start anywhere on the floor. The node:

  PREFLIGHT  waits until both managers are IDLE, linked, tracked by the ceiling camera
  TAKEOFF    calls /pluto_N/takeoff on both and waits for FLYING
  NAV        flies each drone to its entry point on the circle (A at theta0, B at theta0 + pi),
             splitting heights if the straight paths would pass too close
  ALIGN      turns both drones to face each other
  SETTLE     waits until both sit on their entry points
  ORBIT      rotates the pair about the centre, always diametrically opposite. The radius
             grows automatically when tracking error eats into the separation budget, and the
             spin slows down when a drone lags its setpoint
  SPIN-DOWN  ramps the spin to zero after the requested laps
  LAND       calls /pluto_N/land on both

Operator keys in this terminal: ENTER starts the take-off, Ctrl-C lands both drones, and
d pressed twice within 2 s DISARMS both drones at once (motors stop, they fall if airborne).

Only position setpoints leave this node (/pluto_N/cmd_target). The drone_manager remains the
only RC/MSP sender, and the safety_monitor keeps its repel / emergency-land authority.

Every tuning knob is a ROS parameter. Load them from config/orbit_mission.yaml and change the
live ones while flying, e.g.  ros2 param set /orbit_mission_node omega 0.25
"""

import collections
import math
import os
import select
import sys
import threading
import time
from types import SimpleNamespace

import numpy as np
import rclpy
import rclpy.executors
from geometry_msgs.msg import PoseStamped
from rcl_interfaces.msg import ParameterDescriptor, SetParametersResult
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import String
from std_srvs.srv import Trigger

from pluto_interfaces.msg import DroneState, PositionTarget, SwarmSafety
from pluto_interfaces.srv import Takeoff

from pluto_swarm_planner.core.orbit_core import (
    choose_entry_angle, circle_point, fence_radius, min_jerk_s, min_jerk_sdot, opposition_error,
    orbit_setpoints, plan_transit, radius_target, rate_limit, required_radius, speed_governor,
    wrap_pi,
)

# name: (default, description, live-tunable while flying)
PARAMS = {
    "drone_ids":        ([1, 2], "the two drone ids (ArUco tag / /pluto_N namespace)", False),
    "altitude":         (0.60, "orbit height (m, pose-source frame)", False),
    "center_mode":      ("auto", "auto | room | midpoint | fixed", False),
    "center_x":         (1.5, "orbit centre x when center_mode = fixed (m)", False),
    "center_y":         (1.5, "orbit centre y when center_mode = fixed (m)", False),
    "geofence":         ("", "geofence YAML path; limits the radius to walls + camera view", False),
    "radius":           (0.45, "requested orbit radius (m); drones are 2*radius apart", True),
    "r_min":            (0.30, "never orbit tighter than this (m)", True),
    "r_max":            (0.58, "never orbit wider than this (m)", True),
    "radius_rate":      (0.05, "max radius change speed (m/s)", True),
    "d_safe":           (0.50, "minimum drone-to-drone distance (m); match safety_monitor freeze_dist", True),
    "sep_margin":       (0.08, "extra separation on top of d_safe (m)", True),
    "safety_max_sep":   (1.50, "safety_monitor max_sep_dist (m); caps radius so cohesion never fights us", True),
    "omega":            (0.30, "requested spin rate (rad/s)", True),
    "omega_accel":      (0.06, "spin-up / spin-down limit (rad/s^2)", True),
    "direction":        (1, "+1 counter-clockwise, -1 clockwise (seen from above)", True),
    "v_tan_max":        (0.20, "max tangential speed R*w (m/s); keep below manager v_max_xy", True),
    "a_cen_max":        (0.20, "max centripetal accel R*w^2 (m/s^2)", True),
    "err_tau":          (0.6, "tracking-error low-pass time constant (s)", True),
    "err_slow":         (0.12, "start slowing the spin above this tracking error (m)", True),
    "err_stop":         (0.30, "stop the spin at this tracking error (m)", True),
    "err_abort_s":      (3.0, "land if tracking error stays above err_stop this long (s)", True),
    "laps":             (3.0, "number of revolutions; 0 = until Ctrl-C", True),
    "yaw_mode":         ("face_each_other", "face_each_other | tangent | fixed", True),
    "nav_speed":        (0.15, "average transit speed to the entry points (m/s)", False),
    "climb_speed":      (0.12, "vertical speed for the height split (m/s)", False),
    "transit_dz":       (0.30, "height split for drone B if transit paths cross (m)", False),
    "yaw_rate":         (0.6, "turn rate while aligning yaw (rad/s)", False),
    "nav_tol":          (0.12, "entry point reached when error < this (m)", False),
    "nav_settle":       (2.0, "seconds both drones must stay inside nav_tol", False),
    "takeoff_timeout":  (40.0, "seconds to reach FLYING after takeoff call", False),
    "pose_loss_tolerance": (1.0, "keep going while a FLYING drone's camera pose is invalid this long (s); "
                                 "cover drone_manager pose_loss_land_after so its own hold can recover", True),
    "require_safety":   (True, "refuse to fly without /swarm/safety (safety_monitor)", False),
    "auto_start":       (False, "skip the 'press ENTER to take off' prompt", False),
    "rate_hz":          (20.0, "setpoint rate (Hz)", False),
    "display":          (True, "live terminal dashboard (False = plain log lines)", False),
    "display_hz":       (5.0, "dashboard refresh rate (Hz)", False),
}
YAW_MODES = ("face_each_other", "tangent", "fixed")


class Abort(Exception):
    """Raised inside the mission to stop and land."""


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class OrbitMissionNode(Node):
    def __init__(self):
        super().__init__("orbit_mission_node")
        for name, (default, desc, live) in PARAMS.items():
            self.declare_parameter(name, default, ParameterDescriptor(
                description=desc + ("" if live else " [fixed at start]")))
        self.cfg = SimpleNamespace(**{n: self.get_parameter(n).value for n in PARAMS})
        problem = self._check(self.cfg)
        if problem:
            raise ValueError(f"bad orbit parameters: {problem}")
        self.add_on_set_parameters_callback(self._on_params)

        self.ids = [int(i) for i in self.cfg.drone_ids]
        if len(self.ids) != 2 or self.ids[0] == self.ids[1]:
            raise ValueError(f"drone_ids must be two different ids, got {self.ids}")
        self.lock = threading.RLock()
        self.states = {i: None for i in self.ids}
        self.state_rx = {i: -1e9 for i in self.ids}
        self.poses = {i: None for i in self.ids}
        self.has_filtered = {i: False for i in self.ids}
        self.pose_lost_since = {i: None for i in self.ids}
        self.safety, self.safety_rx = None, -1e9

        for i in self.ids:
            self.create_subscription(DroneState, f"/pluto_{i}/state", self._state_cb(i), 10)
            self.create_subscription(PoseStamped, f"/pluto_{i}/filtered_pose", self._pose_cb(i), 10)
        self.create_subscription(SwarmSafety, "/swarm/safety", self._safety_cb, 10)
        self.pub_target = {i: self.create_publisher(PositionTarget, f"/pluto_{i}/cmd_target", 10)
                           for i in self.ids}
        self.pub_phase = self.create_publisher(String, "/swarm/phase", 10)
        self.srv_takeoff = {i: self.create_client(Takeoff, f"/pluto_{i}/takeoff") for i in self.ids}
        self.srv_land = {i: self.create_client(Trigger, f"/pluto_{i}/land") for i in self.ids}
        self.srv_disarm = {i: self.create_client(Trigger, f"/pluto_{i}/disarm") for i in self.ids}

        # mission / dashboard state
        self.phase = "PREFLIGHT"
        self.t0 = time.monotonic()
        self.airborne = False
        self.landed = False
        self.events = collections.deque(maxlen=6)
        self.targets = {i: None for i in self.ids}          # (pos, vel, yaw) last sent
        self.err = {i: 0.0 for i in self.ids}               # raw XY tracking error
        self.err_f = {i: 0.0 for i in self.ids}             # filtered
        self.center = None
        self.r_fence = math.inf
        self.R = self.Rdot = self.omega = self.theta = 0.0
        self.r_need = self.r_tgt = 0.0
        self.omega_cap = self.gov = 0.0
        self.laps_done = 0.0
        self.hold_reason = ""
        self.sep = self.sep_min_seen = math.inf
        self.opp_err = 0.0
        self.transit = ""
        self._last_draw = 0.0
        self._enter = threading.Event()      # ENTER pressed (pre-takeoff confirmation)
        self._disarm_armed_at = None         # first 'd' press time, waiting for the second
        self.disarmed = False                # operator kill: mission stops, no landing
        self._disarm_raised = False
        self._drawn = False
        self.gf = None
        if self.cfg.geofence:
            from pluto_rc_interface.geofence import load as load_geofence
            self.gf = load_geofence(self.cfg.geofence)

    # ------------------------------------------------------------------ parameters
    @staticmethod
    def _check(c):
        if not 0.0 < c.r_min <= c.r_max:
            return "need 0 < r_min <= r_max"
        if c.direction not in (1, -1):
            return "direction must be +1 or -1"
        if c.yaw_mode not in YAW_MODES:
            return f"yaw_mode must be one of {YAW_MODES}"
        if c.omega < 0 or c.omega_accel <= 0 or c.radius_rate <= 0:
            return "omega >= 0, omega_accel > 0, radius_rate > 0"
        if not 0.0 < c.err_slow < c.err_stop:
            return "need 0 < err_slow < err_stop"
        if c.d_safe <= 0 or c.v_tan_max <= 0 or c.a_cen_max <= 0 or c.laps < 0:
            return "d_safe, v_tan_max, a_cen_max must be > 0 and laps >= 0"
        if not 0.0 <= c.pose_loss_tolerance <= 3.0:
            return "pose_loss_tolerance must be within 0..3 s"
        return None

    def _on_params(self, params):
        new = SimpleNamespace(**vars(self.cfg))
        for p in params:
            if p.name not in PARAMS:
                continue
            if not PARAMS[p.name][2] and p.value != getattr(self.cfg, p.name):
                return SetParametersResult(successful=False, reason=f"{p.name} is fixed at start")
            default = PARAMS[p.name][0]
            value = float(p.value) if isinstance(default, float) and isinstance(p.value, int) else p.value
            if type(value) is not type(default):
                return SetParametersResult(successful=False, reason=f"{p.name} must be {type(default).__name__}")
            setattr(new, p.name, value)
        problem = self._check(new)
        if problem:
            return SetParametersResult(successful=False, reason=problem)
        changed = [f"{n}={getattr(new, n)}" for n in PARAMS if getattr(new, n) != getattr(self.cfg, n)]
        self.cfg = new                                  # atomic swap, read once per tick
        if changed:
            self._event("tuned " + ", ".join(changed))
        return SetParametersResult(successful=True)

    # ------------------------------------------------------------------ callbacks
    def _now(self):
        return time.monotonic()

    def _state_cb(self, i):
        def cb(msg):
            with self.lock:
                self.states[i] = msg
                self.state_rx[i] = self._now()
                if not self.has_filtered[i] and msg.pose_valid:
                    p = msg.pose.position
                    self.poses[i] = np.array([p.x, p.y, p.z])
        return cb

    def _pose_cb(self, i):
        def cb(msg):
            p = msg.pose.position
            with self.lock:
                self.has_filtered[i] = True
                self.poses[i] = np.array([p.x, p.y, p.z])
        return cb

    def _safety_cb(self, msg):
        self.safety, self.safety_rx = msg, self._now()

    def pose(self, i):
        with self.lock:
            p = self.poses[i]
            return None if p is None else p.copy()

    def yaw(self, i):
        with self.lock:
            s = self.states[i]
            return yaw_of(s.pose.orientation) if s is not None else 0.0

    # ------------------------------------------------------------------ helpers
    def _event(self, text, level="info"):
        stamp = time.monotonic() - self.t0
        self.events.append(f"{stamp:6.1f}s {level.upper():5s} {text}")
        if not self.cfg.display:            # rclpy forbids one call site with changing severity
            log = self.get_logger()
            if level == "error":
                log.error(text)
            elif level == "warn":
                log.warning(text)
            else:
                log.info(text)

    def _set_phase(self, phase):
        self.phase = phase
        self.pub_phase.publish(String(data=f"orbit:{phase.lower()}"))
        self._event(f"phase -> {phase}")

    def _faults(self, flying=True):
        """Return a reason string when it is unsafe to continue, else None."""
        now = self._now()
        c = self.cfg
        if c.require_safety and now - self.safety_rx > 1.0:
            return "safety_monitor not publishing /swarm/safety"
        if self.safety is not None and now - self.safety_rx < 1.0 and self.safety.emergency_land:
            return f"safety_monitor emergency land: {self.safety.reason}"
        for i in self.ids:
            s = self.states[i]
            if s is None or now - self.state_rx[i] > 1.0:
                return f"pluto_{i} state stale"
            if not s.link_ok:
                return f"pluto_{i} MSP link lost"
            if not flying:
                continue
            if s.state != "FLYING":
                return f"pluto_{i} left FLYING (state {s.state})"
            # The manager holds position on its own during a short camera dropout and lands if it
            # lasts. Ride out that hold instead of landing both drones on the first invalid pose.
            if s.pose_valid:
                self.pose_lost_since[i] = None
            else:
                if self.pose_lost_since[i] is None:
                    self.pose_lost_since[i] = now
                    self._event(f"pluto_{i} camera pose invalid: manager holding", "warn")
                if now - self.pose_lost_since[i] > c.pose_loss_tolerance:
                    return f"pluto_{i} lost camera tracking for over {c.pose_loss_tolerance:.1f} s"
        return None

    def _publish(self, i, pos, vel, yaw):
        m = PositionTarget()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = "world"
        m.position.x, m.position.y, m.position.z = (float(v) for v in pos)
        m.velocity.x, m.velocity.y, m.velocity.z = (float(v) for v in vel)
        m.yaw = float(wrap_pi(yaw))
        self.pub_target[i].publish(m)
        self.targets[i] = (tuple(pos), tuple(vel), wrap_pi(yaw))

    def _measure(self, dt):
        """Update tracking errors (raw + low-pass), separation and opposition error."""
        alpha = dt / (self.cfg.err_tau + dt)
        pts = {}
        for i in self.ids:
            p, t = self.pose(i), self.targets[i]
            pts[i] = p
            if p is None or t is None:
                continue
            self.err[i] = math.dist(p[:2], t[0][:2])
            self.err_f[i] += alpha * (self.err[i] - self.err_f[i])
        a, b = (pts[i] for i in self.ids)
        if a is not None and b is not None:
            self.sep = float(np.linalg.norm(a - b))
            self.sep_min_seen = min(self.sep_min_seen, self.sep)
            if self.center is not None:
                self.opp_err = opposition_error(a, b, self.center)

    def _sleep_tick(self, tick_start):
        self._draw()
        time.sleep(max(0.0, 1.0 / self.cfg.rate_hz - (time.monotonic() - tick_start)))

    def _call_all(self, clients, request, timeout):
        futures = {}
        for i, cl in clients.items():
            if cl.wait_for_service(timeout_sec=3.0):
                futures[i] = cl.call_async(request)
            else:
                self._event(f"{cl.srv_name} not available", "warn")
        end = time.monotonic() + timeout
        while time.monotonic() < end and not all(f.done() for f in futures.values()):
            self._draw()
            time.sleep(0.05)
        return {i: (f.result() if f.done() else None) for i, f in futures.items()}

    # ------------------------------------------------------------------ mission
    def run(self):
        self._preflight()
        self._takeoff()
        self._navigate()
        self._orbit()
        self.land_all()
        self._set_phase("DONE")
        self._draw(force=True)
        return True

    def _preflight(self):
        self._set_phase("PREFLIGHT")
        self._event(f"waiting for pluto_{self.ids[0]}, pluto_{self.ids[1]}: IDLE + link + valid camera pose")
        end = time.monotonic() + 90.0
        while True:
            with self.lock:
                # pose_valid, not just "a pose arrived once": a drone whose tag is not detected right
                # now must not pass preflight.
                ready = all(s is not None and s.state == "IDLE" and s.link_ok and s.ok_to_arm and s.pose_valid
                            and self.poses[i] is not None for i, s in self.states.items())
            safety_ok = not self.cfg.require_safety or self._now() - self.safety_rx < 1.0
            if ready and safety_ok:
                break
            if time.monotonic() > end:
                raise Abort("preflight timeout: drones not IDLE/tracked"
                            + ("" if safety_ok else " and safety_monitor not running"))
            self._draw()
            time.sleep(0.1)
        if self.gf is None:
            self._event("no geofence given: radius limited only by r_max", "warn")
        if not self.cfg.auto_start:
            self.hold_reason = ">>> BOTH DRONES READY: check propellers and arena, press ENTER to take off (Ctrl-C cancels) <<<"
            self._event("both drones ready: press ENTER to take off")
            self._enter.clear()
            while not self._enter.wait(0.1):
                self._draw()
            self.hold_reason = ""

    def _takeoff(self):
        self._set_phase("TAKEOFF")
        pending = dict(self.srv_takeoff)
        self.airborne = True                 # from here on, any abort lands
        for attempt in range(3):
            res = self._call_all(pending, Takeoff.Request(altitude_m=float(self.cfg.altitude)), 20.0)
            for i, r in res.items():
                self._event(f"pluto_{i} takeoff: {r.message if r else 'no response'}")
            pending = {i: c for i, c in pending.items() if not (res.get(i) and res[i].success)}
            if not pending:
                break
            time.sleep(2.0)
        if pending:
            raise Abort(f"takeoff refused by {sorted(pending)}")
        end = time.monotonic() + self.cfg.takeoff_timeout
        while not all(s is not None and s.state == "FLYING" for s in self.states.values()):
            if time.monotonic() > end:
                raise Abort("drones did not reach FLYING (camera acquisition?)")
            self._draw()
            time.sleep(0.1)
        self._event("both drones FLYING")
        self._hold_still(2.0)

    def _hold_still(self, seconds):
        """Stream hold setpoints at the current pose (used after takeoff)."""
        hold = {i: (self.pose(i), self.yaw(i)) for i in self.ids}
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            t = time.monotonic()
            fault = self._faults()
            if fault:
                raise Abort(fault)
            for i, (p, y) in hold.items():
                self._publish(i, p, (0.0, 0.0, 0.0), y)
            self._measure(1.0 / self.cfg.rate_hz)
            self._sleep_tick(t)

    def _resolve_center(self):
        c = self.cfg
        mode = c.center_mode
        if mode == "auto":
            mode = "room" if self.gf is not None and self.gf.room is not None else "midpoint"
        if mode == "room":
            if self.gf is None or self.gf.room is None:
                raise Abort("center_mode=room needs a geofence with a room section")
            return tuple(self.gf.room.center), "room centre"
        if mode == "fixed":
            return (c.center_x, c.center_y), "fixed"
        if mode == "midpoint":
            a, b = (self.pose(i) for i in self.ids)
            return (float((a[0] + b[0]) / 2), float((a[1] + b[1]) / 2)), "midpoint of the drones"
        raise Abort(f"unknown center_mode {c.center_mode!r}")

    def _compute_fence(self):
        if self.gf is None:
            return math.inf
        room_c = room_h = cam_c = cam_h = None
        if self.gf.room is not None:
            r = self.gf.room
            inset = r.wall_margin + 0.18          # drone_manager clamps targets this far from walls
            room_c, room_h = r.center, (r.size[0] / 2 - inset, r.size[1] / 2 - inset)
        hx, hy = self.gf.half_extents(self.cfg.altitude)
        cam_c, cam_h = self.gf.camera_xy, (hx, hy)
        return fence_radius(self.center, room_c, room_h, cam_c, cam_h)

    def r_max_eff(self):
        c = self.cfg
        return min(c.r_max, self.r_fence, c.safety_max_sep / 2.0 - 0.03)

    def _segment(self, goals, duration, yaw_goals=None):
        """Fly every drone in `goals` from its current setpoint to the goal on one min-jerk clock."""
        starts = {i: np.array(self.targets[i][0]) for i in self.ids}
        yaw0 = {i: self.targets[i][2] for i in self.ids}
        goals = {i: np.asarray(goals.get(i, starts[i]), float) for i in self.ids}
        yaw_goals = yaw_goals or {}
        t0 = time.monotonic()
        while True:
            tick = time.monotonic()
            fault = self._faults()
            if fault:
                raise Abort(fault)
            u = min(1.0, (tick - t0) / duration)
            s, sd = min_jerk_s(u), min_jerk_sdot(u, duration)
            for i in self.ids:
                d = goals[i] - starts[i]
                dyaw = wrap_pi(yaw_goals.get(i, yaw0[i]) - yaw0[i])
                self._publish(i, starts[i] + s * d, sd * d, yaw0[i] + s * dyaw)
            self._measure(1.0 / self.cfg.rate_hz)
            if u >= 1.0:
                return
            self._sleep_tick(tick)

    def _navigate(self):
        c = self.cfg
        self._set_phase("NAV")
        self.center, how = self._resolve_center()
        self.r_fence = self._compute_fence()
        self.r_need = required_radius(c.d_safe, c.sep_margin, 0.0, 0.0)
        self.R, ok = radius_target(c.radius, self.r_need, c.r_min, self.r_max_eff())
        if not ok:
            raise Abort(f"no safe radius: need {self.r_need:.2f} m but max is {self.r_max_eff():.2f} m "
                        f"(walls/camera/safety_max_sep)")
        self._event(f"centre {how} ({self.center[0]:.2f}, {self.center[1]:.2f}), start radius {self.R:.2f} m")

        a, b = self.ids
        pa, pb = self.pose(a), self.pose(b)
        self.theta, _ = choose_entry_angle(pa, pb, self.center, self.R)
        z = c.altitude
        goal = {a: np.r_[circle_point(self.center, self.R, self.theta), z],
                b: np.r_[circle_point(self.center, self.R, self.theta + math.pi), z]}
        start = {a: np.r_[pa[:2], z], b: np.r_[pb[:2], z]}
        plan, sep = plan_transit(start[a], start[b], goal[a], goal[b], c.d_safe + c.sep_margin, c.transit_dz)
        if plan is None:
            raise Abort(f"transit paths cross (closest {sep:.2f} m) even with a {c.transit_dz:.2f} m height split")
        if plan == "z_slice" and self.gf is not None and z + c.transit_dz > self.gf.z_max:
            raise Abort("height split would exceed the geofence ceiling")
        self.transit = f"{plan}, closest approach {sep:.2f} m"
        self._event(f"entry A {math.degrees(self.theta):.0f} deg / B {math.degrees(self.theta + math.pi) % 360:.0f} deg, "
                    f"transit {self.transit}")

        for i in self.ids:                         # start from where the drones really are
            self.targets[i] = (tuple(self.pose(i)), (0.0, 0.0, 0.0), self.yaw(i))
        dist = max(np.linalg.norm(goal[i][:2] - self.pose(i)[:2]) for i in self.ids)
        t_xy = max(3.0, 1.875 * dist / c.nav_speed)  # min-jerk peak speed = 1.875 * average
        if plan == "z_slice":
            up = np.array([0.0, 0.0, c.transit_dz])
            self._segment({a: start[a], b: start[b] + up}, max(2.0, c.transit_dz / c.climb_speed * 1.875))
            self._segment({a: goal[a], b: goal[b] + up}, t_xy)
            self._segment({b: goal[b]}, max(2.0, c.transit_dz / c.climb_speed * 1.875))
        else:
            self._segment(goal, t_xy)

        self._set_phase("ALIGN")
        self._fixed_yaw = {i: self.targets[i][2] for i in self.ids}   # used by yaw_mode = fixed
        yaw_goal = {i: self._orbit_yaw(i, th) for i, th in zip(self.ids, (self.theta, self.theta + math.pi))}
        turn = max(abs(wrap_pi(yaw_goal[i] - self.targets[i][2])) for i in self.ids)
        self._segment({}, max(1.5, 1.875 * turn / c.yaw_rate), yaw_goal)

        self._set_phase("SETTLE")
        inside_since, end = None, time.monotonic() + 20.0
        while True:
            tick = time.monotonic()
            fault = self._faults()
            if fault:
                raise Abort(fault)
            for i in self.ids:
                self._publish(i, self.targets[i][0], (0.0, 0.0, 0.0), self.targets[i][2])
            self._measure(1.0 / c.rate_hz)
            if max(self.err.values()) < c.nav_tol:
                inside_since = inside_since or tick
                if tick - inside_since >= c.nav_settle:
                    return
            else:
                inside_since = None
            if tick > end:
                raise Abort(f"drones did not settle on entry points (errors "
                            f"{', '.join(f'{e:.2f}' for e in self.err.values())} m)")
            self._sleep_tick(tick)

    def _orbit_yaw(self, i, angle):
        """Yaw for a drone sitting at `angle` on the circle."""
        mode = self.cfg.yaw_mode
        if mode == "face_each_other":
            return angle + math.pi                       # look at the centre = look at the partner
        if mode == "tangent":
            return angle + self.cfg.direction * math.pi / 2
        return self._fixed_yaw[i]

    def _orbit(self):
        self._set_phase("ORBIT")
        self.omega, self.laps_done = 0.0, 0.0
        for i in self.ids:
            self.err_f[i] = self.err[i]
        travelled, bad_since, spin_down, stopped_at = 0.0, None, False, None
        last = time.monotonic()
        while True:
            tick = time.monotonic()
            dt = min(max(tick - last, 1e-3), 0.2)
            last = tick
            c = self.cfg                                 # one consistent snapshot per tick
            fault = self._faults()
            if fault:
                raise Abort(fault)
            self._measure(dt)

            # radius: requested, grown to cover tracking error, clipped to walls/camera/safety
            worst = max(self.err_f.values())
            self.r_need = required_radius(c.d_safe, c.sep_margin, *self.err_f.values())
            self.r_tgt, feasible = radius_target(c.radius, self.r_need, c.r_min, self.r_max_eff())
            r_new = rate_limit(self.R, self.r_tgt, c.radius_rate, dt)
            self.Rdot, self.R = (r_new - self.R) / dt, r_new

            # spin: requested, capped by speed/accel at this radius, slowed by tracking error
            self.omega_cap = min(c.v_tan_max / self.R, math.sqrt(c.a_cen_max / self.R))
            self.gov = speed_governor(worst, c.err_slow, c.err_stop)
            safety = self.safety
            reasons = []
            if not feasible:
                reasons.append(f"radius needs {self.r_need:.2f} > max {self.r_max_eff():.2f}")
            if self.sep < c.d_safe:
                reasons.append(f"separation {self.sep:.2f} < d_safe {c.d_safe:.2f}")
            frozen = safety is not None and safety.freeze
            if frozen:
                reasons.append(f"safety freeze: {safety.reason}")
            if self.hold_reason != "; ".join(reasons) and reasons:
                self._event("holding: " + "; ".join(reasons), "warn")
            self.hold_reason = "; ".join(reasons)

            # brake early: stopping angle at constant decel is w^2 / (2 * accel)
            remaining = c.laps * 2 * math.pi - travelled
            if c.laps > 0 and remaining <= self.omega ** 2 / (2 * c.omega_accel) + 1e-3 and not spin_down:
                spin_down = True
                self._set_phase("SPIN-DOWN")
            mag = 0.0 if (reasons or spin_down) else min(c.omega, self.omega_cap) * self.gov
            goal = c.direction * mag
            if frozen:
                self.omega = 0.0                          # stop at once; safety_vel does the repel
            else:
                self.omega = rate_limit(self.omega, goal, c.omega_accel, dt)
            self.omega = max(-self.omega_cap, min(self.omega_cap, self.omega))
            self.theta = wrap_pi(self.theta + self.omega * dt)
            travelled += abs(self.omega) * dt
            self.laps_done = travelled / (2 * math.pi)

            for (pos, vel, ang), i in zip(orbit_setpoints(self.center, self.R, self.Rdot, self.theta,
                                                          self.omega, c.altitude), self.ids):
                self._publish(i, pos, vel, self._orbit_yaw(i, ang))

            if worst > c.err_stop:
                bad_since = bad_since or tick
                if tick - bad_since > c.err_abort_s:
                    raise Abort(f"tracking error {worst:.2f} m above err_stop for {c.err_abort_s:.0f} s")
            else:
                bad_since = None
            if spin_down and abs(self.omega) < 1e-3:
                stopped_at = stopped_at or tick
                if tick - stopped_at > 2.0:
                    return
            self._sleep_tick(tick)

    def land_all(self):
        if self.landed or not self.airborne or self.disarmed:
            return
        self._set_phase("LAND")
        res = self._call_all(self.srv_land, Trigger.Request(), 10.0)
        for i, r in res.items():
            self._event(f"pluto_{i} land: {r.message if r else 'no response'}")
        end = time.monotonic() + 30.0
        while time.monotonic() < end and not self.disarmed:
            if all(s is not None and s.state == "IDLE" for s in self.states.values()):
                self._event("both drones landed")
                break
            self._draw()
            time.sleep(0.1)
        else:
            self._event("touchdown unconfirmed; drone managers keep landing", "warn")
        self.landed = True

    # ------------------------------------------------------------------ operator keys
    def on_key(self, ch):
        """Called from the keyboard thread for every key pressed in this terminal."""
        if ch in ("\n", "\r"):
            self._enter.set()
            return
        if ch.lower() != "d" or self.disarmed:
            return
        now = time.monotonic()
        if self._disarm_armed_at is None or now - self._disarm_armed_at > 2.0:
            self._disarm_armed_at = now
            self._event("press d again within 2 s to DISARM BOTH drones (they fall if airborne)", "warn")
            return
        self._disarm_armed_at = None
        self.disarm_all()

    def disarm_all(self):
        """Operator kill switch: disarm both drones now and stop the mission without landing."""
        self.disarmed = True
        self._event("OPERATOR DISARM: disarming both drones", "error")
        futures = {}
        for i, cl in self.srv_disarm.items():
            if cl.service_is_ready():
                futures[i] = cl.call_async(Trigger.Request())
            else:
                self._event(f"{cl.srv_name} not available", "error")
        end = time.monotonic() + 3.0
        while time.monotonic() < end and not all(f.done() for f in futures.values()):
            time.sleep(0.05)
        for i, f in futures.items():
            r = f.result() if f.done() else None
            self._event(f"pluto_{i} disarm: {r.message if r else 'no response'}",
                        "info" if r and r.success else "error")

    def _check_operator(self):
        """Stop the mission loop (once) after an operator disarm."""
        if (self.disarmed and not self._disarm_raised
                and threading.current_thread() is threading.main_thread()):
            self._disarm_raised = True
            raise Abort("operator disarm")

    # ------------------------------------------------------------------ dashboard
    def _draw(self, force=False):
        self._check_operator()
        c = self.cfg
        if not c.display:
            return
        now = time.monotonic()
        if not force and now - self._last_draw < 1.0 / c.display_hz:
            return
        self._last_draw = now
        lines = self._render()
        out = ("\033[2J" if not self._drawn else "") + "\033[H" + "\n".join(l + "\033[K" for l in lines) + "\033[J"
        self._drawn = True
        sys.stdout.write(out)
        sys.stdout.flush()

    def _render(self):
        c = self.cfg
        f = lambda v, w=6, p=2: f"{v:{w}.{p}f}" if v is not None and math.isfinite(v) else " " * (w - 1) + "-"
        laps = f"{self.laps_done:.2f} / {c.laps:.2f}" if c.laps > 0 else f"{self.laps_done:.2f} / inf"
        safety = self.safety
        if self._now() - self.safety_rx > 1.0:
            sm = "NOT RUNNING" + (" (required!)" if c.require_safety else "")
        elif safety.emergency_land:
            sm = "EMERGENCY LAND"
        elif safety.freeze:
            sm = f"FREEZE ({safety.reason})"
        elif safety.bring_closer:
            sm = "COHESION active (2R above safety max_sep_dist?)"
        else:
            sm = "OK"
        cx, cy = self.center if self.center else (float("nan"), float("nan"))
        L = [
            f" PLUTO DIAMETRIC ORBIT   phase {self.phase:<9s}  t {time.monotonic() - self.t0:6.1f} s   laps {laps}",
            " " + "-" * 92,
            f" centre ({f(cx)}, {f(cy)})   alt {c.altitude:.2f} m   dir {'CCW' if c.direction > 0 else 'CW'}"
            f"   yaw {c.yaw_mode}   transit {self.transit or '-'}",
            f" radius  request {c.radius:.2f}  need {f(self.r_need, 4)}  target {f(self.r_tgt, 4)}"
            f"  now {f(self.R, 4)}   limits [{c.r_min:.2f}, {f(self.r_max_eff(), 4)}]"
            f"  (r_max {c.r_max:.2f}, fence {f(self.r_fence, 4)}, safety {c.safety_max_sep / 2 - 0.03:.2f})",
            f" omega   request {c.omega:.2f}  cap {f(self.omega_cap, 4)}  governor {self.gov:4.2f}"
            f"  now {self.omega:+5.2f} rad/s   v_tan {abs(self.omega) * self.R:4.2f} m/s"
            f"   a_c {self.omega ** 2 * self.R:4.2f} m/s2   theta {math.degrees(self.theta):6.1f} deg",
            f" separation now {f(self.sep, 4)} m  min seen {f(self.sep_min_seen, 4)} m"
            f"  must stay >= {c.d_safe:.2f}   opposition error {math.degrees(self.opp_err):+5.1f} deg",
            f" hold    {self.hold_reason or '-'}",
            f" safety  {sm}",
            " " + "-" * 92,
            "  id  state      link trk  batt   position (x, y, z)        target (x, y, z)        err   err_f  yaw",
        ]
        for i in self.ids:
            s, p, t = self.states[i], self.pose(i), self.targets[i]
            st = s.state if s else "OFFLINE"
            link = "ok " if s and s.link_ok else "-- "
            trk = "ok " if s and s.pose_valid else "-- "
            bat = f"{s.vbat_v:4.2f}V" if s else "  -  "
            pos = f"({f(p[0], 5)},{f(p[1], 5)},{f(p[2], 5)})" if p is not None else " " * 20
            tg = f"({f(t[0][0], 5)},{f(t[0][1], 5)},{f(t[0][2], 5)})" if t else " " * 20
            L.append(f"  {i:<3d} {st:<10s} {link}  {trk} {bat}  {pos:<24s}  {tg:<22s} {self.err[i]:5.2f} "
                     f"{self.err_f[i]:5.2f}  {math.degrees(self.yaw(i)):+6.1f}")
        L += [
            " " + "-" * 92,
            f" tuning  err_slow {c.err_slow:.2f}  err_stop {c.err_stop:.2f}  d_safe {c.d_safe:.2f}"
            f"  sep_margin {c.sep_margin:.2f}  v_tan_max {c.v_tan_max:.2f}  a_cen_max {c.a_cen_max:.2f}"
            f"  omega_accel {c.omega_accel:.2f}  radius_rate {c.radius_rate:.2f}",
            "   live: ros2 param set /orbit_mission_node <radius|omega|direction|laps|yaw_mode|...> <value>",
            "   stop: Ctrl-C here lands both drones   kill: press d twice (within 2 s) to DISARM both",
            " " + "-" * 92,
        ]
        L += [" " + e for e in self.events]
        return L


def _keyboard(node):
    """Read single keys from the controlling terminal and hand them to the node."""
    if not sys.stdin.isatty():
        node._event("stdin is not a terminal: keyboard disarm disabled", "warn")
        return None
    import termios
    import tty
    fd = sys.stdin.fileno()
    saved = termios.tcgetattr(fd)
    tty.setcbreak(fd)                    # keys arrive without ENTER; Ctrl-C still raises SIGINT
    stop = threading.Event()

    def loop():
        while not stop.is_set():
            if select.select([fd], [], [], 0.1)[0]:
                ch = os.read(fd, 1).decode(errors="ignore")
                if ch:
                    node.on_key(ch)

    threading.Thread(target=loop, daemon=True).start()

    def restore():
        stop.set()
        termios.tcsetattr(fd, termios.TCSADRAIN, saved)
    return restore


def main():
    rclpy.init(args=sys.argv, signal_handler_options=SignalHandlerOptions.NO)  # keep ROS alive for landing
    node = OrbitMissionNode()
    # Single-threaded: rclpy's MultiThreadedExecutor busy-loops on Jazzy while subscriptions receive
    # (~80 % CPU, other threads delayed by 0.3 s). Callbacks here only store data; service calls are
    # async and polled from the mission thread.
    executor = rclpy.executors.SingleThreadedExecutor()
    executor.add_node(node)
    spinner = threading.Thread(target=executor.spin, daemon=True)
    spinner.start()
    restore_tty = _keyboard(node)
    code = 0
    try:
        node.run()
    except Abort as e:
        node._event(f"ABORT: {e}", "error")
        node.phase = "DISARMED" if node.disarmed else "ABORT"
        code = 1
    except KeyboardInterrupt:
        node._event("Ctrl-C: landing", "warn")
        code = 130
    finally:
        node._disarm_raised = True           # mission is over: no more operator aborts to raise
        try:
            node.land_all()
        except KeyboardInterrupt:
            pass
        node._draw(force=True)
        if restore_tty is not None:
            restore_tty()
        print()
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()
    sys.exit(code)


if __name__ == "__main__":
    main()
