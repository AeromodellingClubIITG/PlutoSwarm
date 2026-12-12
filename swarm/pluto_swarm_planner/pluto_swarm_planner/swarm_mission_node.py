#!/usr/bin/env python3
"""
Pluto Swarm Mission Orchestration Node
Integrates the Swarm Trajectory Architecture with real MagisV2 SITL / hardware Pluto 1.2 quadcopters.
Based on Inter IIT Tech Meet 15.0 Drona Aviation Swarm Challenge Specification.

Features:
- Handles N drones (default: 4, IDs 1 to 4)
- Reads initial spawn coordinates directly from /pluto_N/pose (with DroneState.pose fallback)
- Executes Hungarian slot assignment minimizing total transit distance
- Executes Part 1: De-confliction Method 1 (Sequential), Method 2 (Z-Slice), or Method 3 (Snake)
- Executes Part 2: Synchronized Wave showcase
- Executes Part 3: Precision touchdown landing
- Real-time 20 Hz setpoint streaming with active inter-drone collision audit (d_safe >= 0.40 m)
- Customizable time-scale and hold durations for smooth, extended flight observation
"""

import argparse
import math
import os
import select
import signal
import sys
import termios
import threading
import time
import traceback
import tty
from itertools import combinations
import numpy as np

import rclpy
import rclpy.executors
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped, Twist
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import Bool, Int32MultiArray, String
from std_srvs.srv import Trigger

from pluto_interfaces.msg import DroneState, PositionTarget, SwarmSafety
from pluto_interfaces.srv import Takeoff

try:
    from .core.math_utils import separation_recovery_targets
    from .unified_planner import UnifiedSwarmPlanner
except ImportError:
    from pluto_swarm_planner.core.math_utils import separation_recovery_targets
    from pluto_swarm_planner.unified_planner import UnifiedSwarmPlanner


MAX_TAKEOFF_PAD_SPAN_M = 2.0


def _discover_drones(timeout_s=15.0, settle_s=1.5):
    """Wait for /ceiling_camera/detected_drones and return sorted discovered drone IDs."""
    disc_node = rclpy.create_node("swarm_drone_discovery")
    found = []
    last_change = [None]

    def _cb(msg: Int32MultiArray):
        ids = sorted({int(v) for v in msg.data})
        if ids and ids != found:
            found[:] = ids
            last_change[0] = time.monotonic()

    disc_node.create_subscription(
        Int32MultiArray, "/ceiling_camera/detected_drones", _cb,
        QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
    )
    deadline = time.monotonic() + timeout_s
    while rclpy.ok() and time.monotonic() < deadline:
        rclpy.spin_once(disc_node, timeout_sec=0.05)
        if found and last_change[0] is not None and time.monotonic() - last_change[0] >= settle_s:
            break
    disc_node.destroy_node()
    return list(found)


class OperatorCommand(Exception):
    """Stop the mission and perform the selected operator action."""


def call_all_services(clients, request, timeout=20.0, check_operator=None):
    """Asynchronously calls a service on all clients and waits for results."""
    futures = {}
    pending = dict(clients)
    deadline = time.monotonic() + 5.0
    while pending and rclpy.ok() and time.monotonic() < deadline:
        if check_operator is not None:
            check_operator()
        for drone_id, client in list(pending.items()):
            if client.service_is_ready():
                futures[drone_id] = client.call_async(request)
                del pending[drone_id]
        if pending:
            time.sleep(0.05)
    for drone_id in pending:
        print(f"[WARN] Service not available for drone {drone_id}")

    deadline = time.monotonic() + timeout
    while rclpy.ok() and time.monotonic() < deadline and not all(f.done() for f in futures.values()):
        if check_operator is not None:
            check_operator()
        time.sleep(0.05)

    return {drone_id: (f.result() if f.done() else None) for drone_id, f in futures.items()}


class SwarmMissionNode(Node):
    def __init__(self, drone_ids, method=2, task="circle", takeoff_alt=1.0,
                 T_wave=15.0, wave_amp=0.20, time_scale=1.5, hold_dur=5.0,
                 dt=0.05, d_safe=0.50, wave_alt=None, arena_size=3.6, arena_center=None, ceiling=None,
                 camera_fov=None, acquire_timeout=30.0, fence=None, require_safety=False, sim_time=False,
                 planning_clearance=0.0, proximity_slack=0.0, require_pad_poses=False, wait_start=False,
                 circle_radius=None, line_spacing=None, critical_land_dist=0.25, freeze_dist=0.40,
                 max_sep_dist=2.00, release_dist=None):
        super().__init__("swarm_mission_node")
        self.ids = drone_ids
        self.N = len(drone_ids)
        self.method = method
        self.task = task
        self.takeoff_alt = takeoff_alt
        self.T_wave = T_wave
        self.wave_amp = wave_amp
        self.time_scale = time_scale
        self.hold_dur = hold_dur
        self.dt = dt
        self.d_safe = d_safe
        # Separation recovery (repel apart instead of aborting) needs only the safety monitor and a
        # geofence, so it also runs for all-virtual swarms with no real pad poses.
        hybrid_recovery = require_safety and fence is not None
        self.separation_floor = d_safe - proximity_slack
        if hybrid_recovery:
            self.separation_floor = critical_land_dist
        self.recovery_enabled = hybrid_recovery or (proximity_slack > 0.0 and fence is not None)
        self.recovery_count = 0
        self.wave_alt = takeoff_alt if wave_alt is None else wave_alt   # formation / wave centre height
        self.arena_center = arena_center
        self.ceiling = ceiling
        self.set_parameters([rclpy.parameter.Parameter("use_sim_time", value=sim_time)])
        self.fence = fence
        self.require_safety = require_safety
        self.require_pad_poses = require_pad_poses
        self.state_rx = {}
        self.filtered_pose_stamps = {}
        self.safety = (None, None)
        self.floor_locked = False
        self.create_subscription(Bool, "/ceiling_camera/floor_locked", self._on_floor_lock,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.phase_pub = self.create_publisher(String, "/swarm/phase",
                                              QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.formation_pub = self.create_publisher(String, "/swarm/formation", 1)
        self.formation = "line" if task == "line" else "circle"
        self.create_timer(0.2, self._publish_formation)
        self.create_subscription(SwarmSafety, "/swarm/safety", self._on_safety, 10)
        self.camera_fov = camera_fov            # dict -> drones must stay inside the ceiling camera's view
        self.acquire_timeout = acquire_timeout

        self.lock = threading.RLock()
        self.states = {i: None for i in self.ids}
        self.poses = {i: None for i in self.ids}

        # Subscriptions
        self.subs_state = {}
        self.subs_pose = {}
        self.subs_filtered_pose = {}
        for i in self.ids:
            self.subs_state[i] = self.create_subscription(
                DroneState, f"/pluto_{i}/state", self._make_state_cb(i), 10
            )
            self.subs_pose[i] = self.create_subscription(
                PoseStamped, f"/pluto_{i}/pose", self._make_pose_cb(i), 10
            )
            self.subs_filtered_pose[i] = self.create_subscription(
                PoseStamped, f"/pluto_{i}/filtered_pose", self._make_filtered_pose_cb(i), 10
            )

        self.pubs_target = {
            i: self.create_publisher(PositionTarget, f"/pluto_{i}/cmd_target", 10) for i in self.ids
        }
        # Publishers
        self.pubs_cmd_pose = {
            i: self.create_publisher(PoseStamped, f"/pluto_{i}/cmd_pose", 10) for i in self.ids
        }
        self.pubs_cmd_vel = {
            i: self.create_publisher(Twist, f"/pluto_{i}/cmd_vel", 10) for i in self.ids
        }

        # Service clients
        self.srv_takeoff = {
            i: self.create_client(Takeoff, f"/pluto_{i}/takeoff") for i in self.ids
        }
        self.srv_land = {
            i: self.create_client(Trigger, f"/pluto_{i}/land") for i in self.ids
        }
        self.srv_disarm = {
            i: self.create_client(Trigger, f"/pluto_{i}/disarm") for i in self.ids
        }
        self.keyboard_fd = None
        self.operator_action = None
        self.srv_arm = {
            i: self.create_client(Trigger, f"/pluto_{i}/arm") for i in self.ids
        }
        # Operator interface for a GCS or any other client (the keyboard works only on a TTY).
        # /swarm/start confirms takeoff (with --wait-start); /swarm/land and /swarm/disarm stop the mission.
        self.wait_start = wait_start
        self.awaiting_start = False
        self.start_requested = False
        self.remote_command = None
        self.operator_services = [
            self.create_service(Trigger, f"/swarm/{name}", self._make_operator_cb(name))
            for name in ("start", "land", "disarm")
        ]

        # Mission state
        room = self.fence.room if self.fence is not None else None
        # Leave tracking clearance above the runtime repel radius.
        plan_d_safe = self.d_safe + planning_clearance
        if hybrid_recovery:
            plan_d_safe = max(plan_d_safe, 0.55, freeze_dist)
        # Keep circular formations compact in the hybrid arena.
        max_pair_span = 1.30 if hybrid_recovery else None
        self.planner = UnifiedSwarmPlanner(num_drones=self.N, d_safe=plan_d_safe, dt=self.dt, max_pair_span=max_pair_span,
                                           circle_radius=circle_radius, line_spacing=line_spacing,
                                           cohesion_start=max_sep_dist if require_safety else None,
                                           arena_L=arena_size, arena_W=arena_size,
                                           arena_center=arena_center, ceiling=ceiling, camera_fov=camera_fov,
                                           **({"wall_margin": room.wall_margin} if room is not None else {}))
        # A new audited trajectory must start with the planner's minimum separation.
        release_dist = freeze_dist if release_dist is None else release_dist
        self.recovery_distance = max(plan_d_safe, release_dist) if hybrid_recovery else plan_d_safe
        self.recovery_clearance = self.recovery_distance if hybrid_recovery else self.d_safe
        self.mission_plan = None
        self.current_step = 0
        self.is_streaming = False
        self.min_observed_dist = float("inf")
        self.worst_observed_pair = None
        self.max_tracking_err = {i: 0.0 for i in self.ids}
        self.wave_tracking_err = {i: [] for i in self.ids}
        self.history = {i: [] for i in self.ids}
        self.airborne = False       # set after take-off: any later abort lands the drones
        self.wave_z = []            # measured z of all drones during PART 2 (wave)
        self.max_obs_z = 0.0
        self.max_obs_dxy = 0.0      # max |x - cx|, |y - cy| from the room centre
        self.pose_invalid_steps = {i: 0 for i in self.ids}   # streaming steps without a valid pose
        self.contact_events = 0
        self._last_contact_print = 0.0

        self.get_logger().info(
            f"Pluto Swarm Mission Node initialized: {self.N} drones {self.ids}, "
            f"Method {self.method}, Task: {self.task}, TimeScale: {self.time_scale:.2f}x"
        )

    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_floor_lock(self, msg):
        self.floor_locked = msg.data

    def _on_safety(self, msg):
        self.safety = (msg, self._now())

    def _make_operator_cb(self, command):
        def cb(_request, response):
            with self.lock:
                if command == "start":
                    fault = self._pad_fault() if self.awaiting_start and self.require_pad_poses else None
                    if not self.awaiting_start:
                        response.success, response.message = False, "mission is not waiting for takeoff confirmation"
                    elif fault:
                        response.success, response.message = False, f"takeoff blocked: {fault}"
                    else:
                        self.start_requested = True
                        response.success, response.message = True, "takeoff confirmed"
                    return response
                if self.remote_command != "disarm":   # disarm is never downgraded to land
                    self.remote_command = command
            self.get_logger().warn(f"Operator requested {command} via /swarm/{command}")
            response.success, response.message = True, f"{command} requested for all drones"
            return response
        return cb

    def _check_operator(self):
        with self.lock:
            command, self.remote_command = self.remote_command, None
        if command == "disarm" and self.operator_action != "disarm":
            raise OperatorCommand("disarm")
        if command == "land" and self.operator_action not in ("land", "disarm"):
            raise OperatorCommand("land")
        fd = self.keyboard_fd
        if fd is None or self.operator_action == "disarm":
            return
        if select.select([fd], [], [], 0)[0]:
            # Match standalone lowercase keys, so escape sequences and pasted text
            # cannot trigger a command by containing a command letter.
            key = os.read(fd, 64)
            if key == b"d":
                raise OperatorCommand("disarm")
            if key == b"l" and self.operator_action != "land":
                raise OperatorCommand("land")
            if key in (b"\n", b"\r") and self.awaiting_start:
                with self.lock:
                    self.start_requested = True

    def _wait_for_start(self):
        """Hold on the pads until the operator confirms takeoff. Returns False if preflight no longer passes."""
        source = "/swarm/start" + (" or Enter" if self.keyboard_fd is not None else "")
        print(f"[READY] Preflight passed. Waiting for takeoff confirmation ({source}); "
              "/swarm/land cancels.", flush=True)
        with self.lock:
            self.start_requested = False
            self.awaiting_start = True
        self.phase_pub.publish(String(data="ready"))
        last_fault = None
        try:
            while rclpy.ok():
                self._check_operator()
                with self.lock:
                    requested, self.start_requested = self.start_requested, False
                fault = self._pad_fault() if self.require_pad_poses else None
                if fault != last_fault:
                    if fault:
                        self.get_logger().warn(f"Takeoff not ready: {fault}")
                    elif last_fault:
                        self.get_logger().info("Preflight checks pass again")
                    last_fault = fault
                if requested:
                    if not fault:
                        return True
                    self.get_logger().error(f"Takeoff confirmation rejected: {fault}")
                time.sleep(0.05)
            return False
        finally:
            with self.lock:
                self.awaiting_start = False

    def _stop_flight(self, action):
        self.operator_action = action
        self.is_streaming = False
        self.phase_pub.publish(String(data=action))
        self.get_logger().warn(f"Stopping mission: requesting {action} for all drones")
        clients = self.srv_disarm if action == "disarm" else self.srv_land
        results = call_all_services(clients, Trigger.Request(), timeout=10.0,
                                    check_operator=self._check_operator)
        for drone_id in self.ids:
            response = results.get(drone_id)
            status = response.message if response is not None else "no response"
            message = f"pluto_{drone_id} {action}: {status}"
            if response is not None and response.success:
                self.get_logger().info(message)
            else:
                self.get_logger().error(message)
        if not self.wait_all_states("IDLE", timeout=30.0, flight_clock=True):
            self.get_logger().error("Touchdown or disarm could not be confirmed for all drones")

    def _stream_fault(self, safety, safety_rx):
        if not self.require_safety:
            return None
        now = self._now()
        if safety_rx is None or now - safety_rx > 1.0:
            return "separation monitor unavailable"
        with self.lock:
            for drone_id in self.ids:
                state = self.states.get(drone_id)
                if state is None or now - self.state_rx[drone_id] > 1.0:
                    return f"pluto_{drone_id} state stale"
                if not state.pose_valid or not state.link_ok or state.state != "FLYING":
                    return f"pluto_{drone_id} lost tracking, link, or flying state"
        if getattr(safety, "emergency_land", False):
            return safety.reason or "critical separation: emergency safe landing"
        if safety.freeze:
            distance = safety.min_sep_m
            a, b = safety.drone_a, safety.drone_b
            if not self.recovery_enabled or a == b or a not in self.ids or b not in self.ids or distance < 0.0:
                return safety.reason or "separation conflict"
            if distance < self.separation_floor - 1e-6:
                return (f"pluto_{safety.drone_a}/pluto_{safety.drone_b} "
                        f"{distance:.3f} m below {self.separation_floor:.2f} m recovery floor")
        return None

    def _wait_until(self, deadline):
        while rclpy.ok():
            self._check_operator()
            safety, rx = self.safety
            fault = self._stream_fault(safety, rx)
            if fault:
                return fault
            if self.require_safety and safety.freeze:
                return self._recover_separation()
            if self._now() >= deadline:
                return None
            time.sleep(0.005)
        return "ROS shutdown"

    def _recover_separation(self):
        from pluto_rc_interface.ekf import yaw_from_quat

        now = self._now()
        if now - getattr(self, "_last_recovery", -math.inf) > 20.0:
            self.recovery_count = 0      # the limit is for repeated conflicts, not one per mission
        if self.recovery_count >= 3:
            return "repeated proximity conflicts exceeded the recovery limit"
        self.recovery_count += 1
        self._last_recovery = now
        self.phase_pub.publish(String(data="recovery"))
        deadline = self._now() + 7.0
        active_pair = None
        targets = None
        while rclpy.ok() and self._now() < deadline:
            self._check_operator()
            safety, rx = self.safety
            fault = self._stream_fault(safety, rx)
            if fault:
                return fault
            if not safety.freeze and safety.min_sep_m >= self.recovery_distance:
                self.get_logger().info("Separation restored, continuing mission from current poses")
                self.phase_pub.publish(String(data="preflight"))
                return None
            pair = (safety.drone_a, safety.drone_b)
            if pair[0] != pair[1] and all(i in self.ids for i in pair) and (
                    targets is None or (safety.freeze and safety.reason and pair != active_pair)):
                with self.lock:
                    poses = [self.get_pose(i) for i in self.ids]
                    orientations = [self.states[i].pose.orientation for i in self.ids]
                if any(p is None for p in poses):
                    return "missing pose for proximity recovery"
                start = np.asarray(poses)
                yaws = [yaw_from_quat((q.x, q.y, q.z, q.w)) for q in orientations]
                targets = separation_recovery_targets(start, tuple(self.ids.index(i) for i in pair),
                                                       self.recovery_clearance, self.separation_floor,
                                                       self.recovery_distance, self.fence)
                if targets is None:
                    return "no geofence-safe separation recovery path"
                active_pair = pair
                started = self._now()
                self.get_logger().warn(f"Pausing mission to separate pluto_{pair[0]} and pluto_{pair[1]}")
            if targets is None:
                return "separation monitor did not identify a recoverable pair"
            fraction = min(1.0, (self._now() - started) / 1.2)
            for i, p, yaw in zip(self.ids, start + fraction * (targets - start), yaws):
                target = PositionTarget()
                target.header.stamp = self.get_clock().now().to_msg()
                target.header.frame_id = "world"
                target.position.x, target.position.y, target.position.z = map(float, p)
                target.yaw = float(yaw)
                self.pubs_target[i].publish(target)
            time.sleep(self.dt)
        return "separation recovery timed out"

    def _make_state_cb(self, drone_id):
        def cb(msg):
            with self.lock:
                self.states[drone_id] = msg
                self.state_rx[drone_id] = self._now()
                # Fallback to DroneState.pose if /pose hasn't set it yet
                if msg.pose_valid and self.poses[drone_id] is None:
                    p = msg.pose.position
                    self.poses[drone_id] = np.array([p.x, p.y, p.z])
        return cb

    def _make_pose_cb(self, drone_id):
        def cb(msg):
            with self.lock:
                # Fallback: only update from raw /pose if filtered_pose has not published yet
                if not getattr(self, "_has_filtered_pose", {}).get(drone_id, False):
                    p = msg.pose.position
                    self.poses[drone_id] = np.array([p.x, p.y, p.z])
        return cb

    def _make_filtered_pose_cb(self, drone_id):
        def cb(msg):
            with self.lock:
                if not hasattr(self, "_has_filtered_pose"):
                    self._has_filtered_pose = {}
                self._has_filtered_pose[drone_id] = True
                p = msg.pose.position
                self.poses[drone_id] = np.array([p.x, p.y, p.z])
                self.filtered_pose_stamps[drone_id] = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
                if self.is_streaming:
                    self.history[drone_id].append((time.time(), p.x, p.y, p.z))
        return cb

    def get_state(self, drone_id):
        with self.lock:
            return self.states.get(drone_id)

    def _pad_fault(self):
        now = self._now()
        if not self.floor_locked:
            return "Camera floor is not locked"
        with self.lock:
            for i in self.ids:
                state = self.states[i]
                stamp = self.filtered_pose_stamps.get(i, -math.inf)
                if (state is None or now - self.state_rx[i] > 1.0 or state.armed
                        or state.state != "IDLE" or not state.link_ok or not state.pose_valid
                        or not 0 <= now - stamp < 0.5):
                    return f"pluto_{i} needs a fresh filtered pose and a connected, disarmed manager"
            pads = dict(self.poses)
        for i, (x, y, z) in pads.items():
            if not all(math.isfinite(v) for v in (x, y, z)) or abs(z) > 0.15:
                return f"pluto_{i} needs a valid pose on its starting pad"
            if self.fence and not self.fence.contains(x, y, max(0.0, z) + self.takeoff_alt):
                return f"pluto_{i} is outside the takeoff geofence"
        for (a, p), (b, q) in combinations(pads.items(), 2):
            distance = math.dist(p[:2], q[:2])
            if distance < self.d_safe:
                return f"pluto_{a} and pluto_{b} pads are closer than {self.d_safe:g} m"
            if distance > MAX_TAKEOFF_PAD_SPAN_M:
                return (f"pluto_{a} and pluto_{b} pads are {distance:.2f} m apart "
                        f"(limit {MAX_TAKEOFF_PAD_SPAN_M:.2f} m). "
                        "Move the physical pads closer to the arena centre and relaunch")
        safety, received = self.safety
        if self.require_safety:
            if received is None or now - received > 1.0:
                return "Separation monitor unavailable"
            if safety.freeze or safety.emergency_land:
                return safety.reason or "Separation monitor has frozen the swarm"
        return None

    def _check_takeoff(self):
        self._check_operator()
        if self.require_pad_poses and self.require_safety:
            safety, received = self.safety
            if received is None or self._now() - received > 1.0:
                fault = "Separation monitor unavailable"
            elif safety.freeze or safety.emergency_land:
                fault = safety.reason or "Separation monitor has frozen the swarm"
            else:
                return
            self.get_logger().error(f"Stopping takeoff: {fault}")
            raise OperatorCommand("land")

    def get_pose(self, drone_id):
        with self.lock:
            p = self.poses.get(drone_id)
            return np.copy(p) if p is not None else None

    def wait_all_states(self, target_state, timeout=45.0, flight_clock=False, check=None):
        """Waits until all drones report target state (e.g. 'IDLE', 'FLYING')."""
        now = self._now if flight_clock else time.monotonic
        start = now()
        while now() - start < timeout and rclpy.ok():
            (check or self._check_operator)()
            with self.lock:
                states_ok = all(
                    self.states[i] is not None and self.states[i].state == target_state
                    and (not flight_clock or (self.states[i].link_ok and not self.states[i].armed))
                    for i in self.ids
                )
            if states_ok:
                return True
            time.sleep(0.2)
        return False

    def wait_all_states_stable(self, target_state, hold=3.0, timeout=120.0):
        """Waits until all drones report target_state continuously for `hold` seconds (links settled)."""
        start, since = time.time(), None
        while time.time() - start < timeout and rclpy.ok():
            self._check_operator()
            with self.lock:
                now = self._now()
                ok = all(self.states[i] is not None and self.states[i].state == target_state
                         and self.states[i].link_ok and now - self.state_rx[i] < 1.0
                         and (target_state != "IDLE" or self.states[i].ok_to_arm) for i in self.ids)
            if ok:
                since = now if since is None else since
                if now - since >= hold:
                    return True
            else:
                since = None
            time.sleep(0.1)
        return False

    def wait_all_poses(self, timeout=20.0):
        """Waits until valid poses are received from all drones."""
        start = time.time()
        last_log = 0.0
        while time.time() - start < timeout and rclpy.ok():
            self._check_operator()
            with self.lock:
                poses_ok = all(self.poses[i] is not None for i in self.ids)
            if poses_ok:
                return True
            if time.time() - last_log > 3.0:
                with self.lock:
                    status_str = ", ".join(f"pluto_{i}: {'OK' if self.poses[i] is not None else 'WAITING'}" for i in self.ids)
                self.get_logger().info(f"Waiting for drone poses: {status_str}")
                last_log = time.time()
            time.sleep(0.2)
        return False

    def hold_formation(self, duration_sec, tag="Holding Formation"):
        """Holds setpoint position at current targets for the given duration."""
        print(f"  [{tag}] Holding for {duration_sec:.1f} s...")
        steps = int(duration_sec / self.dt)
        for _ in range(steps):
            self._check_operator()
            loop_start = time.time()
            for d_id in self.ids:
                curr = self.get_pose(d_id)
                if curr is not None:
                    msg = PoseStamped()
                    msg.header.stamp = self.get_clock().now().to_msg()
                    msg.header.frame_id = "world"
                    msg.pose.position.x = float(curr[0])
                    msg.pose.position.y = float(curr[1])
                    msg.pose.position.z = float(curr[2])
                    msg.pose.orientation.w = 1.0
                    self.pubs_cmd_pose[d_id].publish(msg)
            used = time.time() - loop_start
            sleep_t = self.dt - used
            if sleep_t > 0:
                time.sleep(sleep_t)

    def pull_into_view(self, z_slack=0.15, xy_slack=0.05, rounds=3):
        """
        Move drones that hover inside the camera-view or room-wall margin band straight inwards (same height).
        Target bounds are evaluated at the maximum flight height (z_peak = max(hover, wave_alt + wave_amp))
        to ensure drones are safely inside the frustum throughout the entire mission.
        Motion is interpolated smoothly with a minimum-jerk trajectory to avoid abrupt step setpoints.
        """
        cx, cy = self.camera_fov["xyz"][0], self.camera_fov["xyz"][1]
        peak_z = self.wave_alt + self.wave_amp if hasattr(self, 'wave_alt') and self.wave_alt is not None else self.takeoff_alt

        for rnd in range(rounds):
            recovery_count = self.recovery_count
            targets = {}
            starts = {}
            for d_id in self.ids:
                p = self.get_pose(d_id)
                if p is None:
                    continue
                starts[d_id] = np.copy(p)
                z_eval = max(p[2] + z_slack, peak_z)
                hx, hy = self.planner.fov_half(z_eval)
                hx, hy = max(0.20, hx - xy_slack), max(0.20, hy - xy_slack)
                xmin, xmax = cx - hx, cx + hx
                ymin, ymax = cy - hy, cy + hy
                if self.arena_center is not None:
                    acx, acy = self.arena_center
                    wall_lim_x = self.planner.L / 2.0 - self.planner.wall_margin - xy_slack
                    wall_lim_y = self.planner.W / 2.0 - self.planner.wall_margin - xy_slack
                    xmin = max(xmin, acx - wall_lim_x)
                    xmax = min(xmax, acx + wall_lim_x)
                    ymin = max(ymin, acy - wall_lim_y)
                    ymax = min(ymax, acy + wall_lim_y)

                qx = float(np.clip(p[0], xmin, xmax))
                qy = float(np.clip(p[1], ymin, ymax))
                if abs(qx - p[0]) > 0.02 or abs(qy - p[1]) > 0.02:
                    targets[d_id] = np.array([qx, qy, p[2]])

            if not targets:
                return True

            # Ensure minimum separation between target positions
            target_ids = list(targets.keys())
            for i in range(len(target_ids)):
                for j in range(i + 1, len(target_ids)):
                    id_a, id_b = target_ids[i], target_ids[j]
                    diff = targets[id_a][:2] - targets[id_b][:2]
                    dist = float(np.linalg.norm(diff))
                    if dist < self.d_safe + 0.05:
                        push = (self.d_safe + 0.05 - dist) / 2.0
                        dir_vec = diff / max(dist, 1e-4) if dist > 1e-4 else np.array([1.0, 0.0])
                        targets[id_a][:2] += dir_vec * push
                        targets[id_b][:2] -= dir_vec * push

            print(f"[PHASE 1] Pull-in {rnd + 1}: gently pulling {len(targets)} drone(s) inside safe bounds (camera & walls): "
                  + ", ".join(f"pluto_{i} -> ({q[0]:+.2f}, {q[1]:+.2f})" for i, q in targets.items()))

            T_pull = 3.5
            steps = max(2, int(T_pull / self.dt))
            start = self._now()
            for s in range(steps):
                fault = self._wait_until(start + s * self.dt)
                if fault:
                    self.get_logger().error(f"Stopping pull-in: {fault}")
                    return False
                if self.recovery_count != recovery_count:
                    break
                u = s / (steps - 1)
                alpha = 10.0 * (u ** 3) - 15.0 * (u ** 4) + 6.0 * (u ** 5)
                for d_id, q in targets.items():
                    p0 = starts[d_id]
                    p_curr = (1.0 - alpha) * p0 + alpha * q
                    msg = PoseStamped()
                    msg.header.stamp = self.get_clock().now().to_msg()
                    msg.header.frame_id = "world"
                    msg.pose.position.x = float(p_curr[0])
                    msg.pose.position.y = float(p_curr[1])
                    msg.pose.position.z = float(p_curr[2])
                    msg.pose.orientation.w = 1.0
                    self.pubs_cmd_pose[d_id].publish(msg)

            if self.recovery_count != recovery_count:
                continue
            settle_start = start + steps * self.dt
            for step in range(max(1, round(1.0 / self.dt))):
                fault = self._wait_until(settle_start + step * self.dt)
                if fault:
                    self.get_logger().error(f"Stopping pull-in hold: {fault}")
                    return False
                if self.recovery_count != recovery_count:
                    break
                for d_id, q in targets.items():
                    msg = PoseStamped()
                    msg.header.stamp = self.get_clock().now().to_msg()
                    msg.header.frame_id = "world"
                    msg.pose.position.x = float(q[0])
                    msg.pose.position.y = float(q[1])
                    msg.pose.position.z = float(q[2])
                    msg.pose.orientation.w = 1.0
                    self.pubs_cmd_pose[d_id].publish(msg)

        # Final check
        all_in = True
        for d_id in self.ids:
            p = self.get_pose(d_id)
            if p is None:
                continue
            z_eval = max(p[2] + z_slack, peak_z)
            hx, hy = self.planner.fov_half(z_eval)
            hx, hy = max(0.20, hx - xy_slack), max(0.20, hy - xy_slack)
            if abs(p[0] - cx) > hx + 0.05 or abs(p[1] - cy) > hy + 0.05:
                all_in = False
        return all_in

    def execute_mission(self):
        """Executes the complete end-to-end swarm mission."""
        self.get_logger().info("=== PHASE 0: Pre-Flight Check & System Alignment ===")
        print("\n[PHASE 0] Waiting for drone managers to report IDLE...")
        if not self.wait_all_states_stable("IDLE", hold=3.0):
            current_states = {i: (s.state if s else 'OFFLINE') for i, s in self.states.items()}
            self.get_logger().error(f"Timeout waiting for IDLE. States: {current_states}")
            return False

        if self.camera_fov is not None:
            # Camera mode: a drone on its pad may be outside the camera view (or its small floor marker not
            # decoded). That is fine: the drone managers take off on the barometer and the camera acquires
            # the drones in the air (Phase 1). Only report what is seen now.
            # The RunCam floor lock exists only with real, camera-tracked drones; ground-truth
            # (all-virtual) runs have no estimator to publish it.
            if self.require_safety and self.require_pad_poses:
                lock_deadline = time.monotonic() + 15.0
                while not self.floor_locked and time.monotonic() < lock_deadline and rclpy.ok():
                    self._check_operator()
                    time.sleep(0.05)
                if not self.floor_locked:
                    self.get_logger().error("Camera floor lock is required before take-off")
                    return False
            self.wait_all_poses(timeout=5.0)
            if self.fence is not None:
                for drone_id in self.ids:
                    p = self.get_pose(drone_id)
                    if p is not None and not self.fence.contains(p[0], p[1], self.takeoff_alt):
                        self.get_logger().error(
                            f"pluto_{drone_id} estimated pad ({p[0]:.3f}, {p[1]:.3f}) is outside "
                            f"the take-off fence; {self.fence.describe(self.takeoff_alt)}")
                        return False
            print(f"[PHASE 0] All {self.N} drones IDLE. Seen by the ceiling camera on the pads:")
            for d_id in self.ids:
                p = self.get_pose(d_id)
                print(f"  pluto_{d_id}: " + (f"({p[0]:+.3f}, {p[1]:+.3f}, {p[2]:+.3f})  [floor z from the camera is "
                                             f"biased low, see pluto_aruco README]" if p is not None
                                             else "not seen (will be acquired after the baro take-off)"))
        else:
            if not self.wait_all_poses(timeout=20.0):
                with self.lock:
                    status_str = ", ".join(f"pluto_{i}: {'OK' if self.poses[i] is not None else 'WAITING'}" for i in self.ids)
                self.get_logger().error(f"Timeout waiting for initial drone poses. Status: {status_str}")
                return False
            print(f"[PHASE 0] All {self.N} drones connected and aligned!")
            for d_id in self.ids:
                p = self.get_pose(d_id)
                print(f"  pluto_{d_id}: Spawn Pad = ({p[0]:+.3f}, {p[1]:+.3f}, {p[2]:+.3f})")

        if self.require_pad_poses:
            fault = self._pad_fault()
            if fault:
                self.get_logger().error(f"Takeoff blocked: {fault}")
                return False

        center = self.arena_center
        if center is None:
            positions = [p[:2] for i in self.ids if (p := self.get_pose(i)) is not None]
            center = tuple(np.mean(positions, axis=0)) if positions else (0.0, 0.0)
        try:
            self.planner.formation_options(self.task, center, self.wave_alt, self.wave_amp)
        except ValueError as exc:
            self.get_logger().error(f"Takeoff blocked: {exc}")
            return False

        if self.wait_start and not self._wait_for_start():
            return False

        # ---------------- PHASE 1: Takeoff ----------------
        self.get_logger().info("=== PHASE 1: Synchronized Autonomous Takeoff ===")
        print(f"\n[PHASE 1] Calling takeoff service (altitude = {self.takeoff_alt} m)...")
        req = Takeoff.Request(altitude_m=float(self.takeoff_alt))
        pending = dict(self.srv_takeoff)
        self._check_operator()
        self.airborne = True
        for attempt in range(3):
            takeoff_res = call_all_services(pending, req, timeout=25.0,
                                            check_operator=self._check_takeoff)
            for d_id, res in takeoff_res.items():
                status = res.message if res else "NO RESPONSE"
                print(f"  pluto_{d_id} takeoff{'' if attempt == 0 else f' (retry {attempt})'}: {status}")
            pending = {i: c for i, c in pending.items()
                       if not (takeoff_res.get(i) is not None and takeoff_res[i].success)}
            if not pending:
                break
            retry_at = time.monotonic() + 2.0
            while time.monotonic() < retry_at:
                self._check_takeoff()
                time.sleep(0.05)
        if pending:
            self.get_logger().error(f"Drones refused takeoff after 3 attempts: {sorted(pending)}")
            return False

        if self.camera_fov is not None:
            print(f"[PHASE 1] Waiting until the ceiling camera sees every drone (FLYING), up to "
                  f"{self.acquire_timeout:.0f} s...")
        else:
            print("[PHASE 1] Waiting for all drones to reach FLYING state...")
        if not self.wait_all_states("FLYING", timeout=self.acquire_timeout, check=self._check_takeoff):
            with self.lock:
                states = {i: (s.state if s else "OFFLINE") for i, s in self.states.items()}
            missing = [i for i, st in states.items() if st != "FLYING"]
            self.get_logger().error(f"Drones not FLYING (not acquired by the pose source): {missing}; states {states}. "
                                    f"Landing all and aborting.")
            return False
        print(f"[PHASE 1] All drones hovering. Allowing {self.hold_dur:.1f} s to settle...")
        fault = self._wait_until(self._now() + self.hold_dur)
        if fault:
            self.get_logger().error(f"Stopping hover: {fault}")
            return False
        while True:
            if self.camera_fov is not None and not self.pull_into_view():
                if self.require_safety:
                    return False
                print("[PHASE 1] WARNING: some drones are still inside the camera-view margin band after the pull-in")
            completed = self._plan_and_stream()
            if completed is not None:
                return self._finish_mission() if completed else False

    def _record_tracking_err(self, d_id, err, label):
        """Peak tracking error covers transit and wave only: ground drift during the planned
        landing (PART 3) must not inflate it. Landing still counts in separation/contact checks."""
        if not label.startswith("PART 3") and err > self.max_tracking_err[d_id]:
            self.max_tracking_err[d_id] = err

    def _publish_formation(self):
        self.formation_pub.publish(String(data=self.formation))

    def _plan_and_stream(self):
        # ---------------- PHASE 2: Trajectory Generation ----------------
        self.get_logger().info("=== PHASE 2: Swarm Trajectory Generation & Safety Audit ===")
        hover_positions = np.array([self.get_pose(i) for i in self.ids])
        if self.arena_center is not None:
            center = (float(self.arena_center[0]), float(self.arena_center[1]))   # room centre
        else:
            center = (float(np.mean(hover_positions[:, 0])), float(np.mean(hover_positions[:, 1])))

        print(f"\n[PHASE 2] Planning trajectories from current hover coordinates:")
        print(f"  Formation Centre: ({center[0]:.3f}, {center[1]:.3f})"
              f"{' (room centre)' if self.arena_center is not None else ' (swarm centroid)'}")
        print(f"  Wave Altitude: {self.wave_alt:.3f} m (amplitude +-{self.wave_amp:.2f} m)")
        if self.ceiling is not None:
            print(f"  Room: {self.planner.L:.2f} x {self.planner.W:.2f} m, ceiling {self.ceiling:.3f} m")
        print(f"  Minimum separation (d_safe): {self.d_safe:.2f} m")
        if self.camera_fov is not None:
            for zz in (float(np.mean(hover_positions[:, 2])), self.wave_alt + self.wave_amp):
                hx, hy = self.planner.fov_half(zz)
                print(f"  Camera view at z={zz:.2f} m (minus {self.camera_fov['margin']:.2f} m margin): "
                      f"|x|<={hx:.2f} m, |y|<={hy:.2f} m")
        print(f"  Method: {self.method} ({'Sequential Splines' if self.method==1 else 'Altitude Z-Slice' if self.method==2 else 'Snake Pipeline'})")
        print(f"  Target Formation: {self.task.upper()}")
        print(f"  Execution Time Scale: {self.time_scale:.2f}x (Extended smooth pacing)")
        print(f"  Wave Duration: {self.T_wave:.1f} s")

        # Plan the mission using UnifiedSwarmPlanner with time_scale
        plan = self.planner.plan(
            method=self.method,
            task=self.task,
            center=center,
            init_pos=hover_positions,
            z_base=self.wave_alt,
            T_wave=self.T_wave,
            wave_amp=self.wave_amp,
            time_scale=self.time_scale
        )
        self.mission_plan = plan

        safety = plan["safety"]
        print(f"\n[SAFETY AUDIT] Trajectory Pre-Flight Safety Verification:")
        print(f"  Theoretical Minimum Distance: {safety['min_dist']:.3f} m (Required >= {safety['d_safe']:.2f} m)")
        print(f"  Total Trajectory Steps:       {plan['traj'].shape[1]} (Duration: {plan['times'][-1]:.1f} s)")
        print(f"  Safety Verification:          {'[PASS]' if safety['is_safe'] else ('[FAIL - LEAVES ROOM]' if safety.get('separation_ok', True) else '[FAIL - COLLISION DETECTED]')}")
        for w in safety.get("bounds_msgs", []):
            print(f"  [ROOM] {w}")
        for w in plan.get("warnings", []):
            print(f"  [WARN] {w}")
        if not safety['is_safe']:
            print(f"  [ERROR] Safety check failed! Aborting mission.")
            return False

        # ---------------- PHASE 3: Real-Time Setpoint Streaming ----------------
        self.get_logger().info("=== PHASE 3: Executing Swarm Trajectory (20 Hz Stream) ===")
        traj = plan["traj"]      # Shape: (N, steps, 3)
        vel = plan["vel"]        # Shape: (N, steps, 3)
        labels = plan["labels"]
        line_start = plan["line_start"]
        total_steps = traj.shape[1]
        if self.fence is not None:
            fence_ok, _, violations = self.fence.audit(traj, labels)
            if not fence_ok:
                self.get_logger().error(violations[0])
                return False

        self.is_streaming = True
        self.formation = "line" if line_start == 0 else "circle"
        self._publish_formation()
        t_start = time.time()
        last_label = ""

        print(f"\n[PHASE 3] Streaming {total_steps} trajectory setpoints over ROS 2 at 20 Hz...")

        mission_start = self._now()
        recovery_count = self.recovery_count
        for step in range(total_steps):
            fault = self._wait_until(mission_start + step * self.dt)
            if fault:
                self.get_logger().error(f"Stopping trajectory: {fault}")
                return False
            if self.recovery_count != recovery_count:
                self.is_streaming = False
                return None
            if step == line_start and self.formation != "line":
                self.formation = "line"
                self._publish_formation()
            current_label = labels[step]
            if current_label != last_label:
                elapsed = time.time() - t_start
                print(f"  [{elapsed:6.1f}s] {current_label}")
                last_label = current_label
                if current_label.startswith("PART 3"):
                    phase = "land"
                else:
                    phase = "wave" if current_label.startswith("PART 2") else "transit"
                self.phase_pub.publish(String(data=phase))

            # Publish setpoints to each drone
            for idx, d_id in enumerate(self.ids):
                target_p = traj[idx, step]
                target_v = vel[idx, step]

                target = PositionTarget()
                target.header.stamp = self.get_clock().now().to_msg()
                target.header.frame_id = "world"
                target.position.x, target.position.y, target.position.z = map(float, target_p)
                target.velocity.x, target.velocity.y, target.velocity.z = map(float, target_v)
                self.pubs_target[d_id].publish(target)

                # Track error
                curr = self.get_pose(d_id)
                if curr is not None:
                    err = float(np.linalg.norm(curr - target_p))
                    if current_label.startswith("PART 2"):
                        self.wave_z.append(float(curr[2]))
                        self.wave_tracking_err[d_id].append(err)
                    if curr[2] >= 0.20:
                        self.max_obs_z = max(self.max_obs_z, float(curr[2]))
                        if self.arena_center is not None:
                            self.max_obs_dxy = max(self.max_obs_dxy, abs(float(curr[0]) - self.arena_center[0]),
                                                   abs(float(curr[1]) - self.arena_center[1]))
                    self._record_tracking_err(d_id, err, current_label)

            # pose validity (e.g. a drone out of the camera view) from the drone managers' state
            with self.lock:
                for d_id in self.ids:
                    st_msg = self.states.get(d_id)
                    if st_msg is not None and not st_msg.pose_valid:
                        self.pose_invalid_steps[d_id] += 1

            # Inter-drone distance audit in real-time (from the pose source: the camera in camera mode)
            active_poses = [self.get_pose(i) for i in self.ids]
            if all(p is not None for p in active_poses):
                for i in range(self.N):
                    for j in range(i + 1, self.N):
                        d_ij = float(np.linalg.norm(active_poses[i] - active_poses[j]))
                        if d_ij < self.min_observed_dist:
                            self.min_observed_dist = d_ij
                            self.worst_observed_pair = (self.ids[i], self.ids[j], step)
                        if d_ij < self.d_safe:
                            self.contact_events += 1
                            if time.time() - self._last_contact_print > 1.0:
                                print(f"  [CONTACT WARNING] pluto_{self.ids[i]} <-> pluto_{self.ids[j]}: "
                                      f"{d_ij:.3f} m < d_safe {self.d_safe:.2f} m")
                                self._last_contact_print = time.time()

        self.is_streaming = False
        print(f"[PHASE 3] Trajectory execution completed in {time.time() - t_start:.2f} s.")
        return True

    def _finish_mission(self):
        # ---------------- PHASE 4: Precision Landing & Autonomous Disarm ----------------
        self.get_logger().info("=== PHASE 4: Touchdown Verification & Autonomous Disarm ===")
        print("\n[PHASE 4] Calling /land service to finalize touchdown and disarm...")
        self.phase_pub.publish(String(data="land"))
        land_res = call_all_services(self.srv_land, Trigger.Request(), timeout=15.0,
                                     check_operator=self._check_operator)

        for d_id, res in land_res.items():
            status = res.message if res else "NO RESPONSE"
            print(f"  pluto_{d_id} land: {status}")

        print("[PHASE 4] Waiting for all drones to touch down and enter IDLE state...")
        landed = self.wait_all_states("IDLE", timeout=30.0, flight_clock=True)
        if not landed:
            self.get_logger().error("Touchdown or disarm unconfirmed; drone managers will continue landing")
        else:
            self.airborne = False

        # ---------------- PHASE 5: Post-Flight Analytics ----------------
        self.get_logger().info("=== PHASE 5: Post-Flight Swarm Analytics ===")
        print("\n" + "=" * 68)
        print("           PLUTO SWARM MISSION PERFORMANCE REPORT           ")
        print("=" * 68)
        print(f"  Swarm Configuration:       {self.N} x Pluto 1.2 Nano-Quadcopters")
        print(f"  De-confliction Method:     Method {self.method} ({'Sequential Splines' if self.method==1 else 'Altitude Z-Slice' if self.method==2 else 'Snake Pipeline'})")
        print(f"  Formation Shape:           {self.task.upper()}")
        print(f"  Time Scale Factor:         {self.time_scale:.2f}x (Extended Duration)")
        print(f"  Wave Duration:             {self.T_wave:.1f} s")
        print(f"  Planned Safety Distance:   {self.planner.d_safe:.3f} m")
        print(f"  Min Observed Inter-Drone:  {self.min_observed_dist:.3f} m")
        if self.worst_observed_pair:
            p1, p2, _ = self.worst_observed_pair
            print(f"  Closest Drone Pair:        pluto_{p1} <-> pluto_{p2}")
        print(f"  Separation measured by:   pose source /pluto_N/pose"
              + (" (ceiling camera)" if self.camera_fov is not None else ""))
        print(f"  Steps below d_safe:        {self.contact_events}")
        print(f"  Pose invalid (steps of {len(self.mission_plan['labels']) if self.mission_plan else 0}): "
              + ", ".join(f"pluto_{i}: {n}" for i, n in self.pose_invalid_steps.items()))
        print(f"  Formation Wave Tracking Error (PART 2):")
        for d_id in self.ids:
            w_errs = self.wave_tracking_err.get(d_id, [])
            if w_errs:
                print(f"    pluto_{d_id}:               mean {np.mean(w_errs)*100:.1f} cm, max {np.max(w_errs)*100:.1f} cm")
        print(f"  Peak Transient Error (Whole Mission):")
        for d_id in self.ids:
            print(f"    pluto_{d_id}:               {self.max_tracking_err[d_id]*100:.1f} cm")

        if self.wave_z:
            wz = np.array(self.wave_z)
            print(f"  Wave Altitude (measured):  mean {wz.mean():.3f} m, range {wz.min():.3f}..{wz.max():.3f} m "
                  f"(planned {self.wave_alt:.3f} +- {self.wave_amp:.2f} m)")
        print(f"  Max Observed Altitude:     {self.max_obs_z:.3f} m"
              + (f" (ceiling {self.ceiling:.3f} m)" if self.ceiling is not None else ""))
        room_ok = True
        if self.arena_center is not None:
            wall_clear = self.planner.L / 2.0 - self.max_obs_dxy
            room_ok = wall_clear > 0.10 and (self.ceiling is None or self.max_obs_z < self.ceiling - 0.10)
            print(f"  Min Wall Clearance:        {wall_clear:.3f} m (drone centre to inner wall face)")

        is_success = self.min_observed_dist >= self.separation_floor and room_ok
        print("-" * 68)
        print(f"  ESTIMATED FLIGHT SAFETY:   {'[PASS]' if is_success else '[FAIL]'} "
              f"(minimum permitted separation {self.separation_floor:.2f} m)")
        print("=" * 68 + "\n")

        return is_success and landed


def build_arg_parser():
    parser = argparse.ArgumentParser(description="Pluto 1.2 Swarm Trajectory Orchestrator")
    parser.add_argument("--count", type=int, default=4, help="Number of drones (0 = auto-discover from camera; default: 4)")
    parser.add_argument("--drone-ids", type=int, nargs="+", default=None,
                        help="Explicit list of drone ArUco IDs (overrides --count)")
    parser.add_argument("--auto-discover", action="store_true",
                        help="Discover drone ArUco IDs dynamically from /ceiling_camera/detected_drones before takeoff")
    parser.add_argument("--discover-timeout", type=float, default=15.0,
                        help="Seconds to wait for /ceiling_camera/detected_drones when auto-discovering (default: 15.0)")
    parser.add_argument("--method", type=int, default=2, choices=[1, 2, 3],
                        help="De-confliction Method: 1 (Sequential), 2 (Z-Slice), 3 (Snake)")
    parser.add_argument("--task", type=str, default="circle", choices=["circle", "line", "orbit_center", "circle_to_line"],
                        help="Target formation. circle_to_line runs a 15-second line wave after the circle, then lands.")
    parser.add_argument("--alt", type=float, default=1.0, help="Hover / Base altitude (m)")
    parser.add_argument("--time-scale", type=float, default=2.0,
                        help="Time scale multiplier (>=1.0): 1.5=gentle/smooth, 2.0=slow/extended (default: 2.0)")
    parser.add_argument("--wave-dur", type=float, default=15.0, help="Wave duration in seconds (default: 15.0)")
    parser.add_argument("--hold-dur", type=float, default=5.0, help="Formation hold duration in seconds (default: 5.0)")
    parser.add_argument("--wave-amp", type=float, default=0.20, help="Wave vertical amplitude (m)")
    parser.add_argument("--wave-alt", type=float, default=None,
                        help="Formation/wave centre height (m). Default: --alt, or ceiling/2 if --ceiling is given")
    parser.add_argument("--circle-radius", type=float, help="Horizontal circle radius (m); omit for automatic sizing")
    parser.add_argument("--line-spacing", type=float, help="Horizontal spacing of adjacent line slots (m)")
    parser.add_argument("--critical-land-dist", type=float, default=0.25, help="Safety monitor emergency separation (m)")
    parser.add_argument("--freeze-dist", type=float, default=0.40, help="Safety monitor repel distance (m)")
    parser.add_argument("--release-dist", type=float, help="Safety monitor repulsion release distance (m)")
    parser.add_argument("--max-sep-dist", type=float, default=2.00, help="Safety monitor attraction start distance (m)")
    parser.add_argument("--arena-size", type=float, default=3.6, help="Arena/room side length (m) (default: 3.6)")
    parser.add_argument("--arena-center", type=float, nargs=2, default=None, metavar=("X", "Y"),
                        help="Room centre in world coordinates. Enables room bounds checks with the geofence "
                             "wall margin or a 0.25 m default. Default: open space, swarm centroid")
    parser.add_argument("--ceiling", type=float, default=None,
                        help="Room ceiling height (m); plans above ceiling - 0.40 m are rejected")
    parser.add_argument("--d-safe", type=float,
                        help="Minimum centre-to-centre distance (0.40 m with --require-pad-poses, otherwise 0.50 m)")
    parser.add_argument("--planning-clearance", type=float, default=0.0,
                        help="Extra separation required in the planned trajectory (m)")
    parser.add_argument("--proximity-slack", type=float, default=0.0,
                        help="Distance below --d-safe where a monitored mission may attempt separation recovery (m)")
    parser.add_argument("--camera-fov", action="store_true",
                        help="Drones fly on a fixed downward ceiling camera: wait until it sees every drone, keep "
                             "all motion inside its view minus --fov-margin, size formations to fit")
    parser.add_argument("--camera-xyz", type=float, nargs=3, default=[0.0, 0.0, 3.048], metavar=("X", "Y", "Z"))
    parser.add_argument("--camera-hfov", type=float, default=1.6001, help="horizontal FOV (rad), image width (sim RunCam 5 rectilinear: 1.6001 rad)")
    parser.add_argument("--image-size", type=int, nargs=2, default=[1280, 720], metavar=("W", "H"))
    parser.add_argument("--camera-width-axis", choices=["x", "y"], default="x",
                        help="world axis along the image width (sim RunCam 5: x)")
    parser.add_argument("--fov-margin", type=float, default=0.15,
                        help="marker centre to view edge (m), default 0.15")
    parser.add_argument("--marker-height", type=float, default=0.0272, help="marker above base_link (m)")
    parser.add_argument("--acquire-timeout", type=float, default=30.0,
                        help="wait this long after take-off for every drone to be FLYING (s)")
    parser.add_argument("--geofence", default="", help="Shared camera geofence YAML")
    parser.add_argument("--require-safety", action="store_true")
    parser.add_argument("--require-pad-poses", action="store_true",
                        help="Require floor lock and a fresh filtered pose on every starting pad before takeoff")
    parser.add_argument("--use-sim-time", action="store_true")
    parser.add_argument("--wait-start", action="store_true",
                        help="After preflight, wait for /swarm/start (or Enter on a terminal) before takeoff")
    return parser


def _land_on_sigterm(_signum, _frame):
    # A GCS or supervisor stopping the mission must land the drones, not just end the process.
    # Later SIGTERMs are ignored so they cannot interrupt the landing; SIGKILL still works.
    signal.signal(signal.SIGTERM, signal.SIG_IGN)
    raise KeyboardInterrupt


def main():
    parser = build_arg_parser()
    args = parser.parse_args()
    if args.d_safe is None:
        args.d_safe = 0.40 if args.require_pad_poses else 0.50
    if not math.isfinite(args.planning_clearance) or args.planning_clearance < 0:
        parser.error("--planning-clearance must be finite and non-negative")
    if not math.isfinite(args.proximity_slack) or not 0 <= args.proximity_slack < args.d_safe:
        parser.error("--proximity-slack must be non-negative and less than --d-safe")
    distances = (args.critical_land_dist, args.freeze_dist, args.max_sep_dist)
    if not all(math.isfinite(value) for value in distances) or not 0 < distances[0] < distances[1] < distances[2]:
        parser.error("safety distances must satisfy 0 < --critical-land-dist < --freeze-dist < --max-sep-dist")
    if args.release_dist is not None and not args.freeze_dist <= args.release_dist < args.max_sep_dist:
        parser.error("--release-dist must be between --freeze-dist and --max-sep-dist")
    for name in ("circle_radius", "line_spacing"):
        value = getattr(args, name)
        if value is not None and (not math.isfinite(value) or value <= 0.0):
            parser.error(f"--{name.replace('_', '-')} must be positive and finite")

    # Leave SIGINT and SIGTERM with Python so either can request landing before ROS shuts down.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGTERM, _land_on_sigterm)

    if args.drone_ids:
        drone_ids = sorted(set(args.drone_ids))
    elif args.auto_discover or args.count <= 0:
        drone_ids = _discover_drones(timeout_s=args.discover_timeout)
        if not drone_ids:
            print("[ERROR] Timed out waiting for /ceiling_camera/detected_drones; no drones found.")
            rclpy.try_shutdown()
            sys.exit(1)
        print(f"[DISCOVER] Detected drone IDs from camera: {drone_ids}")
    else:
        drone_ids = list(range(1, args.count + 1))

    camera_fov = None
    if args.camera_fov:
        t_w = math.tan(args.camera_hfov / 2.0)
        t_h = t_w * args.image_size[1] / args.image_size[0]
        tx, ty = (t_h, t_w) if args.camera_width_axis == "y" else (t_w, t_h)
        camera_fov = dict(xyz=tuple(args.camera_xyz), tan_half_x=tx, tan_half_y=ty,
                          marker_height=args.marker_height, margin=args.fov_margin)
    from pluto_rc_interface.geofence import load
    fence = load(args.geofence)
    if args.proximity_slack and (fence is None or not args.require_safety):
        parser.error("--proximity-slack requires an enabled geofence and --require-safety")
    if fence:
        wide = math.tan(math.radians(fence.hfov_deg) / 2) * fence.shrink
        narrow = math.tan(math.radians(fence.vfov_deg) / 2) * fence.shrink
        tx, ty = (wide, narrow) if fence.long_axis == "x" else (narrow, wide)
        camera_fov = dict(xyz=(*fence.camera_xy, fence.camera_height), tan_half_x=tx, tan_half_y=ty,
                          marker_height=fence.marker_height, margin=fence.margin)

    node = SwarmMissionNode(
        drone_ids=drone_ids,
        method=args.method,
        task=args.task,
        takeoff_alt=args.alt,
        T_wave=args.wave_dur,
        wave_amp=args.wave_amp,
        time_scale=args.time_scale,
        hold_dur=args.hold_dur,
        wave_alt=(args.wave_alt if args.wave_alt is not None
                  else (args.ceiling / 2.0 if args.ceiling is not None else None)),
        arena_size=args.arena_size,
        arena_center=args.arena_center,
        ceiling=args.ceiling,
        d_safe=args.d_safe,
        camera_fov=camera_fov,
        acquire_timeout=args.acquire_timeout,
        fence=fence,
        require_safety=args.require_safety,
        sim_time=args.use_sim_time,
        planning_clearance=args.planning_clearance,
        proximity_slack=args.proximity_slack,
        require_pad_poses=args.require_pad_poses,
        wait_start=args.wait_start,
        circle_radius=args.circle_radius,
        line_spacing=args.line_spacing,
        critical_land_dist=args.critical_land_dist,
        freeze_dist=args.freeze_dist,
        max_sep_dist=args.max_sep_dist,
        release_dist=args.release_dist,
    )

    # Single-threaded: rclpy's MultiThreadedExecutor busy-loops on Jazzy while subscriptions receive
    # (~80 % CPU, other threads delayed by 0.3 s). Callbacks here only store data; service calls are
    # async and polled from the mission thread.
    executor = rclpy.executors.SingleThreadedExecutor()
    executor.add_node(node)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()

    success = False
    terminal_settings = None
    try:
        if sys.stdin.isatty():
            node.keyboard_fd = sys.stdin.fileno()
            terminal_settings = termios.tcgetattr(node.keyboard_fd)
            tty.setcbreak(node.keyboard_fd)
            print("Operator controls: l requests landing, d immediately disarms all drones "
                  "(they fall if airborne). Ctrl+C also requests landing.", flush=True)
        print("Remote operator services: /swarm/start, /swarm/land, /swarm/disarm (std_srvs/Trigger)", flush=True)
        try:
            success = node.execute_mission()
            action = "land" if not success and node.airborne else None
        except OperatorCommand as command:
            action = command.args[0]
        except KeyboardInterrupt:
            action = "land" if node.airborne else None
        except Exception:
            # Any crash in the mission logic must still bring the drones down.
            node.get_logger().error(f"Mission crashed:\n{traceback.format_exc()}")
            action = "land" if node.airborne else None
        if action == "land" and not node.airborne:
            node.get_logger().info("Mission cancelled before takeoff")
            action = None
        if action and rclpy.ok():
            try:
                node._stop_flight(action)
            except OperatorCommand:
                node._stop_flight("disarm")
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        if terminal_settings is not None:
            termios.tcsetattr(node.keyboard_fd, termios.TCSADRAIN, terminal_settings)
        if rclpy.ok():
            node.phase_pub.publish(String(data="done" if success else "abort"))
        executor.shutdown()
        spin_thread.join(timeout=2.0)
        node.destroy_node()
        rclpy.try_shutdown()

    sys.exit(0 if success else 1)


if __name__ == "__main__":
    main()
