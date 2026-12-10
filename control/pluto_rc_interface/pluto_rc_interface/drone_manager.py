"""
drone_manager: the RC command generator / drone-manager layer for ONE Pluto 1.2.

Run one per drone, in the drone's namespace (/pluto_N). The same node drives a simulated drone
(magis_sitl, 127.0.0.1:5760+N) or a physical drone (its IP, port 23): only `host`/`port` differ.
No Gazebo dependency.

Interfaces (relative names, so /pluto_N/... in the namespace):
  services  arm, disarm, hold, land std_srvs/Trigger
            takeoff                 pluto_interfaces/Takeoff (altitude_m)
  inputs    pose                    geometry_msgs/PoseStamped   pose source (world ENU) - the ONLY position input
            cmd_vel                 geometry_msgs/Twist         world-frame velocity (m/s), angular.z yaw rate (rad/s)
            cmd_pose                geometry_msgs/PoseStamped   position + yaw setpoint (hold there)
            rc_override             custom_msgs/PlutoMsg        airborne movement sticks -> MANUAL
  output    state                   pluto_interfaces/DroneState

Arm / take-off / land / disarm sequencing lives HERE, above MSP (not in the firmware backend).
Flight mode for automatic flight: ANGLE + ALT HOLD (AUX3 1500) + MAG heading hold (AUX1 1100).
"""
from collections import deque
from dataclasses import replace
import gc
import math
import threading
import time

import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.node import Node

from geometry_msgs.msg import Point, PointStamped, PoseStamped, Twist
from rclpy.time import Time
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Imu
from std_srvs.srv import Trigger

from custom_msgs.msg import PlutoMsg
from pluto_interfaces.msg import DroneState, PositionTarget, SwarmSafety
from pluto_interfaces.srv import Takeoff
from pluto_msp import MspClient
from pluto_msp import protocol as P

from . import geofence, rc
from .controller import Gains, PositionController, Setpoint
from .ekf import G_ACCEL
from .pose_source import PoseSource


class DroneManager(Node):
    AIRBORNE = ("TAKEOFF", "ACQUIRING", "FLYING", "LANDING", "MANUAL")
    TAKING_OFF = ("TAKEOFF", "ACQUIRING")
    OVERRIDE_BLOCK_FLAGS = P.FSI_CRASH | P.FSI_LOW_BATTERY_IN_FLIGHT | P.FSI_SIGNAL_LOSS

    def __init__(self):
        super().__init__("drone_manager")
        d = self.declare_parameter
        self.drone_id = d("drone_id", 1).value
        # MSP send-time slot: this drone transmits at msp_send_slot * period / msp_send_slots in each
        # cycle, so N drones on one Wi-Fi network do not burst together. 1 slot = free-running (old).
        self.msp_send_slots = int(d("msp_send_slots", 1).value)
        slot = int(d("msp_send_slot", -1).value)
        self.msp_send_slot = self.drone_id if slot < 0 else slot
        if self.msp_send_slots < 1:
            raise ValueError("msp_send_slots must be >= 1")
        self.host = d("host", "127.0.0.1").value
        self.port = d("port", 5761).value
        self.fence = geofence.load(d("geofence_file", "").value)
        self.fence_horizon = d("fence_horizon", 0.3).value
        self.sim_time = bool(self.get_parameter("use_sim_time").value)
        self.rate_hz = d("control_rate", 50.0).value
        self.takeoff_alt = d("takeoff_altitude", 1.0).value
        self.takeoff_speed = d("takeoff_speed", 0.12).value
        self.takeoff_max_drift = d("takeoff_max_drift_m", 0.40).value
        if not (math.isfinite(self.takeoff_max_drift) and self.takeoff_max_drift > 0.0):
            raise ValueError("takeoff drift limit must be positive and finite")
        self.land_speed = d("land_speed", 0.3).value
        self.land_z = d("land_detect_z", 0.07).value
        self.land_vario = d("land_detect_vario", 0.05).value
        # Downward ToF touchdown: the drone drifts near the floor, so a fresh ToF clearance at or
        # below tof_land_z (m) for tof_land_hold_s disarms without the speed/vario/baro-age gates.
        self.tof_land_z = d("tof_land_detect_z", 0.07).value
        self.tof_land_hold = d("tof_land_detect_hold_s", 0.20).value
        # Timer fallback: if no touchdown sensor confirms, disarm this long after the descent should
        # have finished: max(height, land_timeout_min_height) / land_speed + land_timeout_margin_s.
        self.land_timeout_margin = d("land_timeout_margin_s", 1.5).value
        self.land_timeout_min_h = d("land_timeout_min_height", 0.15).value
        # Barometer touchdown: the ToF is unreliable in the last ~10 cm, so while landing the firmware
        # (barometer) altitude at or below baro_land_z for baro_land_hold_s disarms, provided the
        # descent has run for at least 60% of the time it needs from the landing start height.
        self.baro_land_z = d("baro_land_detect_z", 0.10).value
        self.baro_land_hold = d("baro_land_detect_hold_s", 0.30).value
        # Below this height above the pad the landing levels the airframe (roll/pitch neutral, XY
        # integral cleared) so it does not skid on the floor while the camera/baro still disagree.
        self.land_level_z = d("land_level_height", 0.15).value
        self.pose_timeout = d("pose_timeout", 0.5).value
        self.pose_loss_land_s = d("pose_loss_land_after", 3.0).value
        # Pose lost while FLYING (e.g. too high for the camera, or drift out of view): descend
        # pose_loss_descend m on the barometer (not below pose_loss_min_height), wait up to
        # pose_loss_regain_s for the camera, then resume only if the pose is back INSIDE the geofence;
        # otherwise land. 0 disables the descent (old behaviour: land after pose_loss_land_after).
        self.pose_loss_descend = d("pose_loss_descend", 0.20).value
        self.pose_loss_rate = d("pose_loss_descend_rate", 0.15).value
        self.pose_loss_min_h = d("pose_loss_min_height", 0.25).value
        self.pose_loss_regain_s = d("pose_loss_regain_s", 2.0).value
        self.cmd_timeout = d("cmd_timeout", 0.5).value
        self.msp_timeout = d("msp_timeout", 0.5).value
        if not math.isfinite(self.msp_timeout) or self.msp_timeout <= 0.0:
            raise ValueError("msp_timeout must be positive and finite")
        self.link_settle_s = d("link_settle", 1.5).value
        # Take-off mode. "pose": climb on the pose source (needs /pluto_N/pose at take-off).
        # "baro": climb on the firmware's baro altitude (MSP_ALTITUDE, relative to the arming ground level)
        # before handing control over to fused position hold. All modes require tracking at the pad.
        # "range": as "baro", but the climb stops on the downward ToF height above the pad (falls back
        # to the firmware altitude while the ToF reading is stale). Needs tof.input msp.
        self.takeoff_mode = d("takeoff_mode", "pose").value
        if self.takeoff_mode not in ("pose", "baro", "range"):
            raise ValueError("takeoff_mode must be pose, baro or range")
        self.acquire_timeout = d("acquire_timeout", 15.0).value
        self.baro_tol = d("baro_takeoff_tolerance", 0.05).value
        # Check the fused position against the climb sensor near takeoff completion.
        self.takeoff_camera_tol = d("takeoff_camera_tolerance", 0.25).value
        # On the pad the ToF is too close to the floor to measure, and the firmware altitude is only
        # zeroed when the drone arms. Until the ToF reads: while disarmed the height is held at the pad,
        # and for this long after take-off starts the climb runs open loop with no height decisions.
        self.takeoff_z_grace = d("takeoff_z_grace_s", 1.0).value
        self._z_grace_until = -math.inf
        # Without a pose (pose lost > pose_loss_land_after, no pose after a baro take-off, land request
        # without pose): "baro_land" = this node descends in firmware alt-hold at land_speed with level
        # attitude and disarms after a sustained stop near the arming altitude;
        # "firmware_land" = send MSP_SET_COMMAND LAND (Magis V2: seen to no-op / climb after a prior
        # command, incl. a drone climbing to the ceiling in sim, see docs/troubleshooting.md).
        self.pose_loss_action = d("pose_loss_action", "baro_land").value
        self.use_imu = bool(d("use_imu", True).value)
        self.imu_topic = d("imu_topic", "imu").value
        self.msp_imu = bool(d("imu_from_msp", False).value) and self.use_imu
        self.msp_baro = bool(d("baro_from_msp", False).value)
        self.telemetry_only = bool(d("telemetry_only", False).value)
        self.split_fusion = bool(d("split_fusion", False).value)
        if self.split_fusion and self.sim_time:
            raise ValueError("split_fusion requires wall-clock ROS time")
        gains = Gains()
        for k in vars(gains):
            setattr(gains, k, type(getattr(gains, k))(d(f"gains.{k}", getattr(gains, k)).value))
        defaults = replace(rc.DEFAULT_PROFILE, legacy_alt_hold=self.sim_time)
        self._rc_profile = rc.RcProfile(**{
            key: d(f"rc_profile.{key}", value).value for key, value in vars(defaults).items()
        })
        self.ctrl = PositionController(gains, self._rc_profile)

        if self.split_fusion:
            from .fusion_process import FusionProcess

            self.pose = FusionProcess(self, imu_topic=self.imu_topic, use_imu=self.use_imu,
                                      msp_imu=self.msp_imu, pose_timeout=self.pose_timeout)
        else:
            self.pose = PoseSource(self, "pose", imu_topic=self.imu_topic, use_imu=self.use_imu,
                                   timeout=self.pose_timeout, ekf_timeout=self.pose_timeout if self.msp_imu else 1.5,
                                   subscribe_imu=not self.msp_imu, imu_timeout=0.20 if self.msp_imu else 0.8)
        self.state = "DISCONNECTED"
        self.sp = Setpoint()
        self.rcmd = rc.RcCommand.neutral(self.ctrl.profile)
        self.client = None
        self.connected_at = None
        self._lock = threading.RLock()
        self._last_vel_cmd = None
        self._last_safety_vel = None
        self._last_target_rx = None
        self._last_cmd_t = None
        self._last_rc_override = None
        self._override = None
        self._pose_lost_since = None
        self._pl_target = self._pl_reached_at = None
        self._landed_since = None
        self._landing_pad_z = 0.0
        self._landing_pad_range = None
        self._takeoff_pad_range = None
        self._tof_landed_since = None
        self._landing_deadline = None
        self._landing_min_at = 0.0
        self._baro_landed_since = None
        self._require_touchdown = False
        self._pose_relocks = 0
        self._fw_land_sent = False
        self._land_on_reconnect = False
        self._link_seen = None
        self._msp_tof_sequence = None
        self._msp_altitude_samples = 0
        self._msp_imu_at = 0.0
        self._msp_baro_sample_ms = 0
        self._tof_seen_at = -math.inf
        self._baro_seen_at = -math.inf
        self._tel_age = float("inf")
        self._tel_frame = None
        self._tel_seen = None
        self._last_pose_stamp = None
        self.takeoff_xy_hold = d("takeoff_xy_hold", self.fence is not None).value
        self._baro_target = None
        self._takeoff_anchor = None
        self._acquiring_since = None
        self._baro_landing = False

        timers = MutuallyExclusiveCallbackGroup()
        # Services block for seconds (arm/takeoff wait for MSP confirmation), so they live on their own
        # node spun by a second single-threaded executor (see main). rclpy's MultiThreadedExecutor is
        # not used: on Jazzy it busy-loops in Python whenever a subscription receives messages from
        # another process (/swarm/safety at 30 Hz: ~80 % CPU), starving the MSP threads 0.3-0.5 s.
        # Ignore global launch arguments: "__node:=drone_manager" would otherwise rename this node too.
        self.service_node = Node("drone_manager_services", namespace=self.get_namespace(),
                                 use_global_arguments=False, start_parameter_services=False)
        self._control_fn = self._control_with_fusion if self.split_fusion else self._control
        # Stall diagnosis: (start, end) monotonic windows, matched against MSP send stalls.
        self._gc_pauses = deque(maxlen=64)
        self._control_gaps = deque(maxlen=64)
        self._control_at = None
        self._gc_started = None
        gc.callbacks.append(self._on_gc)
        self.create_timer(1.0 / self.rate_hz, self._timed_control, callback_group=timers)
        self.create_timer(0.05, self._state_tick, callback_group=timers)
        self.pub_state = self.create_publisher(DroneState, "state", 10)
        if self.msp_imu:
            self.pub_imu = self.create_publisher(Imu, self.imu_topic, 10)
        if self.msp_baro:
            self.pub_baro = self.create_publisher(PointStamped, "baro_altitude", 10)
        if self.pose.tof_input == "msp":
            self.pub_tof_raw = self.create_publisher(PointStamped, "tof_raw", 10)
        if not self.telemetry_only:
            self.create_subscription(PositionTarget, "cmd_target", self._on_cmd_target, 10)
            self.create_subscription(Twist, "cmd_vel", self._on_cmd_vel, 10)
            self.create_subscription(Twist, "safety_vel", self._on_safety_vel, 10)
            self.create_subscription(SwarmSafety, "/swarm/safety", self._on_swarm_safety, 10)
            self.create_subscription(PoseStamped, "cmd_pose", self._on_cmd_pose, 10)
            self.create_subscription(PlutoMsg, "rc_override", self._on_rc_override,
                                     QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
            srv = self.service_node.create_service
            srv(Trigger, "arm", self._srv_arm)
            srv(Trigger, "disarm", self._srv_disarm)
            srv(Trigger, "land", self._srv_land)
            srv(Trigger, "hold", self._srv_hold)
            srv(Takeoff, "takeoff", self._srv_takeoff)
        if self.split_fusion:
            self.pose.start()
        threading.Thread(target=self._connect_loop, daemon=True).start()
        self.get_logger().info(f"pluto_{self.drone_id}: MSP {self.host}:{self.port}")

    def destroy_node(self):
        if self.split_fusion:
            self.pose.close()
        self.service_node.destroy_node()
        return super().destroy_node()

    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    # ------------------------------------------------------------------ MSP link
    def _connect_loop(self):
        while rclpy.ok():
            if self.client is None or not self.client.connected:
                try:
                    if self.client is not None:
                        self.client.stop()
                    options = ({"stream_clock": self._now, "rc_rate_hz": 35.0} if self.sim_time else
                               {"send_slot": self.msp_send_slot, "send_slots": self.msp_send_slots})
                    if self.pose.tof_input == "msp" or self.msp_imu or self.msp_baro:
                        options["rc_rate_hz"] = 25.0 if self.msp_imu or self.msp_baro else 35.0
                    c = MspClient(self.host, self.port, connect_timeout=2.0,
                                  send_rc=False, poll=self._msp_poll(), **options).start()
                    c.send(P.MSP_RC_TUNING)
                    c.send(P.MSP_RX_CONFIG)
                    with self._lock:
                        self._handle_msp_interruption()
                        self.state = "DISCONNECTED"
                        self.client, self.connected_at = c, time.time()
                        self.ctrl.profile = self._rc_profile
                        self._msp_tof_sequence = None
                        self._msp_altitude_samples = 0
                        self._msp_imu_at = 0.0
                        self._msp_baro_sample_ms = 0
                        self._tof_seen_at = self._baro_seen_at = -math.inf
                    self.get_logger().info("MSP connected")
                except ConnectionError as e:
                    self.get_logger().warn(f"MSP connect failed: {e}", throttle_duration_sec=10.0)
            time.sleep(1.0)

    def _msp_poll(self):
        """Telemetry requests per RC cycle: command, or (command, every Nth cycle).

        Same schedule as hardware_test_mission. The firmware answers a bounded number of MSP commands
        per control loop, so only estimator inputs go every cycle; STATUS every 3rd cycle stays well
        inside msp_timeout and battery (ANALOG) every 10th. LOOP_STATS is dropped by the client if the
        firmware does not support it.
        """
        poll = [(P.MSP_STATUS, 3), P.MSP_ATTITUDE, (P.MSP_ALTITUDE, 2), (P.MSP_ANALOG, 10)]
        if self.msp_imu:
            poll.append(P.MSP_RAW_IMU)
        if self.pose.tof_input == "msp":
            poll.append(P.MSP_SONAR_ALTITUDE)
        if self.msp_baro:
            poll.append((P.MSP_PLUTO_BARO_ALTITUDE, 2))
        if not self.sim_time:
            poll.append((P.MSP_PLUTO_LOOP_STATS, 25))
        return poll

    def _tel(self):
        c = self.client
        if c is None or not c.connected:
            return None
        t = c.telemetry
        if t.stamp <= 0.0 or not t.status_samples:
            return None
        if not self.sim_time and time.monotonic() - t.status_received_at >= self.msp_timeout:
            return None
        now = self._now()
        frame = (id(c), t.stamp)
        if frame != self._tel_frame:
            self._tel_frame, self._tel_seen = frame, now
        self._tel_age = now - self._tel_seen
        return t if self._tel_age < self.msp_timeout else None

    def _link_settled(self):
        return self.connected_at is not None and time.time() - self.connected_at > self.link_settle_s

    def _send(self):
        if self.client is not None:
            self.client.set_rc(*self.rcmd.wire())

    # ------------------------------------------------------------------ RC helpers
    def _rc_ground(self, armed):
        self.rcmd = rc.RcCommand.neutral(self.ctrl.profile, throttle=rc.THROTTLE_LOW, aux4=rc.ARM_ON if armed else rc.ARM_OFF)

    def _hold_here(self):
        pos, _, yaw, _ = self.pose.get()
        if pos is not None:
            self.sp = Setpoint(x=pos[0], y=pos[1], z=pos[2], yaw=yaw)

    def _clear_motion_commands(self):
        self._last_vel_cmd = self._last_target_rx = self._last_cmd_t = None
        self._override = self._last_rc_override = None
        self._baro_target = None
        self._pose_lost_since = self._last_pose_stamp = None
        self._landed_since = self._tof_landed_since = self._landing_deadline = self._baro_landed_since = None
        self.ctrl.reset()

    def _tracking_ready(self):
        # Camera pose age only. A late MSP IMU sample makes the EKF predict at constant velocity
        # instead of declaring tracking lost (most past "tracking lost" events were IMU gaps).
        return self.pose.valid()

    def _start_takeoff(self, pos, yaw):
        self._takeoff_anchor = (pos[0], pos[1], yaw)
        self._z_grace_until = self._now() + self.takeoff_z_grace
        self.state = "TAKEOFF"

    def _takeoff_fault(self):
        pos, _, _, _ = self.pose.get()
        if not self._tracking_ready() or pos is None or not all(math.isfinite(v) for v in pos):
            return "position tracking lost"
        drift = math.hypot(pos[0] - self._takeoff_anchor[0], pos[1] - self._takeoff_anchor[1])
        if drift > self.takeoff_max_drift:
            return f"drifted {drift:.2f} m from the pad (limit {self.takeoff_max_drift:.2f} m)"
        return None

    def _abort_takeoff(self, reason):
        self.get_logger().warn(f"Takeoff aborted: {reason}")
        self._clear_motion_commands()
        self._landed_since = None
        self._fw_land_sent = self._baro_landing = False
        self.rcmd = rc.RcCommand.neutral(self.ctrl.profile, throttle=rc.RC_MID, aux4=rc.ARM_ON)
        self._send()
        pos, _, yaw, _ = self.pose.get()
        if self._tracking_ready() and pos is not None and all(math.isfinite(v) for v in (*pos, yaw)):
            self._hold_here()
            self.state = "LANDING"
        else:
            self._land_without_pose("takeoff aborted without tracking")

    def _handle_msp_interruption(self):
        if self.state in self.AIRBORNE:
            if self.state in self.TAKING_OFF:
                self.get_logger().warn("Takeoff aborted: MSP telemetry lost; landing on reconnect if still armed")
            self._land_on_reconnect = True
            self._clear_motion_commands()

    def _resume_hold(self):
        self._clear_motion_commands()
        self._baro_landing = False
        self._hold_here()
        self.state = "FLYING"
        self.rcmd = rc.RcCommand.neutral(self.ctrl.profile, throttle=rc.RC_MID, aux4=rc.ARM_ON)

    # ------------------------------------------------------------------ inputs
    def _on_cmd_vel(self, m: Twist):
        if not all(math.isfinite(v) for v in (m.linear.x, m.linear.y, m.linear.z, m.angular.z)):
            return
        with self._lock:
            if self.state == "FLYING":
                self._last_vel_cmd = (self._now(), m)

    def _on_safety_vel(self, m: Twist):
        if not all(math.isfinite(v) for v in (m.linear.x, m.linear.y, m.linear.z)):
            return
        with self._lock:
            if self.state == "FLYING":
                self._last_safety_vel = (self._now(), m)

    def _on_swarm_safety(self, m: SwarmSafety):
        if not m.emergency_land:
            return
        with self._lock:
            if self.state in self.AIRBORNE:
                self._require_touchdown = True
            if self.state in self.TAKING_OFF:
                self._abort_takeoff(m.reason or "unsafe swarm separation")
            elif self.state in self.AIRBORNE and self.state != "LANDING":
                self.get_logger().error(f"Emergency safe landing triggered by SwarmSafety: {m.reason}")
                if self._tracking_ready():
                    self._start_tracked_landing()
                else:
                    self._clear_motion_commands()
                    self._land_without_pose("emergency SwarmSafety without pose")

    def _on_cmd_target(self, msg):
        p, v = msg.position, msg.velocity
        values = (p.x, p.y, p.z, v.x, v.y, v.z, msg.yaw)
        if msg.header.frame_id != "world" or not all(math.isfinite(x) for x in values):
            return
        with self._lock:
            if self.state != "FLYING":
                return
            self._last_vel_cmd = None
            self._last_cmd_t = None
            self._last_target_rx = self._now()
            self.sp = Setpoint(x=p.x, y=p.y, z=p.z, yaw=msg.yaw, vx=v.x, vy=v.y, vz=v.z)

    def _on_cmd_pose(self, m: PoseStamped):
        from .pose_source import yaw_from_quat
        with self._lock:
            if self.state != "FLYING":
                self.get_logger().warn(f"cmd_pose ignored in state {self.state}", throttle_duration_sec=2.0)
                return
            t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
            if t == 0.0:
                t = time.time()
            new_x = float(m.pose.position.x)
            new_y = float(m.pose.position.y)
            new_z = float(m.pose.position.z)
            new_yaw = yaw_from_quat(m.pose.orientation)

            # Compute setpoint velocity feedforward when streaming trajectory setpoints
            vx, vy, vz = 0.0, 0.0, 0.0
            if hasattr(self, "_last_cmd_t") and self._last_cmd_t is not None:
                dt = t - self._last_cmd_t
                if 0.01 <= dt <= 0.20:
                    vx = (new_x - self.sp.x) / dt
                    vy = (new_y - self.sp.y) / dt
                    vz = (new_z - self.sp.z) / dt
                    # Clamp feedforward velocity to physically sensible range
                    vx = max(-1.0, min(vx, 1.0))
                    vy = max(-1.0, min(vy, 1.0))
                    vz = max(-0.8, min(vz, 0.8))

            self._last_target_rx = self._now()
            self._last_cmd_t = t
            self._last_vel_cmd = None
            self.sp = Setpoint(x=new_x, y=new_y, z=new_z, yaw=new_yaw,
                               vx=vx, vy=vy, vz=vz)

    def _on_rc_override(self, m: PlutoMsg):
        channels = (m.rc_roll, m.rc_pitch, m.rc_throttle, m.rc_yaw)
        if m.command_type or not all(1000 <= value <= 2000 for value in channels):
            return
        with self._lock:
            tel = self._tel()
            if (tel is None or not tel.armed or tel.flight_flags & self.OVERRIDE_BLOCK_FLAGS
                    or self.state not in self.AIRBORNE or self._fw_land_sent):
                return
            if self.state != "MANUAL":
                self._clear_motion_commands()
                self.get_logger().info("rc_override received: MANUAL")
                self.state = "MANUAL"
            self._override = rc.manual_alt_hold_command(*channels, self.ctrl.g, self.ctrl.profile)
            self._last_rc_override = self._now()

    # ------------------------------------------------------------------ services
    def _wait(self, cond, timeout):
        # MSP has its own reader thread. Service callbacks block this executor, including /clock.
        scale = 3.0 if self.sim_time else 1.0
        end = time.monotonic() + timeout * scale
        while time.monotonic() < end and rclpy.ok():
            if cond():
                return True
            time.sleep(0.05)
        return False

    def _do_arm(self):
        tel = self._tel()
        if tel is None:
            return False, "no MSP telemetry"
        if self.pose.tof_input == "msp" and tel.tof_sequence is None:
            return False, "ToF MSP response unavailable; check the PRIMUS_V5 ToF firmware"
        if self.msp_imu and not self.pose.imu_active():
            return False, "no fresh IMU prediction input"
        if tel.armed:
            return True, "already armed"
        if not self._link_settled():
            if not self._wait(self._link_settled, self.link_settle_s + 1):
                return False, "RC link not settled"
        if not self._wait(lambda: (self._tel() or tel).ok_to_arm, 5.0):
            return False, f"firmware not OK_TO_ARM (flags 0x{(self._tel() or tel).flight_flags:04x})"
        with self._lock:
            telemetry = self._tel()
            pad_range = self._landing_range(telemetry, minimum_mm=1)
            # The downward sensor can sit above the feet even at touchdown.
            # Reject a floor reference that is too far to have been taken on the pad.
            self._takeoff_pad_range = pad_range if pad_range is not None and pad_range <= 0.15 else None
            self._landing_pad_range = (self._takeoff_pad_range
                                       if telemetry is not None and telemetry.tof_mm >= 30 else None)
            self._require_touchdown = False
            self.state = "ARMING"
            self._rc_ground(armed=True)
            self.get_logger().info("Arm requested: setting MSP AUX4 to ARM")
            self._send()
        if self._wait(lambda: (self._tel() or tel).armed, 3.0):
            with self._lock:
                self.state = "ARMED"
            return True, "armed"
        with self._lock:
            self._rc_ground(armed=False)
            self._send()
            self.state = "IDLE"
        return False, "firmware did not arm"

    def _srv_arm(self, req, res):
        with self._lock:
            if self.state not in ("IDLE", "ARMED"):
                res.success, res.message = False, f"cannot arm in state {self.state}"
                return res
        res.success, res.message = self._do_arm()
        return res

    def _srv_disarm(self, req, res):
        with self._lock:
            pos, _, _, _ = self.pose.get()
            airborne = pos is not None and pos[2] > self.land_z
            self._clear_motion_commands()
            self._rc_ground(armed=False)
            self._send()
            self.state = "IDLE"
        ok = self._wait(lambda: (tel := self._tel()) is not None and not tel.armed, 2.0)
        res.success = ok
        res.message = ("disarmed" if ok else "disarm not confirmed by firmware") + (" (WARNING: was airborne)" if airborne else "")
        return res

    def _srv_takeoff(self, req, res):
        alt = req.altitude_m if req.altitude_m > 0 else self.takeoff_alt
        if not math.isfinite(req.altitude_m):
            res.success, res.message = False, "takeoff altitude must be finite"
            return res
        if not self._tracking_ready():
            res.success, res.message = False, "takeoff needs fresh position tracking"
            return res
        with self._lock:
            st = self.state
            pad, _, pad_yaw, _ = self.pose.get()
        if st not in ("IDLE", "ARMED"):
            res.success, res.message = False, f"cannot take off in state {st}"
            return res
        if pad is None or not all(math.isfinite(v) for v in (*pad, pad_yaw)):
            res.success, res.message = False, "takeoff needs a valid pad pose"
            return res
        if self.fence is not None and not self.fence.contains(pad[0], pad[1], pad[2] + alt):
            res.success, res.message = False, "takeoff target is outside the configured geofence"
            return res
        ok, msg = self._do_arm()
        if not ok:
            res.success, res.message = False, msg
            return res
        with self._lock:
            tel = self._tel()
            if self.state not in ("IDLE", "ARMED") or tel is None or not tel.armed:
                res.success, res.message = False, "arming or MSP link lost before takeoff"
                return res
            pos, _, yaw, _ = self.pose.get()
            if not self._tracking_ready() or pos is None or not all(math.isfinite(v) for v in (*pos, yaw)):
                self._rc_ground(armed=False)
                self._send()
                self.state = "IDLE"
                res.success, res.message = False, "tracking lost while arming"
                return res
            target_z = pos[2] + alt
            if self.fence is not None and not self.fence.contains(pos[0], pos[1], target_z):
                self._rc_ground(armed=False)
                self._send()
                self.state = "IDLE"
                res.success, res.message = False, "takeoff target is outside the configured geofence"
                return res
            self._clear_motion_commands()
            self._fw_land_sent = self._baro_landing = False
            self._landing_pad_z = pad[2]
            self._acquiring_since = None
            if self.takeoff_mode in ("baro", "range"):
                self._baro_target = alt      # firmware altitude is relative to the arming ground level
                message = f"{self.takeoff_mode} take-off to {alt:.2f} m above the pad"
            else:
                self.sp = Setpoint(x=pad[0], y=pad[1], z=target_z, yaw=pad_yaw)
                message = f"taking off to z={target_z:.2f} m"
            self._start_takeoff(pad, pad_yaw)
        res.success, res.message = True, message
        return res

    def _land_without_pose(self, why):
        """Start the no-pose landing (pose_loss_action). Caller holds the lock."""
        self._landed_since = self._landing_deadline = self._baro_landed_since = None
        self.state = "LANDING"
        if self.pose_loss_action == "firmware_land":
            self.get_logger().warn(f"{why}: firmware LAND")
            self.client.send_command(P.CMD_LAND)
            self._fw_land_sent = True
        else:
            self.get_logger().warn(f"{why}: baro landing (alt-hold descent at {self.land_speed:.2f} m/s)")
            self._baro_landing = True

    def _landing_range(self, tel, *, minimum_mm=30):
        if (tel is not None and 0 <= self._now() - self._tof_seen_at < self.pose.tof_timeout
                and minimum_mm <= tel.tof_mm < 2000 and 0.8 <= tel.tof_cosine <= 1.0):
            return tel.tof_mm * tel.tof_cosine / 1000.0
        return None

    def _touchdown(self, tel, height, speed, settle_s):
        # A deadbanded firmware vario is only corroboration. Require a fresh
        # altitude sample and a sustained stop close to the landing surface.
        fresh = 0.0 <= time.monotonic() - tel.altitude_received_at < 0.5
        now = self._now()
        range_clearance = self._landing_range(tel)
        tof_limit = self.tof_land_z
        if tof_limit > 0.0 and self._landing_pad_range is not None:
            tof_limit = max(tof_limit, self._landing_pad_range + 0.02)  # sensor sits above the feet
        if range_clearance is not None and range_clearance <= tof_limit:
            if self._tof_landed_since is None:
                self._tof_landed_since = now
            if now - self._tof_landed_since >= self.tof_land_hold:
                return True
        else:
            self._tof_landed_since = None
        range_limit = self.land_z
        if self._landing_pad_range is not None:
            range_limit = max(range_limit, self._landing_pad_range + 0.01)
        if (fresh and abs(height) <= self.land_z and abs(speed) < self.land_vario
                and abs(tel.vario_cm_s) < 100 * self.land_vario
                and (range_clearance is None or range_clearance <= range_limit)):
            if self._landed_since is None:
                self._landed_since = now
            return now - self._landed_since >= settle_s
        self._landed_since = None
        return False

    def _landing_timed_out(self, height):
        """Timer fallback for touchdown. The deadline is set on the first landing tick."""
        now = self._now()
        if self._landing_deadline is None:
            h = max(height, self.land_timeout_min_h)
            speed = max(self.land_speed, 0.05)
            self._landing_deadline = now + h / speed + self.land_timeout_margin
            # earliest the barometer may declare touchdown: 60% of the descent from the start height
            self._landing_min_at = now + 0.6 * max(height - self.baro_land_z, 0.0) / speed
            self._baro_landed_since = None
            return False
        return not self._require_touchdown and now >= self._landing_deadline

    def _baro_touchdown(self, tel):
        """Barometer touchdown for the last ~10 cm, where the ToF is unreliable."""
        now = self._now()
        fresh = 0.0 <= time.monotonic() - tel.altitude_received_at < 1.0
        if fresh and now >= self._landing_min_at and tel.alt_cm / 100.0 <= self.baro_land_z:
            if self._baro_landed_since is None:
                self._baro_landed_since = now
            return now - self._baro_landed_since >= self.baro_land_hold
        self._baro_landed_since = None
        return False

    def _baro_land(self, tel):
        """Descend using the onboard altitude estimate when tracking is unavailable."""
        alt, speed = tel.alt_cm / 100.0, tel.vario_cm_s / 100.0
        timed_out = self._landing_timed_out(alt)
        baro_down = not timed_out and self._baro_touchdown(tel)
        if timed_out or baro_down or self._touchdown(tel, alt, speed, 1.0):
            why = "landing timer expired" if timed_out else "barometer touchdown" if baro_down else "touchdown"
            self.get_logger().info(f"baro landing: {why} (fw alt {alt:.2f} m): disarming")
            self._baro_landing = False
            self._rc_ground(armed=False)
            self.state = "IDLE"
            return
        if abs(alt) <= 0.20 and self._landed_since is None:
            clearance = self._landing_range(tel)
            measured = f"{clearance * 100:.1f} cm" if clearance is not None else "unavailable"
            pad = self._landing_pad_range
            reference = f"{pad * 100:.1f} cm" if pad is not None else "unavailable"
            self.get_logger().warn(
                f"baro landing still waiting for touchdown: fw alt {alt:+.2f} m, "
                f"vario {speed:+.2f} m/s, altitude age {time.monotonic() - tel.altitude_received_at:.2f} s, "
                f"ToF {measured}, pad ToF {reference}",
                throttle_duration_sec=1.0,
            )
        throttle = rc.climb_rate_to_throttle(-self.land_speed, self.ctrl.profile)
        self.rcmd = rc.RcCommand.neutral(self.ctrl.profile, throttle=throttle, aux4=rc.ARM_ON)

    def _takeoff_height(self, tel):
        """Height above the pad for a baro/range take-off, and which sensor gave it."""
        if self.takeoff_mode == "range":
            clearance = self._landing_range(tel, minimum_mm=1)
            if clearance is not None:
                return clearance - (self._takeoff_pad_range or 0.0), "ToF"
        return tel.alt_cm / 100.0, "fw alt"

    def _z_blind(self, tel):
        """No ToF yet and the firmware altitude is not meaningful: disarmed (not zeroed until arming),
        or the first takeoff_z_grace_s of a take-off. Height is held at the pad meanwhile."""
        if self._landing_range(tel, minimum_mm=1) is not None:
            return False
        if not tel.armed:
            return True
        return self.state == "TAKEOFF" and self._now() < self._z_grace_until

    def _camera_takeoff_height(self):
        if not self._tracking_ready():
            return None
        pos = self.pose.get()[0]
        if pos is None or not math.isfinite(pos[2]):
            return None
        return pos[2] - self._landing_pad_z

    def _fly_baro(self, tel):
        """Climb on ToF/firmware altitude and hold XY whenever the overhead pose is available."""
        alt, source = self._takeoff_height(tel)
        thr = rc.RC_MID                       # alt-hold: mid throttle holds the baro altitude
        if self.state == "TAKEOFF" and source != "ToF" and self._now() < self._z_grace_until:
            # First moments off the pad: no ToF yet and the firmware altitude is not trusted.
            # Climb at the take-off rate without evaluating height; ToF takes over once it reads.
            source = "open loop"
            thr = rc.climb_rate_to_throttle(self.takeoff_speed, self.ctrl.profile)
        elif self.state == "TAKEOFF":
            err = self._baro_target - alt
            camera = self._camera_takeoff_height()
            if camera is not None:
                camera_err = self._baro_target - camera
                if err <= self.baro_tol and camera_err > self.takeoff_camera_tol:
                    self.get_logger().warn(
                        f"{source} reports {alt:.2f} m but the camera sees {camera:.2f} m above the pad: "
                        "climbing on the camera height", throttle_duration_sec=1.0)
                    alt, source, err = camera, "camera", camera_err
                elif err > self.baro_tol and camera_err < -self.takeoff_camera_tol:
                    self.get_logger().warn(
                        f"{source} reports {alt:.2f} m but the camera sees {camera:.2f} m above the pad: "
                        "stopping the climb", throttle_duration_sec=1.0)
                    alt, source, err = camera, "camera", 0.0
            if err > self.baro_tol:
                rate = min(self.takeoff_speed, max(self.ctrl.profile.minimum_climb_rate, 1.5 * err))
                thr = rc.climb_rate_to_throttle(rate, self.ctrl.profile)
            else:
                self.state = "ACQUIRING"
                self._acquiring_since = self._now()
                self.get_logger().info(f"{self.takeoff_mode} take-off complete ({source} {alt:.2f} m): "
                                       "waiting for the pose source")
        if self.state == "ACQUIRING":
            if self._tracking_ready():
                pos, _, yaw, _ = self.pose.get()
                x, y, yaw_ref = self._takeoff_anchor or (pos[0], pos[1], yaw)
                self.sp = Setpoint(x=x, y=y, z=pos[2], yaw=yaw_ref)
                self.ctrl.reset()
                self._last_pose_stamp = None
                self._pose_lost_since = None
                self.state = "FLYING"
                self.get_logger().info(f"pose acquired at ({pos[0]:+.2f}, {pos[1]:+.2f}, {pos[2]:.2f}): FLYING")
                return
            if self._now() - self._acquiring_since > self.acquire_timeout and not self._fw_land_sent:
                self._land_without_pose(f"no pose within {self.acquire_timeout:.0f} s after take-off")
                return
        roll = pitch = yaw_cmd = self.ctrl.profile.midrc
        tracking = self._tracking_ready()
        # Hold XY from the moment of arming: with neutral sticks the drones slid 0.2-0.5 m across the
        # floor while the firmware spooled up. Below 0.10 m only the P and velocity terms act; the
        # integrator is cleared each cycle so floor friction cannot wind it up (same as pose take-off).
        xy_hold = self.takeoff_xy_hold and tracking
        if xy_hold:
            pos, vel, yaw, pmsg = self.pose.get()
            dt = self._pose_step(pmsg)
            if dt is None:
                roll, pitch, yaw_cmd = self.rcmd.roll, self.rcmd.pitch, self.rcmd.yaw
            else:
                if self._takeoff_anchor is None:
                    self._takeoff_anchor = (pos[0], pos[1], yaw)
                x, y, yaw_ref = self._takeoff_anchor
                self.sp = Setpoint(x=x, y=y, z=pos[2], yaw=yaw_ref)
                setpoint = self._fenced_setpoint(pos, vel, dt)
                roll, pitch, _, yaw_cmd = self.ctrl.update(setpoint, pos, vel, yaw, dt, integrate_z=False)
                if alt < 0.10:
                    self.ctrl.reset_xy()
        else:
            self._last_pose_stamp = None
            self.ctrl.reset_xy()
        self.rcmd = rc.RcCommand(roll=roll, pitch=pitch, throttle=thr, yaw=yaw_cmd, aux4=rc.ARM_ON)
        # Climb trace: shows whether the drone is asked to climb, what it measures, and why it drifts.
        pos = self.pose.get()[0] if tracking else None
        tof = self._landing_range(tel, minimum_mm=1)
        self.get_logger().info(
            f"{self.state.lower()}: {source} height {alt:.2f} / target {self._baro_target:.2f} m, "
            f"throttle {thr}, roll {roll}, pitch {pitch}, fw alt {tel.alt_cm / 100:.2f} m, "
            f"vario {tel.vario_cm_s / 100:+.2f} m/s, ToF {'%.2f m' % tof if tof is not None else 'none'}, "
            + (f"camera ({pos[0]:+.2f}, {pos[1]:+.2f}, {pos[2]:.2f})" if pos is not None else "camera none")
            + f", XY hold {'on' if xy_hold else 'off'}",
            throttle_duration_sec=0.5)

    def _start_tracked_landing(self):
        self._clear_motion_commands()
        self._hold_here()
        self._fw_land_sent = self._baro_landing = False
        self.state = "LANDING"

    def _land_if_outside_geofence(self):
        if self.fence is None or self.state not in self.AIRBORNE or self.state == "LANDING":
            return
        if not self._tracking_ready():
            return
        pos, _, _, _ = self.pose.get()
        if pos is None or not all(math.isfinite(v) for v in pos):
            return
        x, y, z = pos
        # A drone on its pad may start below the flight floor while climbing.
        if self.state in self.TAKING_OFF:
            z = max(z, self.fence.z_min)
        if not self.fence.contains(x, y, z):
            self.get_logger().warn(f"Geofence exceeded at ({x:+.2f}, {y:+.2f}, {pos[2]:.2f}): landing")
            self._require_touchdown = True
            self._start_tracked_landing()

    def _srv_land(self, req, res):
        with self._lock:
            if self.state in self.AIRBORNE and self.state != "LANDING" and not self._tracking_ready():
                # no pose to land on
                self._clear_motion_commands()
                self._land_without_pose("land requested without pose")
                res.success, res.message = True, f"landing without pose ({self.pose_loss_action})"
            elif self.state in ("TAKEOFF", "ACQUIRING", "FLYING", "MANUAL"):
                self._start_tracked_landing()
                res.success, res.message = True, "landing"
            elif self.state == "ARMED":
                self._rc_ground(armed=False)
                self._send()
                self.state = "IDLE"
                res.success, res.message = True, "was on the ground: disarmed"
            elif self.state == "LANDING":
                res.success, res.message = True, "landing already in progress"
            else:
                res.success, res.message = False, f"nothing to land in state {self.state}"
        return res

    def _srv_hold(self, req, res):
        with self._lock:
            tel = self._tel()
            if (tel is None or not tel.armed or tel.flight_flags & self.OVERRIDE_BLOCK_FLAGS
                    or self.state not in self.AIRBORNE or self._fw_land_sent):
                res.success, res.message = False, f"cannot hold in state {self.state}"
            elif not self._tracking_ready():
                res.success, res.message = False, "hold needs a fresh camera pose"
            else:
                self._resume_hold()
                self._send()
                res.success, res.message = True, "holding current position and heading"
        return res

    # ------------------------------------------------------------------ control loop
    def _update_msp_imu(self, tel):
        rx = tel.imu_received_at
        age = time.monotonic() - rx
        if rx <= self._msp_imu_at or not 0.0 <= age < 0.15:
            return
        if tel.attitude_received_at == 0.0 or abs(rx - tel.attitude_received_at) > 0.08:
            return
        self._msp_imu_at = rx
        # ICM20948 uses 4096 counts/g. MSP_RAW_IMU sends accSmooth divided by eight.
        accel = tuple(count * G_ACCEL / 512.0 for count in tel.acc)
        if not 0.2 * G_ACCEL <= math.hypot(*accel) <= 4.0 * G_ACCEL:
            return
        # Magis roll/pitch are right-handed. Compass heading increases clockwise.
        r, p, y = (math.radians(degrees) * 0.5 for degrees in (tel.roll_deg, tel.pitch_deg, -tel.heading_deg))
        sr, cr = math.sin(r), math.cos(r)
        sp, cp = math.sin(p), math.cos(p)
        sy, cy = math.sin(y), math.cos(y)
        msg = Imu()
        ns = self.get_clock().now().nanoseconds - round(age * 1e9)
        msg.header.stamp = Time(nanoseconds=ns).to_msg()
        msg.header.frame_id = "base_link"
        msg.orientation.x = sr * cp * cy - cr * sp * sy
        msg.orientation.y = cr * sp * cy + sr * cp * sy
        msg.orientation.z = cr * cp * sy - sr * sp * cy
        msg.orientation.w = cr * cp * cy + sr * sp * sy
        msg.angular_velocity_covariance[0] = -1.0
        msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z = accel
        self.pose.update_imu(msg)
        self.pub_imu.publish(msg)

    def _update_rc_profile(self, tel):
        changes = {}
        if tel.rc_tuning is not None:
            rate, expo = tel.rc_tuning
            if 0 < rate <= 255 and 0 <= expo <= 100:
                changes.update(rate8=rate, expo8=expo)
        if tel.rc_mid is not None and 1400 <= tel.rc_mid <= 1600:
            changes["midrc"] = tel.rc_mid
        if any(getattr(self.ctrl.profile, key) != value for key, value in changes.items()):
            self.ctrl.profile = replace(self.ctrl.profile, **changes)

    def _on_gc(self, phase, info):
        if phase == "start":
            self._gc_started = time.monotonic()
        elif self._gc_started is not None:
            now = time.monotonic()
            if now - self._gc_started >= 0.02:
                self._gc_pauses.append((self._gc_started, now, info.get("generation")))
            self._gc_started = None

    def _timed_control(self):
        now = time.monotonic()
        if self._control_at is not None and now - self._control_at >= 0.1:
            self._control_gaps.append((self._control_at, now))
        self._control_at = now
        self._control_fn()

    def _report_stalls(self, client):
        """Log each MSP send stall with where the writer thread spent it and what overlapped it."""
        stalls = client.drain_tx_stalls()
        if not stalls:
            return
        worker_gaps = self.pose.drain_worker_gaps() if self.split_fusion else ()
        windows = {"GC pause": tuple((a, b) for a, b, _ in self._gc_pauses),
                   "control loop gap": tuple(self._control_gaps),
                   "fusion worker gap": tuple(worker_gaps)}
        for stall in stalls:
            start, end = stall.started_at, stall.started_at + stall.gap_s
            parts = {"late wake from sleep": stall.late_wake_s, "client lock wait": stall.lock_wait_s,
                     "sendall": stall.send_s}
            parts["other"] = max(0.0, stall.gap_s - sum(parts.values()))
            cause = max(parts, key=parts.get)
            overlaps = [f"{name} {b - a:.2f} s" for name, spans in windows.items()
                        for a, b in spans if a < end and b > start]
            self.get_logger().warn(
                f"MSP send stall {stall.gap_s:.2f} s, mostly {cause}: "
                + ", ".join(f"{k} {v:.2f}" for k, v in parts.items())
                + (f"; overlapping {', '.join(overlaps)}" if overlaps else "; nothing else in this process stalled"))

    def _control_with_fusion(self):
        self.pose.refresh()
        self._control()

    def _control(self):
        with self._lock:
            tel = self._tel()
            if tel is None:
                if self.state != "DISCONNECTED":
                    c = self.client
                    reason = c.disconnect_reason if c is not None else None
                    detail = ""
                    if reason is None:
                        reason = "no fresh telemetry"
                        if c is not None and not self.sim_time:
                            telemetry = c.telemetry
                            stamp = telemetry.status_received_at
                            if stamp:
                                reason = f"last MSP_STATUS {time.monotonic() - stamp:.2f} s ago"
                            if telemetry.loop_stats_samples:
                                detail = (f", last reported firmware RX peak {telemetry.msp_rx_backlog_max} bytes"
                                          f", UART dropped {telemetry.uart_rx_dropped} bytes total")
                    self.get_logger().warn(f"MSP telemetry lost ({reason}, frames {c.rx_frames if c else 0}{detail})")
                if self.client is not None:
                    self.client.send_rc = False
                self._handle_msp_interruption()
                self.state = "DISCONNECTED"
                return
            if self.state == "DISCONNECTED":
                if self._land_on_reconnect and tel.armed:
                    self.rcmd = rc.RcCommand.neutral(self.ctrl.profile, throttle=rc.RC_MID, aux4=rc.ARM_ON)
                    self._land_without_pose("MSP telemetry restored after airborne interruption")
                else:
                    self.state = "EXTERNAL_ARMED" if tel.armed and not self.telemetry_only else "IDLE"
                    self._rc_ground(armed=False)
                self._land_on_reconnect = False
            if self.msp_imu:
                self._update_msp_imu(tel)
            alt_m = tel.alt_cm / 100.0
            vario_m_s = tel.vario_cm_s / 100.0
            # Firmware altitude 0 = the pad (its post-arming reference) until the ToF or arming makes
            # height meaningful; the raw values are still published unchanged.
            z_blind = self._z_blind(tel)
            fusion_alt, fusion_vario = (0.0, 0.0) if z_blind else (alt_m, vario_m_s)
            if self.pose.tof_input == "msp" and tel.tof_sequence != self._msp_tof_sequence:
                self._msp_tof_sequence = tel.tof_sequence
                self._tof_seen_at = self._now()
                stamp = self.get_clock().now().to_msg()
                raw = PointStamped()
                raw.header.stamp = stamp
                raw.header.frame_id = "tof"
                raw.point.z = tel.tof_mm / 1000.0 if tel.tof_mm else math.nan
                self.pub_tof_raw.publish(raw)
                self.pose.update_msp_tof(tel.tof_mm, tel.tof_cosine, fusion_alt, stamp)
            if self.msp_baro and tel.baro_sample_ms:
                if tel.baro_sample_ms != self._msp_baro_sample_ms:
                    self._msp_baro_sample_ms = tel.baro_sample_ms
                    self._baro_seen_at = self._now()
                    stamp = self.get_clock().now()
                    pressure = PointStamped()
                    pressure.header.stamp = stamp.to_msg()
                    pressure.header.frame_id = "world"
                    pressure.point.z = tel.baro_cm / 100.0
                    self.pub_baro.publish(pressure)
                    self.pose.update_firmware_altitude(0.0 if z_blind else pressure.point.z, None,
                                                       stamp.nanoseconds * 1e-9)
            elif self.pose.tof_input == "msp":
                if tel.altitude_samples != self._msp_altitude_samples:
                    self._msp_altitude_samples = tel.altitude_samples
                    self.pose.update_firmware_altitude(fusion_alt, fusion_vario, self._now())
            else:
                self.pose.update_baro(fusion_alt, fusion_vario)
            if not tel.armed and self.state not in self.AIRBORNE:
                self._update_rc_profile(tel)
            relocks = self.pose.pose_relocks
            if relocks != self._pose_relocks:
                self._pose_relocks = relocks
                self.ctrl.reset_xy()
            if self.telemetry_only:
                self.state = "ARMED" if tel.armed else "IDLE"
                return
            if self.state == "EXTERNAL_ARMED":
                if tel.armed:
                    return
                self.state = "IDLE"
            # firmware disarmed by itself (failsafe, firmware LAND, crash): follow it
            if not tel.armed and (self.state == "ARMED" or self.state in self.AIRBORNE):
                self.get_logger().info(f"firmware disarmed in state {self.state}")
                self._clear_motion_commands()
                self._baro_landing = self._fw_land_sent = False
                self._rc_ground(armed=False)
                self.state = "IDLE"

            self._land_if_outside_geofence()
            if self.state in self.TAKING_OFF:
                fault = self._takeoff_fault()
                if fault is not None:
                    self._abort_takeoff(fault)

            if self.state == "MANUAL":
                if tel.flight_flags & self.OVERRIDE_BLOCK_FLAGS:
                    self._clear_motion_commands()
                    self.rcmd = rc.RcCommand.neutral(self.ctrl.profile, throttle=rc.RC_MID, aux4=rc.ARM_ON)
                    self._land_without_pose("manual override interrupted by a firmware fault")
                elif self._now() - self._last_rc_override <= self.cmd_timeout:
                    self.rcmd = self._override
                elif self._tracking_ready():
                    self._resume_hold()
                    self.get_logger().info("manual override released: holding current position")
                else:
                    self._clear_motion_commands()
                    self.rcmd = rc.RcCommand.neutral(self.ctrl.profile, throttle=rc.RC_MID, aux4=rc.ARM_ON)
                    self._land_without_pose("manual override released without tracking")
            elif self.state == "LANDING" and self._baro_landing:
                self._baro_land(tel)
            elif self.state in ("TAKEOFF", "ACQUIRING") and self._baro_target is not None:
                self._fly_baro(tel)
            elif self.state in ("TAKEOFF", "FLYING", "LANDING"):
                self._fly(tel)
            elif self.state in ("IDLE", "ARMED"):
                self._rc_ground(armed=self.state == "ARMED")
            self._send()
            self.client.send_rc = True

    def _pose_step(self, pmsg):
        """Return the time step only when a new fused estimate is available."""
        stamp = pmsg.header.stamp.sec + pmsg.header.stamp.nanosec * 1e-9
        if self._last_pose_stamp is not None and stamp <= self._last_pose_stamp:
            return None
        dt = (stamp - self._last_pose_stamp) if self._last_pose_stamp is not None else 1.0 / self.rate_hz
        self._last_pose_stamp = stamp
        return dt

    def _fly(self, tel):
        g = self.ctrl.g
        if not self._tracking_ready():
            # Camera pose older than pose_timeout (the EKF coasted through shorter gaps). While FLYING:
            # lower by pose_loss_descend on the barometer (a drone too high or drifting out of view is
            # often recovered lower), wait pose_loss_regain_s for the camera, then land if it is still
            # missing. Resuming after a regain is decided below (geofence check).
            self._landed_since = None
            now = self._now()
            alt = tel.alt_cm / 100.0 if tel is not None else 0.0
            if self._pose_lost_since is None:
                self._pose_lost_since = now
                self._pl_reached_at = None
                self._pl_target = None
                if self.state == "FLYING" and self.pose_loss_descend > 0.0:
                    self._pl_target = max(alt - self.pose_loss_descend, self.pose_loss_min_h)
                    self.get_logger().warn(
                        f"camera pose missing for {self.pose_timeout:.2f} s: lowering from {alt:.2f} m to "
                        f"{self._pl_target:.2f} m, then landing unless the pose returns inside the geofence "
                        f"within {self.pose_loss_regain_s:.1f} s")
                else:
                    self.get_logger().warn(
                        f"camera pose missing for {self.pose_timeout:.2f} s: holding sticks neutral, "
                        f"landing in {self.pose_loss_land_s:.2f} s unless it returns")
            thr = rc.RC_MID
            if self._pl_target is not None:
                descent_s = self.pose_loss_descend / max(self.pose_loss_rate, 0.05) + 1.5
                if self._pl_reached_at is None:
                    if alt > self._pl_target + 0.02 and now - self._pose_lost_since < descent_s:
                        thr = rc.climb_rate_to_throttle(-self.pose_loss_rate, self.ctrl.profile)
                    else:
                        self._pl_reached_at = now
                        self.get_logger().info(f"lowered to {alt:.2f} m: waiting for the camera pose")
                lost_for = None if self._pl_reached_at is None else now - self._pl_reached_at
                give_up = self.pose_loss_regain_s
            else:
                lost_for = now - self._pose_lost_since
                give_up = self.pose_loss_land_s
            self.rcmd = rc.RcCommand.neutral(self.ctrl.profile, throttle=thr, aux4=rc.ARM_ON)
            if lost_for is not None and lost_for > give_up and not self._fw_land_sent:
                self._land_without_pose("pose source lost")
            return
        if self._pose_lost_since is not None:
            self.get_logger().info("pose source back")
            self._pose_lost_since = None
            lowered, self._pl_target, self._pl_reached_at = self._pl_target is not None, None, None
            if self._fw_land_sent:
                return  # firmware landing in progress; it will disarm on touchdown
            if lowered:
                pos, _, _, _ = self.pose.get()
                if self.fence is None or self.fence.contains(pos[0], pos[1], pos[2]):
                    self.get_logger().info(
                        f"pose back inside the geofence at ({pos[0]:+.2f}, {pos[1]:+.2f}, {pos[2]:.2f}): "
                        "holding here")
                    self._hold_here()
                    self.ctrl.reset()
                else:
                    self.get_logger().warn(
                        f"pose back at ({pos[0]:+.2f}, {pos[1]:+.2f}, {pos[2]:.2f}) OUTSIDE the geofence: landing")
                    self._hold_here()
                    self.ctrl.reset()
                    self._landed_since = self._tof_landed_since = self._landing_deadline = None
                    self._baro_landed_since = None
                    self.state = "LANDING"
        if self._fw_land_sent:
            self.rcmd = rc.RcCommand.neutral(self.ctrl.profile, throttle=rc.RC_MID, aux4=rc.ARM_ON)
            return

        pos, vel, yaw, pmsg = self.pose.get()
        dt = self._pose_step(pmsg)
        if dt is None:
            return
        if self.state == "FLYING":
            sv = self._last_safety_vel
            svx = svy = 0.0
            if sv and self._now() - sv[0] < 0.3:
                svx, svy = sv[1].linear.x, sv[1].linear.y
            has_safety_adj = abs(svx) > 1e-4 or abs(svy) > 1e-4
            vc = self._last_vel_cmd
            if vc and self._now() - vc[0] < self.cmd_timeout:
                m = vc[1]
                self.sp.velocity_mode = True
                vx_req = m.linear.x + svx
                vy_req = m.linear.y + svy
                xy = math.hypot(vx_req, vy_req)
                limit = min(1.0, g.v_max_xy / xy) if xy > 0.0 else 1.0
                self.sp.vx, self.sp.vy = vx_req * limit, vy_req * limit
                self.sp.vz = rc.clamp(m.linear.z, -g.v_max_down, g.v_max_up)
                yaw = self.sp.yaw + rc.clamp(m.angular.z, -1.0, 1.0) * dt
                self.sp.yaw = math.atan2(math.sin(yaw), math.cos(yaw))
            elif has_safety_adj:
                self.sp.velocity_mode = True
                xy = math.hypot(svx, svy)
                limit = min(1.0, g.v_max_xy / xy) if xy > 0.0 else 1.0
                self.sp.vx, self.sp.vy = svx * limit, svy * limit
                self.sp.vz = 0.0
            elif self.sp.velocity_mode or (
                self._last_target_rx is not None and self._now() - self._last_target_rx > self.cmd_timeout
            ):
                self._last_target_rx = None
                self.sp.velocity_mode = False
                self.sp.vx = self.sp.vy = self.sp.vz = 0.0
                self._last_vel_cmd = None
        elif self.state == "TAKEOFF":
            if pos[2] - self._landing_pad_z < 0.10:
                self.ctrl.reset()  # no integrator wind-up against ground friction
            if abs(self.sp.z - pos[2]) < 0.08:
                self.state = "FLYING"
                self.get_logger().info(f"take-off complete at z={pos[2]:.2f} m")
        elif self.state == "LANDING":
            self.sp.velocity_mode = True
            self.sp.vx = self.sp.vy = 0.0
            self.sp.vz = -self.land_speed
            self.sp.z = min(self.sp.z, pos[2] + 0.05)
            height = pos[2] - self._landing_pad_z
            timed_out = self._landing_timed_out(height)
            baro_down = not timed_out and self._baro_touchdown(tel)
            if timed_out or baro_down or self._touchdown(tel, height, vel[2], 0.7):
                self.get_logger().info("landing timer expired: disarming" if timed_out
                                       else "barometer touchdown: disarming" if baro_down
                                       else "touchdown: disarming")
                self._rc_ground(armed=False)
                self.state = "IDLE"
                return

        vmax_up = g.v_max_up
        sp_vz = self.sp.vz
        if self.state == "TAKEOFF":
            g.v_max_up = min(g.v_max_up, self.takeoff_speed)
            self.sp.vz = min(self.sp.vz, self.takeoff_speed)
        setpoint = self._fenced_setpoint(pos, vel, dt)
        roll, pitch, thr, yaw_s = self.ctrl.update(setpoint, pos, vel, yaw, dt, integrate_z=self.state == "FLYING")
        g.v_max_up = vmax_up
        self.sp.vz = sp_vz
        if self.state == "LANDING" and pos[2] - self._landing_pad_z < self.land_z:
            thr = rc.climb_rate_to_throttle(-self.land_speed, self.ctrl.profile)
        if self.state == "LANDING" and pos[2] - self._landing_pad_z < self.land_level_z:
            # Level off near the floor: no tilt, no stored XY trim, so the drone cannot skid.
            self.ctrl.reset_xy()
            roll = pitch = self.ctrl.profile.midrc
        self.rcmd = rc.RcCommand(roll=roll, pitch=pitch, throttle=thr, yaw=yaw_s, aux4=rc.ARM_ON)

    def _fenced_setpoint(self, pos, vel, dt):
        if self.fence is None:
            return self.sp
        room = self.fence.room
        landing = self.state == "LANDING"
        safe = self.sp
        if not landing:
            if self.sp.velocity_mode:
                for axis, speed in zip("xyz", (self.sp.vx, self.sp.vy, self.sp.vz)):
                    setattr(self.sp, axis, getattr(self.sp, axis) + speed * dt)
            safe = replace(self.sp, velocity_mode=False)
            self._apply_camera_fence(safe, pos, vel)
        if room is not None:
            (safe.x, safe.y), (safe.vx, safe.vy), (inward_x, inward_y) = room.guard_horizontal(
                (safe.x, safe.y), (safe.vx, safe.vy), pos, vel, self.fence_horizon)
            if inward_x * self.ctrl.ix < 0.0:
                self.ctrl.ix = 0.0
            if inward_y * self.ctrl.iy < 0.0:
                self.ctrl.iy = 0.0
        if safe is not self.sp and self.sp.velocity_mode:
            self.sp.x, self.sp.y, self.sp.z = safe.x, safe.y, safe.z
        return safe

    def _apply_camera_fence(self, safe, pos, vel):
        target = (safe.x, safe.y, safe.z)
        bounded = self.fence.clamp(*target)
        predicted = tuple(p + self.fence_horizon * v for p, v in zip(pos, vel))
        recovery = not self.fence.contains(*predicted)
        if recovery:
            bounded = self.fence.clamp(*predicted, inset=0.08)
        safe.x, safe.y, safe.z = bounded
        lookahead = tuple(p + self.fence_horizon * v for p, v in
                          zip(bounded, (safe.vx, safe.vy, safe.vz)))
        if recovery or bounded != target or not self.fence.contains(*lookahead):
            safe.vx = safe.vy = safe.vz = 0.0

    # ------------------------------------------------------------------ state
    def _state_tick(self):
        client = self.client
        link = client.link_stats() if client is not None and client.connected else None
        self._publish_state(link)
        if client is not None:
            for channel, before, after in client.drain_timing_gaps():
                if channel not in ("TCP TX", "RC TX"):   # send gaps are reported with a breakdown below
                    self.get_logger().warn(f"MSP timing gap {channel}: {after - before:.3f} s")
            self._report_stalls(client)
            self._report_link_health(client, link if link is not None else client.link_stats())

    def _report_link_health(self, client, link):
        log = self.get_logger()
        errors = client.drain_errors()
        if errors:
            listed = ", ".join(f"{cmd}x{count}" for cmd, count in sorted(errors.items()))
            log.warn(f"MSP error replies (command x count): {listed}", throttle_duration_sec=2.0)
        tel = client.telemetry
        previous = self._link_seen
        seen = (id(client), link.lost_replies, link.polls_skipped, link.unsupported, tel.uart_rx_dropped)
        self._link_seen = seen
        if previous is None or previous[0] != seen[0]:
            return  # New connection: the first report only sets the baseline.
        if link.lost_replies > previous[1] or link.polls_skipped > previous[2]:
            log.warn(f"MSP link congested: {link.lost_replies} lost replies, {link.polls_skipped} skipped polls, "
                     f"{link.in_flight_bytes} bytes unanswered, baseline reply "
                     f"{link.baseline_rtt_s * 1000:.0f} ms, slowest {link.max_reply_latency_s * 1000:.0f} ms",
                     throttle_duration_sec=2.0)
        if link.unsupported != previous[3]:
            log.info(f"MSP commands not supported by this firmware, no longer polled: {list(link.unsupported)}")
        if tel.uart_rx_dropped > previous[4]:
            log.warn(f"Firmware MSP UART dropped {tel.uart_rx_dropped - previous[4]} received bytes "
                     f"(RX ring full)", throttle_duration_sec=2.0)

    def _publish_state(self, link=None):
        m = DroneState()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = "world"
        m.drone_id = int(self.drone_id)
        with self._lock:
            m.state = self.state
            profile = self.ctrl.profile
            m.legacy_alt_hold = profile.legacy_alt_hold
            m.alt_hold_deadband = profile.alt_hold_deadband
            m.rc_mid = profile.midrc
            m.roll_pitch_deadband = profile.roll_pitch_deadband
            m.rc_rate = profile.rate8
            m.rc_expo = profile.expo8
            m.max_angle_deg = profile.max_angle_deg
            m.rc_streaming = self.client is not None and self.client.connected and self.client.send_rc
            if m.rc_streaming:
                m.rc_sent = self.rcmd.wire()
            m.target = Point(x=float(self.sp.x), y=float(self.sp.y), z=float(self.sp.z))
            tel = self._tel()
            now = self._now()
            tof_fresh = now - self._tof_seen_at < self.pose.tof_timeout
            baro_fresh = now - self._baro_seen_at < self.pose.tof_timeout
        m.link_ok = tel is not None
        m.msp_status_age_s = m.msp_rtt_ms = math.nan
        if link is not None:
            if link.baseline_rtt_s > 0.0:   # 0.0: no reply within the RTT window
                m.msp_rtt_ms = float(link.baseline_rtt_s * 1000.0)
            m.msp_lost_replies = int(link.lost_replies)
            m.msp_polls_skipped = int(link.polls_skipped)
            status_at = self.client.telemetry.status_received_at if self.client is not None else 0.0
            if status_at > 0.0:
                m.msp_status_age_s = float(max(0.0, time.monotonic() - status_at))
        m.tof_range_m = m.baro_alt_m = m.fw_alt_m = m.fw_vario_m_s = math.nan
        if tel is not None:
            m.armed, m.ok_to_arm = tel.armed, tel.ok_to_arm
            m.flight_flags, m.i2c_errors = tel.flight_flags, tel.i2c_errors
            m.roll_deg, m.pitch_deg, m.heading_deg = float(tel.roll_deg), float(tel.pitch_deg), float(tel.heading_deg)
            if tel.altitude_samples:
                m.fw_alt_m, m.fw_vario_m_s = tel.alt_cm / 100.0, tel.vario_cm_s / 100.0
            if tof_fresh and tel.tof_mm:
                m.tof_range_m = tel.tof_mm / 1000.0
            if baro_fresh and tel.baro_sample_ms:
                m.baro_alt_m = tel.baro_cm / 100.0
            m.vbat_v, m.current_a, m.battery_pct = tel.vbat_mv / 1000.0, tel.current_ma / 1000.0, int(tel.soc_pct)
        m.pose_valid = self.pose.valid()
        m.tof_active = self.pose.tof_active()
        m.imu_active = self.pose.imu_active()
        _, _, _, pm = self.pose.get()
        if pm is not None:
            m.pose = pm.pose
        self.pub_state.publish(m)


def main():
    rclpy.init()
    node = DroneManager()
    # Control, sensor callbacks and /clock on this thread; blocking service handlers on another, so
    # they never hold up control. Both executors are single-threaded (see DroneManager.__init__).
    ex = rclpy.executors.SingleThreadedExecutor()
    ex.add_node(node)
    service_ex = rclpy.executors.SingleThreadedExecutor()
    service_ex.add_node(node.service_node)

    def spin_services():
        try:
            service_ex.spin()
        except rclpy.executors.ExternalShutdownException:
            pass

    threading.Thread(target=spin_services, daemon=True).start()
    try:
        ex.spin()
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        service_ex.shutdown(timeout_sec=2.0)
        ex.shutdown(timeout_sec=2.0)
        if node.client is not None:
            node.client.stop()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
