"""
Pose-source interface with optional EKF sensor fusion.

Subscribes to `geometry_msgs/PoseStamped` on the relative topic `pose`
(i.e. /pluto_N/pose in the drone's namespace), in world ENU, metres.

When `use_imu` is True (default) and IMU measurements are available on `imu_topic` (e.g. /pluto_N/imu):
  - Fuses high-rate (250 Hz) IMU linear acceleration & orientation with camera poses (30 Hz).
  - Estimates 3D position, low-noise velocity, and accelerometer bias via EkfEstimator.
  - Automatically falls back to finite-difference low-pass filter if IMU is unavailable.
"""
import math
import threading

from geometry_msgs.msg import PointStamped, PoseStamped, Quaternion
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, LaserScan, Range

from .ekf import EkfEstimator, wrap_angle, yaw_from_quat
from .vl53l0x_tof import floor_height


EKF_PARAMETERS = (
    "accel_noise", "bias_noise", "cam_noise_xy", "cam_noise_z", "baro_noise_z",
    "baro_noise_vz", "outlier_gate_dist", "cv_accel_noise",
)


def declare_pose_parameters(node):
    """Use the same defaults for in-process and separate-process fusion."""
    defaults = EkfEstimator()
    values = {
        "imu_reference_yaw": 0.0,
        **{f"ekf.{name}": getattr(defaults, name) for name in EKF_PARAMETERS},
        "tof.input": "off",
        "tof.topic": "tof_range",
        "tof.mount_z": -0.020,
        "tof.sigma_m": 0.02,
        "tof.gate_m": 0.30,
        "tof.timeout_s": 0.20,
        "tof.min_tilt_cos": 0.85,
        # On the pad (estimated height below this), MSP ToF is the height source before takeoff:
        # ranges under 30 mm are accepted, and the first range is not vetoed by firmware altitude
        # (the barometer drifts before arming; the firmware zeroes it only when it arms).
        "tof.pad_max_m": 0.15,
        # false: never correct height from the camera (a small tag seen from ~3 m gives a biased,
        # noisy Z). Height then comes from ToF, else firmware altitude, else the ground plane.
        "camera_z": True,
    }
    return {name: node.declare_parameter(name, value).value for name, value in values.items()}


class PoseSource:
    def __init__(self, node, topic="pose", imu_topic="imu", use_imu=True, timeout=0.5, ekf_timeout=1.5,
                 vel_tau=0.08, publish_filtered=True, subscribe_imu=True, imu_timeout=0.8,
                 camera_queue_depth=10, max_camera_age=None):
        self.node = node
        self.timeout = timeout
        self.ekf_timeout = ekf_timeout
        self.vel_tau = vel_tau
        self.use_imu = bool(use_imu)
        self.imu_timeout = imu_timeout
        self.max_camera_age = max_camera_age
        self._align_imu_yaw = self.use_imu and not subscribe_imu
        self._imu_yaw_aligned = False
        self.publish_filtered = bool(publish_filtered)
        self._lock = threading.Lock()

        self.pos = None
        self.vel = (0.0, 0.0, 0.0)
        self.yaw = 0.0
        self.msg = None
        self._t_msg = None          # header stamp of the last pose/estimate (s)
        self._t_rx = None           # node clock when last accepted camera pose arrived (s)
        self.camera_stamp_ns = 0   # capture time of the last accepted camera pose
        self._last_camera_input_ns = -1
        self._t_last_pose_stamp = None
        self._t_last_imu_stamp = None

        # IMU state tracking
        self._t_imu = None
        self._t_imu_rx = None
        config = declare_pose_parameters(node)
        reference_yaw = config["imu_reference_yaw"]
        self._imu_reference_sin = math.sin(reference_yaw * 0.5)
        self._imu_reference_cos = math.cos(reference_yaw * 0.5)
        self.ekf = EkfEstimator(**{name: config[f"ekf.{name}"] for name in EKF_PARAMETERS})

        self.tof_input = config["tof.input"]
        self._prediction_stamp = None
        tof_topic = config["tof.topic"]
        self.tof_mount_z = config["tof.mount_z"]
        self.tof_sigma = config["tof.sigma_m"]
        self.tof_gate = config["tof.gate_m"]
        self.tof_timeout = config["tof.timeout_s"]
        self.tof_min_cos = config["tof.min_tilt_cos"]
        self.tof_pad_max = config["tof.pad_max_m"]
        self.camera_z = bool(config["camera_z"])
        self._imu_orientation = None
        self._tof_candidate = None
        self._tof_accepted_at = None
        self._tof_last_stamp = None
        self._z_mode = "baro"       # hysteresis state: "tof" (<=2.0 m) | "baro" (>2.0 m or timeout)
        self._tof_high_z = 2.00     # switch to baro above 2.0 m
        self._tof_low_z = 1.85      # re-engage ToF below 1.85 m (15 cm hysteresis deadband)
        self._firmware_altitude = None
        self.pub_tof = None
        tof_inputs = {"range": (Range, self._range_cb), "scan": (LaserScan, self._scan_cb)}
        if self.tof_input != "off":
            if self.tof_input not in (*tof_inputs, "msp") or (self.tof_input != "msp" and not self.use_imu):
                raise ValueError("ToF input must be msp or a range/scan input with use_imu=true")
            if not all(math.isfinite(x) and x > 0
                       for x in (self.tof_sigma, self.tof_gate, self.tof_timeout)):
                raise ValueError("ToF sigma, innovation gate and timeout must be positive and finite")
            if self.tof_input in tof_inputs:
                msg_type, callback = tof_inputs[self.tof_input]
                node.create_subscription(msg_type, tof_topic, callback, qos_profile_sensor_data)
            self.pub_tof = node.create_publisher(PointStamped, "tof_measurement", 10)

        # Subscribers
        node.create_subscription(PoseStamped, topic, self._pose_cb, camera_queue_depth)
        if self.use_imu and subscribe_imu:
            node.create_subscription(Imu, imu_topic, self.update_imu, 50)

        # Telemetry / diagnostic publishers
        if self.publish_filtered:
            self.pub_filtered_pose = node.create_publisher(PoseStamped, "filtered_pose", 10)
            self.pub_filtered_odom = node.create_publisher(Odometry, "filtered_odom", 10)
        else:
            self.pub_filtered_pose = None
            self.pub_filtered_odom = None

    def _now(self):
        return self.node.get_clock().now().nanoseconds * 1e-9

    def _camera_fresh(self):
        return self._t_rx is not None and 0.0 <= self._now() - self._t_rx < self.timeout

    def imu_active(self):
        return self.use_imu and self._t_imu_rx is not None and 0.0 <= self._now() - self._t_imu_rx < self.imu_timeout

    def update_imu(self, m: Imu):
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        a_m = (m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z)
        x, y, z, w = m.orientation.x, m.orientation.y, m.orientation.z, m.orientation.w
        s, c = self._imu_reference_sin, self._imu_reference_cos
        # Left-multiply by the reference rotation to express body attitude in world ENU.
        q = (c * x - s * y, c * y + s * x, c * z + s * w, c * w - s * z)

        with self._lock:
            if self._t_imu is not None and t <= self._t_imu:
                return
            self._t_imu = t
            self._t_imu_rx = self._now()
            self._t_last_imu_stamp = t
            self._imu_orientation = q if m.orientation_covariance[0] != -1.0 else None

            if not self.ekf.initialized:
                # Wait for initial camera pose to fix global position
                return
            if self._align_imu_yaw and not self._imu_yaw_aligned:
                self.ekf.yaw_offset = wrap_angle(self.ekf.yaw - yaw_from_quat(q))
                self._imu_yaw_aligned = True

            if self._prediction_stamp is not None:
                dt = t - self._prediction_stamp
                if dt <= 0.0:
                    return
                if dt > self.imu_timeout:
                    self.ekf.predict_constant_velocity(dt)
                else:
                    self.ekf.predict_imu(a_m, q, dt, t=t, align_world_yaw=self._align_imu_yaw)
            self._prediction_stamp = t
            self.pos, self.vel, self.yaw = self.ekf.get_state()
            self._t_msg = t

            # Synthesize PoseStamped so drone_manager has the latest timestamp & pose
            pmsg = PoseStamped()
            pmsg.header.stamp = m.header.stamp
            pmsg.header.frame_id = "world"
            pmsg.pose.position.x = float(self.pos[0])
            pmsg.pose.position.y = float(self.pos[1])
            pmsg.pose.position.z = float(self.pos[2])
            # Yaw orientation around Z
            cy = math.cos(self.yaw * 0.5)
            sy = math.sin(self.yaw * 0.5)
            pmsg.pose.orientation = Quaternion(x=0.0, y=0.0, z=float(sy), w=float(cy))
            self.msg = pmsg

            # Without a recent camera pose this is dead reckoning that can drift metres within
            # seconds. Do not hand it to the separation monitor or the mission.
            if self._camera_fresh():
                self._publish_filtered(pmsg.header.stamp)

    def _range_cb(self, msg):
        self._range_update(msg.range, msg.min_range, msg.max_range, msg.header.stamp)

    def _scan_cb(self, msg):
        if len(msg.ranges) == 1:
            self._range_update(msg.ranges[0], msg.range_min, msg.range_max, msg.header.stamp)

    def _tof_active(self):
        if self.ekf.initialized and self.ekf.x[2] > self._tof_high_z:
            self._z_mode = "baro"
            return False
        fresh = self._tof_accepted_at is not None and 0 <= self._now() - self._tof_accepted_at <= self.tof_timeout
        if not fresh:
            self._z_mode = "baro"
            return False
        return self._z_mode == "tof"

    def tof_active(self):
        with self._lock:
            return self._tof_active()

    def _firmware_altitude_active(self):
        return self._firmware_altitude is not None and 0 <= self._now() - self._firmware_altitude[1] <= self.tof_timeout

    def _accept_tof(self, height, stamp, t):
        self._tof_accepted_at = t
        self._z_mode = "tof"
        sample = PointStamped()
        sample.header.stamp = stamp
        sample.header.frame_id = "world"
        sample.point.z = height
        self.pub_tof.publish(sample)

    def _range_update(self, distance, min_range, max_range, stamp):
        t = stamp.sec + stamp.nanosec * 1e-9
        with self._lock:
            if (not -0.05 <= self._now() - t <= self.tof_timeout or self._imu_orientation is None
                    or abs(t - self._t_imu) > 0.08 or
                    (self._tof_last_stamp is not None and t <= self._tof_last_stamp)):
                return
            self._tof_last_stamp = t
            height = floor_height(distance, min_range, max_range, self._imu_orientation,
                                  self.tof_mount_z, self.tof_min_cos)
            if height is not None:
                self._apply_tof(height, stamp, t)

    def _predict_without_imu(self, t):
        if self._prediction_stamp is None:
            self._prediction_stamp = t
        elif t > self._prediction_stamp:
            self.ekf.predict_constant_velocity(t - self._prediction_stamp)
            self._prediction_stamp = t

    def _near_pad(self, height):
        """Height and current estimate both say the drone is on (or just above) its pad."""
        return height <= self.tof_pad_max and (not self.ekf.initialized or self.ekf.x[2] <= self.tof_pad_max)

    def update_msp_tof(self, range_mm, tilt_cosine, firmware_altitude, stamp):
        # 0 means no measurement. Ranges under 30 mm are only trusted while sitting on the pad.
        if self.tof_input != "msp" or not (0 < range_mm < 2000 and self.tof_min_cos <= tilt_cosine <= 1.0):
            return
        t = stamp.sec + stamp.nanosec * 1e-9
        height = (range_mm / 1000.0 - self.tof_mount_z) * tilt_cosine
        with self._lock:
            on_pad = self._near_pad(height)
            if range_mm < 30 and not on_pad:
                return
            # Camera depth can be badly biased near the pad. Require that the first airborne
            # range be plausible against onboard altitude, which is pad-relative. On the pad
            # the ToF itself is the reference: the barometer may have drifted before arming.
            first_range = self._tof_accepted_at is None
            if first_range and not on_pad and abs(height - firmware_altitude - self.ekf.ground_z) > self.tof_gate:
                return
            # Returning to ToF on the pad after a dropout: reset height to the range instead of
            # gating it against an estimate the barometer may have dragged away meanwhile.
            self._apply_tof(height, stamp, t, initialize_height=first_range or (on_pad and not self._tof_active()))

    def _apply_tof(self, height, stamp, t, initialize_height=False):
        if not self.ekf.initialized:
            self._tof_candidate = (height, stamp, t)
            return
        # Hysteresis deadband [1.85, 2.00] m: switch to baro above 2.0 m, re-engage ToF below 1.85 m.
        if not initialize_height:
            z_est = float(self.ekf.x[2])
            if z_est > self._tof_high_z:
                self._z_mode = "baro"
                return
            if self._z_mode == "baro" and z_est >= self._tof_low_z:
                return
        no_imu = not self.imu_active()
        if no_imu:
            self._predict_without_imu(t)
        # Tighten the gate after acquisition. A short return can be another drone below.
        gate = self.tof_gate * 0.5 if self._tof_active() else self.tof_gate
        if initialize_height:
            self.ekf.initialize_tof_height(height, self.tof_sigma)
            accepted = True
        else:
            accepted = self.ekf.update_tof(height, self.tof_sigma, gate)
        if accepted:
            self._accept_tof(height, stamp, t)
        if accepted or no_imu:
            self.pos, self.vel, self.yaw = self.ekf.get_state()
            if self.msg is not None:
                self.msg.pose.position.z = float(self.pos[2])
                if no_imu:
                    self.msg.header.stamp = stamp
                    self.msg.pose.position.x, self.msg.pose.position.y = map(float, self.pos[:2])
                    self._t_msg = t
                    # Range carries no horizontal information. Stop refreshing odometry
                    # for the separation monitor when the ceiling track has expired.
                    if self._t_rx is not None and self._now() - self._t_rx < self.timeout:
                        self._publish_filtered(stamp)

    def _pose_cb(self, m: PoseStamped):
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        stamp_ns = m.header.stamp.sec * 1_000_000_000 + m.header.stamp.nanosec
        p = (m.pose.position.x, m.pose.position.y, m.pose.position.z)
        q = (m.pose.orientation.x, m.pose.orientation.y, m.pose.orientation.z, m.pose.orientation.w)

        with self._lock:
            received = self._now()
            if (stamp_ns <= self._last_camera_input_ns
                    or not all(math.isfinite(value) for value in (*p, *q))
                    or (self.max_camera_age is not None and not 0 <= received - t < self.max_camera_age)):
                return
            self._last_camera_input_ns = stamp_ns

            if self.imu_active() or self.tof_input == "msp":
                if not self.imu_active():
                    self._predict_without_imu(t)
                if not self.ekf.initialized and self._tof_candidate is not None:
                    height, stamp, tof_t = self._tof_candidate
                    self._tof_candidate = None
                    if -0.05 <= self._now() - tof_t <= self.tof_timeout:
                        p = (p[0], p[1], height)
                        self._accept_tof(height, stamp, tof_t)
                firmware_z = self._firmware_altitude_active()
                if not self.ekf.initialized and not self._tof_active():
                    if firmware_z or (not self.camera_z and self._firmware_altitude is not None):
                        p = (p[0], p[1], self._firmware_altitude[0] + self.ekf.ground_z)
                    elif not self.camera_z:
                        p = (p[0], p[1], self.ekf.ground_z)   # start on the pad, not at the camera's Z
                # A drifted estimate is recovered by the EKF's gate: three consecutive far camera
                # fixes snap XY back, while a single wild ArUco fix is still rejected.
                use_z = self.camera_z and not (self._tof_active() or firmware_z)
                if not self.ekf.update_pose(p, q_cam=q, t=t, use_z=use_z):
                    return
                self.pos, self.vel, self.yaw = self.ekf.get_state()
                if self._t_msg is None or t > self._t_msg:
                    self._t_msg = t

                pmsg = PoseStamped()
                # Ensure monotonic timestamp so drone_manager controller never sees backward time steps
                if self.msg is not None and (self.msg.header.stamp.sec > m.header.stamp.sec or
                    (self.msg.header.stamp.sec == m.header.stamp.sec and self.msg.header.stamp.nanosec >= m.header.stamp.nanosec)):
                    pmsg.header.stamp = self.msg.header.stamp
                else:
                    pmsg.header.stamp = m.header.stamp
                pmsg.header.frame_id = "world"
                pmsg.pose.position.x = float(self.pos[0])
                pmsg.pose.position.y = float(self.pos[1])
                pmsg.pose.position.z = float(self.pos[2])
                cy = math.cos(self.yaw * 0.5)
                sy = math.sin(self.yaw * 0.5)
                pmsg.pose.orientation = Quaternion(x=0.0, y=0.0, z=float(sy), w=float(cy))
                self.msg = pmsg
            else:
                # Fallback: finite-difference differentiator with low-pass filter
                if self.pos is not None and self._t_msg is not None and t > self._t_msg:
                    dt = t - self._t_msg
                    a = dt / (self.vel_tau + dt)
                    raw = tuple((p[i] - self.pos[i]) / dt for i in range(3))
                    self.vel = tuple(self.vel[i] + a * (raw[i] - self.vel[i]) for i in range(3))
                self.pos, self._t_msg = p, t
                self.yaw = yaw_from_quat(q)
                self.msg = m

            self._t_rx = received
            self.camera_stamp_ns = stamp_ns
            self._t_last_pose_stamp = t
            self._publish_filtered(self.msg.header.stamp)

    @property
    def pose_relocks(self):
        return self.ekf.pose_relocks

    def _publish_filtered(self, stamp):
        if not self.publish_filtered or self.pub_filtered_pose is None or self.pos is None:
            return

        # Filtered PoseStamped
        pmsg = PoseStamped()
        pmsg.header.stamp = stamp
        pmsg.header.frame_id = "world"
        pmsg.pose.position.x = float(self.pos[0])
        pmsg.pose.position.y = float(self.pos[1])
        pmsg.pose.position.z = float(self.pos[2])
        cy = math.cos(self.yaw * 0.5)
        sy = math.sin(self.yaw * 0.5)
        pmsg.pose.orientation = Quaternion(x=0.0, y=0.0, z=float(sy), w=float(cy))
        self.pub_filtered_pose.publish(pmsg)

        # Filtered Odometry
        if self.pub_filtered_odom is not None:
            odom = Odometry()
            odom.header.stamp = stamp
            odom.header.frame_id = "world"
            odom.child_frame_id = "base_link"
            odom.pose.pose = pmsg.pose
            odom.twist.twist.linear.x = float(self.vel[0])
            odom.twist.twist.linear.y = float(self.vel[1])
            odom.twist.twist.linear.z = float(self.vel[2])
            self.pub_filtered_odom.publish(odom)

    def valid(self):
        """
        Valid as long as external camera tracking has not been lost beyond timeout.
        When EKF is actively running with IMU (250 Hz), allows up to ekf_timeout (1.5 s)
        of dead-reckoning coasting during camera dropouts.
        """
        with self._lock:
            if self.pos is None:
                return False

            if self.imu_active():
                # Check simulation timestamp difference if available
                if self._t_last_imu_stamp is not None and self._t_last_pose_stamp is not None:
                    sim_gap = self._t_last_imu_stamp - self._t_last_pose_stamp
                    if sim_gap >= 0:
                        return sim_gap < self.ekf_timeout
                return self._t_rx is not None and (self._now() - self._t_rx < self.ekf_timeout)
            else:
                return self._t_rx is not None and (self._now() - self._t_rx < self.timeout)

    def get(self):
        """(pos, vel, yaw, PoseStamped) or (None, ...) if never received."""
        with self._lock:
            return self.pos, self.vel, self.yaw, self.msg

    def update_baro(self, alt_m: float, vario_m_s: float = None, t: float = None):
        """Forward telemetry barometer altitude and climb rate to EKF."""
        if not self.use_imu:
            return
        with self._lock:
            if not self.ekf.initialized:
                return
            ok = self.ekf.update_baro(alt_m, vario_m_s, t=t, use_altitude=not self._tof_active())
            if ok:
                self.pos, self.vel, self.yaw = self.ekf.get_state()
                if self.msg is not None:
                    self.msg.pose.position.z = float(self.pos[2])

    def update_firmware_altitude(self, alt_m, vario_m_s, t):
        """Use onboard height when raw range has expired, including near touchdown."""
        with self._lock:
            self._firmware_altitude = (alt_m, t)
            if not self.ekf.initialized:
                return
            if self._tof_active():
                # Keep a common vertical reference without assimilating the same range twice.
                self.ekf.update_baro(alt_m, use_altitude=False)
                return
            if self.ekf.baro_ground_offset is None:
                self.ekf.baro_ground_offset = self.ekf.ground_z
            if not self.imu_active():
                self._predict_without_imu(t)
            if self.ekf.update_baro(alt_m, vario_m_s):
                self.pos, self.vel, self.yaw = self.ekf.get_state()
                if self.msg is not None:
                    self.msg.pose.position.z = float(self.pos[2])
