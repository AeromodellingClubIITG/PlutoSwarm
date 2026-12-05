"""
Extended Kalman Filter (EKF) for fusing high-rate IMU measurements with 
camera-based pose estimates (e.g. ArUco ceiling camera).

State vector x (9x1):
  x[0:3] = p (position in world ENU frame, m)
  x[3:6] = v (velocity in world ENU frame, m/s)
  x[6:9] = b_a (accelerometer bias in body frame, m/s^2)

Measurements:
  - IMU (250 Hz): body-frame specific force a_m, body-to-world orientation quaternion q
  - Camera (30 Hz): world-frame position p_cam, marker orientation q_cam

Pure Python + NumPy: no ROS or Gazebo dependencies. Usable on hardware.
"""
import math
import numpy as np

G_ACCEL = 9.80665


def wrap_angle(a: float) -> float:
    """Wrap angle to [-pi, pi]."""
    return math.atan2(math.sin(a), math.cos(a))


def _unpack_quat(q):
    """Unpack quaternion from tuple/list or geometry_msgs.msg.Quaternion."""
    if hasattr(q, "w"):
        return float(q.x), float(q.y), float(q.z), float(q.w)
    return float(q[0]), float(q[1]), float(q[2]), float(q[3])


def _unpack_vec3(v):
    """Unpack 3D vector from tuple/list, Vector3, or Point."""
    if hasattr(v, "x"):
        return float(v.x), float(v.y), float(v.z)
    return float(v[0]), float(v[1]), float(v[2])


def quat_to_rot(q) -> np.ndarray:
    """Convert quaternion [x, y, z, w] or geometry_msgs.Quaternion to 3x3 rotation matrix (body -> world)."""
    x, y, z, w = _unpack_quat(q)
    n = math.sqrt(x * x + y * y + z * z + w * w)
    if n > 1e-9:
        x, y, z, w = x / n, y / n, z / n, w / n
    return np.array([
        [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - w * z),         2.0 * (x * z + w * y)],
        [2.0 * (x * y + w * z),         1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - w * x)],
        [2.0 * (x * z - w * y),         2.0 * (y * z + w * x),         1.0 - 2.0 * (x * x + y * y)]
    ], dtype=float)


def yaw_from_quat(q) -> float:
    """Extract yaw angle (rad) around world Z from quaternion [x, y, z, w] or geometry_msgs.Quaternion."""
    x, y, z, w = _unpack_quat(q)
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


class EkfEstimator:
    """
    9-state EKF estimating 3D position, 3D velocity, and 3D accelerometer bias.
    Also maintains a smooth yaw estimate fusing gyro/IMU orientation with camera marker yaw.
    Fuses:
      - 250 Hz IMU linear acceleration and orientation (prediction)
      - 30 Hz Camera world-frame (x, y, z) and marker orientation (update_pose)
      - Barometer altitude and climb rate from telemetry (update_baro)
    """
    def __init__(self,
                 accel_noise: float = 0.08,
                 bias_noise: float = 0.0002,
                 cam_noise_xy: float = 0.020,
                 cam_noise_z: float = 0.080,
                 baro_noise_z: float = 0.020,
                 baro_noise_vz: float = 0.050,
                 ground_z: float = 0.0232,
                 outlier_gate_dist: float = 1.0,
                 cv_accel_noise: float = 0.8):
        self.accel_noise = float(accel_noise)
        self.cv_accel_noise = float(cv_accel_noise)
        self.bias_noise = float(bias_noise)
        self.cam_noise_xy = float(cam_noise_xy)
        self.cam_noise_z = float(cam_noise_z)
        self.baro_noise_z = float(baro_noise_z)
        self.baro_noise_vz = float(baro_noise_vz)
        self.ground_z = float(ground_z)
        self.outlier_gate_dist = float(outlier_gate_dist)

        self.x = np.zeros(9, dtype=float)
        self.P = np.diag([0.01, 0.01, 0.01,
                          0.05, 0.05, 0.05,
                          0.01, 0.01, 0.01]).astype(float)
        self.yaw = 0.0
        self.yaw_offset = 0.0
        self.has_yaw_ref = False
        self.initialized = False
        self.last_predict_t = None
        self.last_update_t = None
        self.pose_relocks = 0
        self._consecutive_outliers = 0
        self.baro_ground_offset = None

    def init_state(self, pos, vel=None, yaw: float = 0.0):
        """Initialize filter state at first camera pose detection."""
        p = list(_unpack_vec3(pos))
        if p[2] < self.ground_z:
            p[2] = self.ground_z
        self.x[:3] = np.asarray(p, dtype=float)
        self.x[3:6] = np.asarray(_unpack_vec3(vel), dtype=float) if vel is not None else 0.0
        self.x[6:9] = 0.0
        self.P = np.diag([0.01, 0.01, 0.01,
                          0.05, 0.05, 0.05,
                          0.01, 0.01, 0.01]).astype(float)
        self.yaw = float(yaw)
        self.yaw_offset = 0.0
        self.has_yaw_ref = True
        self.initialized = True
        self._consecutive_outliers = 0
        self.baro_ground_offset = None

    def predict_imu(self, a_m, q, dt: float, t: float = None, align_world_yaw=False):
        """
        EKF prediction step using IMU measurement.
        a_m: (3,) body-frame linear acceleration including gravity (m/s^2)
        q: (4,) [x, y, z, w] orientation quaternion
        dt: sample period (s)
        """
        if not self.initialized:
            return
        dt = float(np.clip(dt, 1e-4, 0.1))
        a_m = np.asarray(_unpack_vec3(a_m), dtype=float)
        R = quat_to_rot(q)
        if align_world_yaw:
            c, s = math.cos(self.yaw_offset), math.sin(self.yaw_offset)
            R = np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]]) @ R

        # Unbiased body-frame specific force
        f_b = a_m - self.x[6:9]
        # World frame acceleration: a_w = R * f_b - g
        g_w = np.array([0.0, 0.0, G_ACCEL])
        a_w = R @ f_b - g_w

        # State integration with slight aerodynamic damping
        p = self.x[:3]
        v = self.x[3:6]
        v_damped = v * (1.0 - 0.02 * dt)
        self.x[:3] = p + v_damped * dt + 0.5 * a_w * (dt * dt)
        self.x[3:6] = np.clip(v_damped + a_w * dt, -2.5, 2.5)
        # Bias random walk: self.x[6:9] remains constant in prediction

        # Transition matrix Jacobian F
        F = np.eye(9, dtype=float)
        F[:3, 3:6] = np.eye(3) * dt
        F[:3, 6:9] = -0.5 * R * (dt * dt)
        F[3:6, 6:9] = -R * dt

        # Process noise covariance Q
        sa2 = self.accel_noise * self.accel_noise
        sb2 = self.bias_noise * self.bias_noise
        dt2 = dt * dt
        dt3 = dt2 * dt
        dt4 = dt3 * dt

        Q = np.zeros((9, 9), dtype=float)
        Q[:3, :3] = (dt4 / 4.0) * sa2 * np.eye(3)
        Q[:3, 3:6] = (dt3 / 2.0) * sa2 * np.eye(3)
        Q[3:6, :3] = Q[:3, 3:6]
        Q[3:6, 3:6] = dt2 * sa2 * np.eye(3)
        Q[6:9, 6:9] = dt * sb2 * np.eye(3)

        self.P = F @ self.P @ F.T + Q

        # Yaw propagation using IMU orientation
        imu_yaw = yaw_from_quat(q)
        if self.has_yaw_ref:
            self.yaw = wrap_angle(imu_yaw + self.yaw_offset)
        else:
            self.yaw = imu_yaw

        if t is not None:
            self.last_predict_t = t

    def predict_constant_velocity(self, dt):
        """Advance the hardware state when the ground station has no IMU stream."""
        if not self.initialized or dt <= 0:
            return
        dt = min(dt, 0.25)
        eye = np.eye(3)
        transition = np.eye(9)
        transition[:3, 3:6] = dt * eye
        # Continuous acceleration noise keeps the motion model independent of the
        # number of camera and MSP callbacks during this interval.
        process_noise = np.zeros((9, 9))
        process_noise[:3, :3] = dt ** 3 / 3.0 * eye
        process_noise[:3, 3:6] = process_noise[3:6, :3] = dt ** 2 / 2.0 * eye
        process_noise[3:6, 3:6] = dt * eye
        self.x = transition @ self.x
        self.P = transition @ self.P @ transition.T + self.cv_accel_noise ** 2 * process_noise

    def relock(self, p_cam, n=2, t: float = None):
        """Snap the first n position axes to the camera and zero their velocity."""
        p_cam = np.asarray(_unpack_vec3(p_cam), dtype=float)
        indices = [*range(n), *range(3, 3 + n)]
        self.x[:n] = p_cam[:n]
        self.x[3:3 + n] = 0.0
        self.P[indices, :] = 0.0
        self.P[:, indices] = 0.0
        self.P[indices, indices] = [0.01] * n + [0.05] * n
        self._consecutive_outliers = 0
        self.pose_relocks += 1
        if t is not None:
            self.last_update_t = t

    def update_pose(self, p_cam, q_cam=None, t: float = None, use_z=True) -> bool:
        """
        EKF measurement update using camera pose.
        p_cam: (3,) position in world frame (m)
        q_cam: (4,) [x, y, z, w] quaternion orientation from camera (optional)
        use_z: include camera Z in correction. When false, the initial pose must contain an independent Z measurement.
        Returns True if measurement was accepted, False if rejected as outlier.
        """
        p_cam = np.asarray(_unpack_vec3(p_cam), dtype=float)
        if not self.initialized:
            init_yaw = yaw_from_quat(q_cam) if q_cam is not None else 0.0
            self.init_state(p_cam, yaw=init_yaw)
            if t is not None:
                self.last_update_t = t
            return True

        n = 3 if use_z else 2
        y = p_cam[:n] - self.x[:n]
        dist = float(np.linalg.norm(y))

        # Outlier gating:
        # Rejects isolated wild glitches (> outlier_gate_dist, e.g. 1.0 m).
        # If 3 consecutive measurements arrive at a large offset, the filter re-locks / snaps
        # to the camera observation instead of locking it out forever.
        if dist > self.outlier_gate_dist:
            self._consecutive_outliers += 1
            if self._consecutive_outliers >= 3:
                self.relock(p_cam, n, t)
                return True
            return False

        self._consecutive_outliers = 0

        # Measurement model: z = p = H * x
        H = np.zeros((n, 9), dtype=float)
        H[:, :n] = np.eye(n)

        Rc = np.diag([self.cam_noise_xy * self.cam_noise_xy,
                      self.cam_noise_xy * self.cam_noise_xy,
                      self.cam_noise_z * self.cam_noise_z])[:n, :n]

        S = self.P[:n, :n] + Rc
        try:
            S_inv = np.linalg.inv(S)
        except np.linalg.LinAlgError:
            return False

        # Kalman gain for the observed position components.
        K = self.P[:, :n] @ S_inv

        # State update
        self.x += K @ y
        # Clamp estimated accelerometer bias to physically sensible range (-0.4 to +0.4 m/s^2)
        self.x[6:9] = np.clip(self.x[6:9], -0.4, 0.4)

        # Covariance update via Joseph form for numerical stability
        IKH = np.eye(9, dtype=float) - K @ H
        self.P = IKH @ self.P @ IKH.T + K @ Rc @ K.T
        self.P = 0.5 * (self.P + self.P.T)

        # Yaw reference update from camera orientation
        if q_cam is not None:
            cam_yaw = yaw_from_quat(q_cam)
            if not self.has_yaw_ref:
                self.yaw = cam_yaw
                self.yaw_offset = 0.0
                self.has_yaw_ref = True
            else:
                # Slowly pull yaw_offset towards the camera observation to cancel gyro drift
                # while rejecting camera high-frequency angular jitter
                diff = wrap_angle(cam_yaw - self.yaw)
                self.yaw_offset = wrap_angle(self.yaw_offset + 0.10 * diff)
                self.yaw = wrap_angle(self.yaw + 0.10 * diff)

        if t is not None:
            self.last_update_t = t
        return True

    def _update_scalar(self, index, measurement, sigma):
        if not self.initialized or not math.isfinite(measurement):
            return False
        prior = self.P[:, index].copy()
        variance = self.P[index, index] + sigma ** 2
        if variance <= 1e-9:
            return False
        gain = prior / variance
        self.x += gain * (measurement - self.x[index])
        transform = np.eye(9)
        transform[:, index] -= gain
        self.P = transform @ self.P @ transform.T + sigma ** 2 * np.outer(gain, gain)
        self.P = 0.5 * (self.P + self.P.T)
        self.x[6:9] = np.clip(self.x[6:9], -0.4, 0.4)
        return True

    def update_tof(self, height, sigma, gate):
        if not self.initialized or abs(height - self.x[2]) > gate:
            return False
        return self._update_scalar(2, height, sigma)

    def initialize_tof_height(self, height, sigma):
        """Replace camera-only depth when acquiring the first floor range."""
        vertical = [2, 5]
        self.x[vertical] = [height, 0.0]
        self.P[vertical, :] = 0.0
        self.P[:, vertical] = 0.0
        self.P[vertical, vertical] = [sigma ** 2, 0.05]

    def update_baro(self, alt_m: float, vario_m_s: float = None, t: float = None, use_altitude=True) -> bool:
        """
        EKF measurement update using barometer altitude and vario (climb rate).
        alt_m: barometer altitude in meters relative to arming pad.
        vario_m_s: climb rate in m/s (optional).
        """
        if not self.initialized:
            return False

        if not use_altitude:
            # Smoothly track the baro-to-EKF offset so handoff above ToF range is bumpless.
            if math.isfinite(alt_m):
                sample_offset = float(self.x[2] - alt_m)
                if self.baro_ground_offset is None:
                    self.baro_ground_offset = sample_offset
                else:
                    self.baro_ground_offset += 0.05 * (sample_offset - self.baro_ground_offset)
            return vario_m_s is not None and self._update_scalar(5, vario_m_s, self.baro_noise_vz)
        if not math.isfinite(alt_m):
            return False
        if self.baro_ground_offset is None:
            self.baro_ground_offset = max(self.ground_z, float(self.x[2] - alt_m))

        z_meas = float(alt_m + self.baro_ground_offset)

        if vario_m_s is not None and math.isfinite(vario_m_s):
            y = np.array([z_meas - self.x[2], float(vario_m_s) - self.x[5]], dtype=float)
            H = np.zeros((2, 9), dtype=float)
            H[0, 2] = 1.0
            H[1, 5] = 1.0

            Rb = np.diag([self.baro_noise_z * self.baro_noise_z,
                          self.baro_noise_vz * self.baro_noise_vz]).astype(float)
            S = H @ self.P @ H.T + Rb
            try:
                S_inv = np.linalg.inv(S)
            except np.linalg.LinAlgError:
                return False

            K = self.P @ H.T @ S_inv
            self.x += K @ y
            IKH = np.eye(9, dtype=float) - K @ H
            self.P = IKH @ self.P @ IKH.T + K @ Rb @ K.T
        else:
            return self._update_scalar(2, z_meas, self.baro_noise_z)

        self.x[6:9] = np.clip(self.x[6:9], -0.4, 0.4)
        self.P = 0.5 * (self.P + self.P.T)
        return True

    def get_state(self):
        """Returns ((x, y, z), (vx, vy, vz), yaw)."""
        p = (float(self.x[0]), float(self.x[1]), float(self.x[2]))
        v = (float(self.x[3]), float(self.x[4]), float(self.x[5]))
        return p, v, float(self.yaw)

    def get_bias(self):
        """Returns estimated accelerometer bias (bx, by, bz) in m/s^2."""
        return (float(self.x[6]), float(self.x[7]), float(self.x[8]))
