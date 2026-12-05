#!/usr/bin/env python3
"""
VL53L0X Time-of-Flight (ToF) downward rangefinder driver & separate height integrator.

Hardware-facing / simulation-ready (no Gazebo or firmware dependency):
  * Subscribes to /pluto_N/tof (sensor_msgs/LaserScan from VL53L0X model)
    and /pluto_N/imu (sensor_msgs/Imu for roll/pitch tilt compensation).
  * Publishes:
      /pluto_N/tof_range   (sensor_msgs/Range, 0.03..2.00 m VL53L0X spec)
      /pluto_N/tof_height  (std_msgs/Float64, tilt-compensated world Z in m)
  * Optionally publishes a legacy height-corrected pose on /pluto_N/pose.
    The main camera launch fuses range inside the EKF through PoseSource.
"""
import math

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, LaserScan, Range
from std_msgs.msg import Float64


def _stamp_sec(header) -> float:
    return float(header.stamp.sec) + float(header.stamp.nanosec) * 1e-9


def floor_height(range_m, min_range, max_range, orientation, mount_z, min_tilt_cos):
    """Convert a valid slant range along body -Z into base_link height over a flat floor."""
    if not (math.isfinite(range_m) and min_range <= range_m < max_range):
        return None
    norm_sq = sum(q * q for q in orientation)
    if not math.isfinite(norm_sq) or norm_sq < 1e-9:
        return None
    qx, qy, _, _ = orientation
    cosine = 1.0 - 2.0 * (qx * qx + qy * qy) / norm_sq
    if cosine < min_tilt_cos:
        return None
    return (range_m - mount_z) * cosine


class Vl53l0xHeightEstimator:
    """Pure-Python tilt-compensated VL53L0X height estimator and camera-ray merger."""

    def __init__(self,
                 min_range: float = 0.03,
                 max_range: float = 2.00,
                 mount_z: float = -0.020,
                 ground_z: float = 0.0232,
                 min_tilt_cos: float = 0.70,
                 alpha: float = 0.45,
                 max_jump_m: float = 0.35,
                 camera_xyz=(0.0, 0.0, 3.048),
                 marker_height: float = 0.02721):
        self.min_range = float(min_range)
        self.max_range = float(max_range)
        self.mount_z = float(mount_z)
        self.ground_z = float(ground_z)
        self.min_tilt_cos = float(min_tilt_cos)
        self.alpha = float(alpha)
        self.max_jump_m = float(max_jump_m)
        self.camera_xyz = (float(camera_xyz[0]), float(camera_xyz[1]), float(camera_xyz[2]))
        self.marker_height = float(marker_height)

        self.tilt_cos = 1.0
        self.z = None
        self.last_t = None
        self._outliers = 0

    def update_imu(self, q) -> float:
        """Update body-Z vertical cosine R[2,2] from IMU quaternion (x, y, z, w)."""
        if hasattr(q, "w"):
            qx, qy, qz, qw = float(q.x), float(q.y), float(q.z), float(q.w)
        else:
            qx, qy, qz, qw = float(q[0]), float(q[1]), float(q[2]), float(q[3])
        n = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
        if n > 1e-9:
            qx, qy = qx / n, qy / n
        cz = max(0.0, min(1.0, 1.0 - 2.0 * (qx * qx + qy * qy)))
        self.tilt_cos = cz
        return cz

    def update_range(self, range_m: float, t: float = None):
        """Process one VL53L0X sample (m). Returns filtered world Z (m) or None if invalid."""
        if range_m is None or math.isnan(range_m):
            return None

        # Resting on the floor puts the sensor closer than min_range (gpu_lidar outputs +inf or -inf).
        near_floor = (
            (math.isinf(range_m) and range_m < 0.0)
            or (0.0 <= range_m < self.min_range)
            or (math.isinf(range_m) and range_m > 0.0 and (self.z is None or self.z < 0.25))
        )
        if near_floor:
            if self.z is None or self.z < 0.25:
                self.z = self.ground_z
                self.last_t = t
                self._outliers = 0
                return self.z
            return None

        if math.isinf(range_m) or range_m >= self.max_range:
            return None

        if self.tilt_cos < self.min_tilt_cos:
            return None

        # Vertical height of base_link above floor: r * cos(tilt) - mount_z (mount_z is negative).
        z_raw = float(range_m) * self.tilt_cos - self.mount_z
        if self.z is None:
            self.z = z_raw
            self._outliers = 0
        elif abs(z_raw - self.z) > self.max_jump_m:
            self._outliers += 1
            if self._outliers >= 3:
                self.z = z_raw
                self._outliers = 0
            else:
                return None
        else:
            self._outliers = 0
            self.z = self.z + self.alpha * (z_raw - self.z)

        self.last_t = t
        return self.z

    def is_valid(self, now: float = None, timeout: float = 0.5) -> bool:
        if self.z is None:
            return False
        if now is None or self.last_t is None:
            return True
        return (now - self.last_t) <= timeout

    def merge_camera_pose(self, cam_xyz, now: float = None, timeout: float = 0.5, ray_project: bool = True):
        """
        Combine ceiling-camera pose (cx, cy, cz) with VL53L0X height.
        If ray_project is True, intersects the camera ray at ToF height to remove camera depth-scale XY bias.
        """
        cx, cy, cz = float(cam_xyz[0]), float(cam_xyz[1]), float(cam_xyz[2])
        if not self.is_valid(now=now, timeout=timeout):
            return cx, cy, cz

        z_tof = float(self.z)
        if ray_project:
            cam_x, cam_y, cam_z = self.camera_xyz
            dz_cam = cam_z - (cz + self.marker_height)
            if dz_cam > 0.2:
                scale = max(0.2, min(3.0, (cam_z - (z_tof + self.marker_height)) / dz_cam))
                cx = cam_x + (cx - cam_x) * scale
                cy = cam_y + (cy - cam_y) * scale
        return cx, cy, z_tof


class Vl53l0xTofNode(Node):
    """Separate ROS 2 node bridging VL53L0X ToF height into /pluto_N/tof_height and /pluto_N/pose."""

    def __init__(self):
        super().__init__("vl53l0x_tof")
        d = self.declare_parameter
        self.ids = [int(v) for v in d("drones", [1, 2, 3, 4]).value]
        self.min_range = float(d("min_range", 0.03).value)
        self.max_range = float(d("max_range", 2.00).value)
        self.mount_z = float(d("mount_z", -0.020).value)
        self.ground_z = float(d("ground_z", 0.0232).value)
        self.alpha = float(d("alpha", 0.45).value)
        self.tof_timeout = float(d("tof_timeout", 0.5).value)
        self.integrate_camera = bool(d("integrate_camera", False).value)
        self.ray_project_xy = bool(d("ray_project_xy", True).value)
        self.camera_xyz = [float(v) for v in d("camera_xyz", [1.5, 1.5, 3.048]).value]
        self.marker_height = float(d("marker_height", 0.02721).value)

        self.estimators = {}
        self.pub_range = {}
        self.pub_height = {}
        self.pub_pose = {}

        for i in self.ids:
            ns = f"/pluto_{i}"
            self.estimators[i] = Vl53l0xHeightEstimator(
                min_range=self.min_range,
                max_range=self.max_range,
                mount_z=self.mount_z,
                ground_z=self.ground_z,
                alpha=self.alpha,
                camera_xyz=self.camera_xyz,
                marker_height=self.marker_height,
            )
            self.pub_range[i] = self.create_publisher(Range, f"{ns}/tof_range", 10)
            self.pub_height[i] = self.create_publisher(Float64, f"{ns}/tof_height", 10)
            self.create_subscription(Imu, f"{ns}/imu", self._make_imu_cb(i), qos_profile_sensor_data)
            self.create_subscription(LaserScan, f"{ns}/tof", self._make_tof_cb(i), qos_profile_sensor_data)
            if self.integrate_camera:
                self.pub_pose[i] = self.create_publisher(PoseStamped, f"{ns}/pose", 10)
                self.create_subscription(PoseStamped, f"{ns}/camera_pose", self._make_cam_cb(i), 10)

        self.get_logger().info(
            f"VL53L0X ToF height integrator active for drones {self.ids} "
            f"(range {self.min_range:.2f}..{self.max_range:.2f} m, "
            f"integrate_camera={self.integrate_camera}, ray_project_xy={self.ray_project_xy})"
        )

    def _make_imu_cb(self, i: int):
        def cb(m: Imu):
            self.estimators[i].update_imu(m.orientation)
        return cb

    def _make_tof_cb(self, i: int):
        def cb(m: LaserScan):
            if not m.ranges:
                return
            r = float(m.ranges[0])
            t = _stamp_sec(m.header)
            est = self.estimators[i]
            z = est.update_range(r, t=t)

            rng = Range()
            rng.header = m.header
            rng.header.frame_id = f"pluto_{i}/tof_link"
            rng.radiation_type = Range.INFRARED
            rng.field_of_view = 0.4363  # ~25 deg VL53L0X FoV
            rng.min_range = self.min_range
            rng.max_range = self.max_range
            rng.range = r if math.isfinite(r) else (0.0 if r < 0.0 else float("inf"))
            self.pub_range[i].publish(rng)

            if z is not None:
                self.pub_height[i].publish(Float64(data=float(z)))
        return cb

    def _make_cam_cb(self, i: int):
        def cb(m: PoseStamped):
            t = _stamp_sec(m.header)
            p = m.pose.position
            x, y, z = self.estimators[i].merge_camera_pose(
                (p.x, p.y, p.z), now=t, timeout=self.tof_timeout, ray_project=self.ray_project_xy
            )
            out = PoseStamped()
            out.header = m.header
            out.pose.position.x = float(x)
            out.pose.position.y = float(y)
            out.pose.position.z = float(z)
            out.pose.orientation = m.pose.orientation
            self.pub_pose[i].publish(out)
        return cb


def main():
    rclpy.init()
    node = Vl53l0xTofNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
