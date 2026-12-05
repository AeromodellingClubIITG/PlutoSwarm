#!/usr/bin/env python3
"""
Ceiling-camera ArUco pose estimator (simulation and hardware).

Subscribes:  <image_topic> (sensor_msgs/Image), or <image_topic>/compressed (sensor_msgs/CompressedImage,
             JPEG, like the real C920's MJPEG stream) with transport:=compressed; <camera_info_topic>
Publishes:   /pluto_N/camera_pose (geometry_msgs/PoseStamped, frame "world", stamp = image stamp)
               base_link pose of drone N estimated from marker id N (marker_ids parameter)
             /ceiling_camera/aruco_frames (std_msgs/String, JSON per processed frame: stamp, ids, proc_ms)
Optional:    an OpenCV window with the live feed + detections (show_window:=true).

It does NOT publish /pluto_N/pose by default: the controllers keep their current pose source until the
camera source is validated (set pose_topic_suffix:=pose to make this node the pose source; then do not
also run gt_pose_source for those drones).
"""
import json
import math
import os
import time

import cv2
import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from cv_bridge import CvBridge
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, CompressedImage, Image
from std_msgs.msg import Bool, Int32MultiArray, String

from pluto_aruco import aruco_core as ac


class ArucoPoseEstimator(Node):
    def __init__(self):
        super().__init__("aruco_pose_estimator")
        d = self.declare_parameter
        self.image_topic = d("image_topic", "/ceiling_camera/image").value
        self.info_topic = d("camera_info_topic", "/ceiling_camera/camera_info").value
        self.require_camera_info = d("require_camera_info", False).value
        self.camera_info_received = False
        self.dict_name = d("dictionary", "DICT_4X4_50").value
        self.marker_size = float(d("marker_size", 0.05).value)
        self.marker_height = float(d("marker_height", 0.02721).value)
        self.marker_yaw = float(d("marker_yaw", 0.0).value)
        # ROS 2 may return None for an empty array in a parameter file.
        self.marker_ids = [int(v) for v in (d("marker_ids", [1, 2, 3, 4]).value or [])]
        self.auto_discover = bool(d("auto_discover_markers", True).value)
        bounds = list(d("boundary_bounds", Parameter.Type.DOUBLE_ARRAY).value or [])
        if bounds and len(bounds) != 4:
            raise ValueError("boundary_bounds must be [xmin, xmax, ymin, ymax] or empty")
        self.boundary_bounds = bounds
        self.cam_xyz = [float(v) for v in d("camera_xyz", [0.0, 0.0, 3.048]).value]
        self.cam_rpy = [float(v) for v in d("camera_rpy", [0.0, math.pi / 2, 0.0]).value]
        self.suffix = d("pose_topic_suffix", "camera_pose").value
        self.show_window = bool(d("show_window", False).value)
        self.window_scale = float(d("window_scale", 0.5).value)
        self.preview_period = 1.0 / max(1.0, float(d("preview_fps", 10.0).value))
        self._last_preview = -math.inf
        opencv_threads = int(d("opencv_threads", 0).value)
        if opencv_threads > 0:
            cv2.setNumThreads(opencv_threads)
        self.save_frame = d("save_frame_path", "").value      # write the latest annotated frame (debug)
        self.save_every = max(1, int(d("save_every_n", 15).value))
        self._frame_no = 0
        self.min_dist_rate = float(d("min_marker_distance_rate", 0.01).value)
        self.min_perimeter_rate = float(d("min_marker_perimeter_rate", 0.002).value)
        self.transport = d("transport", "compressed").value

        # Floor-locking and Optical Flow parameters from runcam_shits
        self.use_floor_lock = bool(d("use_floor_lock", False).value)
        self.floor_ids = [int(v) for v in d("floor_marker_ids", [6, 5, 7, 10]).value]
        self.floor_world = np.asarray(
            d("floor_marker_xyz", ac.FLOOR_WORLD_ARENA.ravel().tolist()).value, dtype=float
        ).reshape(-1, 3)
        if self.use_floor_lock and (len(self.floor_world) != len(self.floor_ids) or not np.isfinite(self.floor_world).all()):
            raise ValueError("floor_marker_xyz must contain one finite XYZ triple per floor marker ID")
        if self.use_floor_lock and set(self.floor_ids) & set(self.marker_ids):
            raise ValueError("Floor and drone marker IDs must be distinct")
        self.corner_noise = float(d("corner_noise_px", 0.0).value)
        self.noise_rng = np.random.default_rng(int(d("noise_seed", 0).value))
        self.floor_samples_required = max(1, int(d("floor_samples_required", 10).value))
        self.use_optical_flow = bool(d("use_optical_flow", True).value)
        self.clahe_enhance = bool(d("clahe_enhance", True).value)
        self.clahe_interval = max(1, int(d("clahe_recovery_interval", 1).value))
        calib_file = d("calibration_file", "").value
        self.explicit_calib = bool(calib_file)
        if not calib_file:
            # Default to bundled calibrated RunCam intrinsics
            pkg_share = get_package_share_directory("pluto_aruco")
            default_calib = os.path.join(pkg_share, "config", "runcam_intrinsics_v3.npz")
            if os.path.exists(default_calib):
                calib_file = default_calib

        self.floor_locked = False
        self.R_wc = None
        self.t_wc = None
        self.floor_samples = []
        self._tracks = {}       # marker_id -> (corners, last_seen_s)
        self._prev_gray = None
        self._clahe = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(8, 8))

        # Ground calibration of the marker edge erosion
        self.calib_frames = int(d("ground_calibration_frames", 0).value)
        self.ground_base_z = float(d("ground_base_z", 0.0232).value)
        self.range_scale = float(d("range_scale", 1.0).value)
        self.dilation_px = float(d("corner_dilation_px", 0.0).value)
        self.pose_model = d("pose_model", "level").value
        self.z_alpha = float(d("z_filter_alpha", 0.35).value)
        self._zf = {}                                   # marker id -> (stamp, filtered z)
        self._calib = []
        self._calib_n = 0

        self.dictionary, self.params = ac.make_detector(self.dict_name, self.min_dist_rate, self.min_perimeter_rate)
        self.bridge = CvBridge()
        self.cam = None

        if calib_file and os.path.exists(calib_file):
            try:
                data = np.load(calib_file)
                K = np.array(data["matrix"]).reshape(3, 3)
                D = np.array(data["distortion"]).ravel()
                self.cam = ac.CeilingCamera(self.cam_xyz, self.cam_rpy, K, D)
                self.get_logger().info(f"Loaded RunCam intrinsics from {calib_file}: fx={K[0,0]:.1f}, fy={K[1,1]:.1f}, D={list(D)}")
            except Exception as e:
                self.get_logger().warn(f"Failed to load calibration {calib_file}: {e}")

        self.pubs = {i: self.create_publisher(PoseStamped, f"/pluto_{i}/{self.suffix}", 10) for i in self.marker_ids}
        self.discovered_ids = set(self.marker_ids)
        self._last_published_ids = None
        self.detected_drones_pub = self.create_publisher(
            Int32MultiArray, "/ceiling_camera/detected_drones",
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        self.floor_lock_pub = self.create_publisher(
            Bool, "/ceiling_camera/floor_locked",
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        self.floor_lock_pub.publish(Bool(data=not self.use_floor_lock))
        self.frames_pub = self.create_publisher(String, "/ceiling_camera/aruco_frames", 10)
        self.create_subscription(CameraInfo, self.info_topic, self._on_info, 10)
        image_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        if self.transport == "compressed":
            self.create_subscription(CompressedImage, self.image_topic + "/compressed", self._on_compressed,
                                     image_qos)
        else:
            self.create_subscription(Image, self.image_topic, self._on_image, image_qos)
        self._n = 0
        self._t_last = time.time()
        self._fps = 0.0
        self.get_logger().info(
            f"ArUco {self.dict_name}, marker {self.marker_size*100:.1f} cm, ids {self.marker_ids} -> "
            f"/pluto_N/{self.suffix}; floor_locking={self.use_floor_lock}; optical_flow={self.use_optical_flow}")

    def _on_info(self, m: CameraInfo):
        K = np.array(m.k).reshape(3, 3)
        D = np.array(m.d) if len(m.d) else None
        if self.cam is None:
            self.cam = ac.CeilingCamera(self.cam_xyz, self.cam_rpy, K, D)
            self.get_logger().info(f"camera_info {m.width}x{m.height}, fx={K[0,0]:.1f} fy={K[1,1]:.1f} "
                                   f"cx={K[0,2]:.1f} cy={K[1,2]:.1f}, D={list(m.d)}")
        elif not self.explicit_calib:
            self.cam.K = K
            self.cam.D = D if D is not None else np.zeros(5)
        self.camera_info_received = True

    def _on_compressed(self, m: CompressedImage):
        if self.cam is None:
            return
        t0 = time.time()
        buf = np.frombuffer(m.data, np.uint8)
        gray = cv2.imdecode(buf, cv2.IMREAD_GRAYSCALE)
        if gray is not None:
            self._process(m.header, gray, gray, "mono8", t0)

    def _on_image(self, m: Image):
        if self.cam is None:
            return
        t0 = time.time()
        img = self.bridge.imgmsg_to_cv2(m, desired_encoding="passthrough")
        gray = img if img.ndim == 2 else cv2.cvtColor(img, cv2.COLOR_RGB2GRAY if m.encoding == "rgb8" else cv2.COLOR_BGR2GRAY)
        self._process(m.header, img, gray, m.encoding, t0)

    def _process(self, header, img, gray, encoding, t0):
        if self.require_camera_info and not self.camera_info_received:
            return
        t_img = header.stamp.sec + header.stamp.nanosec * 1e-9
        det = ac.detect(gray, self.dictionary, self.params)

        # Recovery pass with CLAHE & unsharp masking when floor markers or target drones are missing
        needs_floor_recovery = self.use_floor_lock and not self.floor_locked and not all(i in det for i in self.floor_ids)
        expected_ids = self.discovered_ids if self.auto_discover else self.marker_ids
        missing_drones = (not expected_ids) or any(i not in det for i in expected_ids)
        if (self.clahe_enhance and self._frame_no % self.clahe_interval == 0
                and (needs_floor_recovery or missing_drones)):
            boosted = ac.enhance_image(gray, self._clahe)
            extra = ac.detect(boosted, self.dictionary, self.params)
            for mid, corners in extra.items():
                if mid not in det:
                    det[mid] = corners

        # Optical flow tracking (runcam_shits) for drones temporarily missed by ArUco detection
        if self.use_optical_flow and self._prev_gray is not None:
            tracked = ac.track_missing(self._prev_gray, gray, self._tracks, det, t_img, max_age=0.25)
            for mid, (corners, _) in tracked.items():
                if mid not in det:
                    det[mid] = corners

        if self.use_optical_flow:
            for mid, corners in det.items():
                self._tracks[mid] = (corners, t_img)
            self._prev_gray = gray.copy()

        # Floor-locking mechanism from runcam_shits arena_pose
        if self.use_floor_lock and not self.floor_locked:
            centers = ac.floor_centers(det, self.cam.K, self.cam.D, self.floor_ids)
            if centers is not None:
                self.floor_samples.append(centers)
                if len(self.floor_samples) >= self.floor_samples_required:
                    try:
                        self.R_wc, self.t_wc, rms = ac.lock_floor(
                            self.floor_samples, self.floor_world, self.cam.K, self.cam_xyz[2]
                        )
                        self.floor_locked = True
                        self.floor_lock_pub.publish(Bool(data=True))
                        self.cam.t_world_link = self.t_wc
                        self.cam.R_world_optical = self.R_wc
                        self.get_logger().info(
                            f"[Floor Lock] Locked arena coordinate frame! Camera XYZ: {self.t_wc.round(3)} m | RMS: {rms:.2f} px")
                    except Exception as e:
                        self.get_logger().warn(f"[Floor Lock] Lock attempt rejected: {e}")
                    self.floor_samples.clear()

        # Keep reporting and drawing the detected markers while the floor is unlocked.
        pose_markers = det if self.floor_locked or not self.use_floor_lock else {}
        floor_set = set(self.floor_ids) if self.use_floor_lock else set()
        results = {}
        for mid, corners in pose_markers.items():
            if mid in floor_set:
                continue
            if mid not in self.pubs:
                if not self.auto_discover:
                    continue
            if self._calib_n < self.calib_frames:
                res = self._solve(corners, 0.0)
                if res is not None:
                    k = self.cam.ground_range_scale(res[2], self.ground_base_z + self.marker_height)
                    w = ac.marker_side_px(corners)
                    self._calib.append((mid, w * (1.0 / k - 1.0)))      # delta = true side - measured side
                continue

            # Compute 3D pose in world frame
            pos, R = None, None
            if self.floor_locked:
                self.cam.t_world_link = self.t_wc
                self.cam.R_world_optical = self.R_wc

            if self.corner_noise > 0.0:
                corners = corners + self.noise_rng.normal(0.0, self.corner_noise, corners.shape)
            res = self._solve(corners, self.dilation_px)
            if res is not None:
                pos, R, _ = res

            if pos is None or R is None:
                continue

            if self.boundary_bounds:
                xmin, xmax, ymin, ymax = self.boundary_bounds
                if not (xmin <= pos[0] <= xmax and ymin <= pos[1] <= ymax):
                    continue

            if mid not in self.pubs:
                self.pubs[mid] = self.create_publisher(PoseStamped, f"/pluto_{mid}/{self.suffix}", 10)
                self.discovered_ids.add(mid)
                self.get_logger().info(f"Discovered drone ArUco ID {mid} at ({pos[0]:.2f}, {pos[1]:.2f}, {pos[2]:.2f}) -> /pluto_{mid}/{self.suffix}")

            prev = self._zf.get(mid)
            if self.z_alpha < 1.0 and prev is not None and 0.0 < t_img - prev[0] < 0.3:
                pos = pos.copy()
                pos[2] = prev[1] + self.z_alpha * (pos[2] - prev[1])
            self._zf[mid] = (t_img, float(pos[2]))
            results[mid] = (pos, R, corners)

            p = PoseStamped()
            p.header.stamp = header.stamp
            p.header.frame_id = "world"
            p.pose.position.x, p.pose.position.y, p.pose.position.z = (float(v) for v in pos)
            qx, qy, qz, qw = ac.quat_from_rot(R)
            p.pose.orientation.x, p.pose.orientation.y, p.pose.orientation.z, p.pose.orientation.w = qx, qy, qz, qw
            self.pubs[mid].publish(p)

        active_ids = sorted(self.discovered_ids)
        if active_ids != self._last_published_ids:
            self.detected_drones_pub.publish(Int32MultiArray(data=active_ids))
            self._last_published_ids = active_ids

        if self._calib_n < self.calib_frames and pose_markers:
            self._calib_n += 1
            if self._calib_n == self.calib_frames:
                self._finish_calibration()
        proc_ms = (time.time() - t0) * 1000.0
        self._n += 1
        now = time.time()
        if now - self._t_last >= 1.0:
            self._fps = self._n / (now - self._t_last)
            self._n, self._t_last = 0, now
        self.frames_pub.publish(String(data=json.dumps({
            "stamp": t_img, "ids": sorted(results), "all_ids": sorted(det),
            "proc_ms": round(proc_ms, 2), "processing_fps": round(self._fps, 1),
            "floor_locked": self.floor_locked})))
        self._frame_no += 1
        do_save = bool(self.save_frame) and self._frame_no % self.save_every == 0
        preview_now = time.monotonic()
        do_show = self.show_window and preview_now - self._last_preview >= self.preview_period
        if do_show or do_save:
            self._draw(img, encoding, results, det, proc_ms, do_save, do_show)
            if do_show:
                self._last_preview = preview_now

    def _solve(self, corners, dilation_px):
        if self.pose_model == "level":
            return self.cam.body_pose_world_level(corners, self.marker_size, self.marker_height, self.marker_yaw,
                                                  dilation_px)
        return self.cam.body_pose_world(corners, self.marker_size, self.marker_height, self.marker_yaw,
                                        self.range_scale, dilation_px)

    def _finish_calibration(self):
        if not self._calib:
            self.get_logger().warn("ground calibration: no markers seen; corner_dilation_px stays "
                                   f"{self.dilation_px:.2f}")
            return
        ds = np.array([v for _, v in self._calib])
        per_id = {i: float(np.median([v for j, v in self._calib if j == i])) for i in sorted({j for j, _ in self._calib})}
        delta = float(np.median(ds))
        if not -1.0 <= delta <= 6.0:
            self.get_logger().error(f"ground calibration: edge erosion {delta:.2f} px implausible (drones not on the "
                                    f"floor?); corner_dilation_px stays {self.dilation_px:.2f}")
            return
        self.dilation_px = delta
        self.get_logger().info(f"ground calibration: corner_dilation_px {delta:.2f} from {len(ds)} samples "
                               f"(spread p10-p90 {np.percentile(ds, 10):.2f}..{np.percentile(ds, 90):.2f}), per marker "
                               + ", ".join(f"{i}: {v:.2f}" for i, v in per_id.items())
                               + f" (markers not seen during calibration: "
                               f"{sorted(set(self.marker_ids) - set(per_id)) or 'none'})")

    def _draw(self, img, encoding, results, det, proc_ms, save, show):
        if img.ndim == 2:
            vis = cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)
        elif encoding == "rgb8":
            vis = cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
        else:
            vis = img.copy()
        if det:
            ids = np.array(sorted(det)).reshape(-1, 1)
            cv2.aruco.drawDetectedMarkers(vis, [det[i].reshape(1, 4, 2) for i in ids.ravel()], ids)
        for mid, (pos, R, corners) in results.items():
            c = corners.mean(axis=0)
            txt = f"pluto_{mid}: x={pos[0]:+.3f} y={pos[1]:+.3f} z={pos[2]:+.3f} yaw={math.degrees(ac.yaw_of(R)):+.0f}"
            org = (int(c[0]) + 40, int(c[1]))
            cv2.putText(vis, txt, org, cv2.FONT_HERSHEY_SIMPLEX, 0.9, (0, 0, 0), 5, cv2.LINE_AA)
            cv2.putText(vis, txt, org, cv2.FONT_HERSHEY_SIMPLEX, 0.9, (0, 200, 255), 2, cv2.LINE_AA)
        fl_status = "LOCKED" if self.floor_locked or not self.use_floor_lock else (
            f"missing {sorted(set(self.floor_ids) - set(det))}" if not all(i in det for i in self.floor_ids)
            else f"LOCKING ({len(self.floor_samples)}/{self.floor_samples_required})"
        )
        hud = (f"RunCam {vis.shape[1]}x{vis.shape[0]} {self.transport} | Floor: {fl_status} | "
               f"{self._fps:4.1f} fps | {proc_ms:4.1f} ms | targets {sorted(results)} of {self.marker_ids}")
        cv2.rectangle(vis, (0, 0), (vis.shape[1], 50), (0, 0, 0), -1)
        cv2.putText(vis, hud, (15, 35), cv2.FONT_HERSHEY_SIMPLEX, 0.85, (255, 255, 255), 2, cv2.LINE_AA)
        if self.save_frame and save:
            cv2.imwrite(self.save_frame, vis)
        if show:
            if self.window_scale != 1.0:
                vis = cv2.resize(vis, None, fx=self.window_scale, fy=self.window_scale, interpolation=cv2.INTER_AREA)
            cv2.imshow("Ceiling camera (RunCam) - ArUco", vis)
            cv2.waitKey(1)


def main():
    rclpy.init()
    n = ArucoPoseEstimator()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        cv2.destroyAllWindows()
        n.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
