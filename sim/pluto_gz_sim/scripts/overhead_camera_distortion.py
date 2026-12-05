#!/usr/bin/env python3
"""
Simulated overhead camera, lens-distortion stage (SIMULATION ONLY).

Why this exists: Gazebo Harmonic's camera sensor ignores the SDF <distortion> element in this setup (verified
2026-11-24: identical images with k1 = 0 and k1 = -0.0919). The real RunCam has visible barrel distortion, so
Gazebo renders an undistorted pinhole image (slightly larger than the output, same focal length) and this node
warps it with the OpenCV plumb_bob model, so the published image matches what the real camera would see.

Input : ROS 2     /<topic>/pinhole/image (sensor_msgs/Image, rgb8), bridged from Gazebo
Output: ROS 2     /<topic>/image, /<topic>/image/compressed and /<topic>/camera_info
Stamps are the Gazebo render stamps (sim time); no latency is added.

An optional calibration_file supplies output size, intrinsics and all distortion coefficients.
"""
import cv2
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.impl.implementation_singleton import rclpy_implementation
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, CompressedImage, Image


class OverheadCameraDistortion(Node):
    def __init__(self):
        super().__init__("overhead_camera_distortion")
        p = {k: self.declare_parameter(k, v).value for k, v in dict(
            width=1920, height=1080, src_width=2304, src_height=1296, fx=999.3, k1=0.0, k2=0.0,
            topic="overhead_camera", frame_id="overhead_camera_optical", calibration_file="").items()}
        self.w, self.h = int(p["width"]), int(p["height"])
        sw, sh, f = int(p["src_width"]), int(p["src_height"]), float(p["fx"])
        self.frame_id = p["frame_id"]
        K = np.array([[f, 0, self.w / 2.0], [0, f, self.h / 2.0], [0, 0, 1]])
        D = np.array([float(p["k1"]), float(p["k2"]), 0.0, 0.0, 0.0])
        if p["calibration_file"]:
            with np.load(p["calibration_file"]) as calibration:
                self.w, self.h = map(int, calibration["size"])
                K = calibration["matrix"].reshape(3, 3)
                D = calibration["distortion"].ravel()
            f = float(K[0, 0])
        # The Gazebo pinhole render has square pixels and is centred in the larger image.
        self.src_size = (sw, sh)
        Ks = np.array([[f, 0, sw / 2.0], [0, f, sh / 2.0], [0, 0, 1]])
        # for every output (distorted) pixel: where it comes from in the rendered pinhole image
        u, v = np.meshgrid(np.arange(self.w, dtype=np.float64), np.arange(self.h, dtype=np.float64))
        pts = np.stack([u.ravel(), v.ravel()], 1).reshape(-1, 1, 2)
        # undistortPointsIter: converged iteration (plain undistortPoints stops after 5 iterations); OpenCV 4.6 API
        src = cv2.undistortPointsIter(pts, K, D, np.eye(3), Ks,
                                      (cv2.TERM_CRITERIA_COUNT | cv2.TERM_CRITERIA_EPS, 50, 1e-9)).reshape(self.h, self.w, 2)
        outside = ((src[..., 0] < 0) | (src[..., 0] > sw - 1) | (src[..., 1] < 0) | (src[..., 1] > sh - 1)).sum()
        if outside:
            self.get_logger().warn(f"{outside} output pixels map outside the rendered image (black); "
                                   "increase src_width/src_height")
        self.mx, self.my = cv2.convertMaps(src[..., 0].astype(np.float32), src[..., 1].astype(np.float32),
                                           cv2.CV_16SC2)
        projection = np.column_stack((K, np.zeros(3)))
        self.info = CameraInfo(width=self.w, height=self.h, distortion_model="plumb_bob", d=D.tolist(),
                               k=K.ravel().tolist(), r=[1.0, 0, 0, 0, 1.0, 0, 0, 0, 1.0],
                               p=projection.ravel().tolist())
        self.info.header.frame_id = self.frame_id
        topic = p["topic"]
        self.pub = self.create_publisher(Image, f"/{topic}/image", 2)
        self.pub_compressed = self.create_publisher(CompressedImage, f"/{topic}/image/compressed", 2)
        self.pub_info = self.create_publisher(CameraInfo, f"/{topic}/camera_info", 2)
        self.create_subscription(Image, f"/{topic}/pinhole/image", self.on_image, qos_profile_sensor_data)
        self.get_logger().info(f"plumb_bob D={D.tolist()}: {sw}x{sh} pinhole -> {self.w}x{self.h} /{topic}/image")

    def on_image(self, m):
        if not self.context.ok():
            return
        try:
            self._publish_image(m)
        except (rclpy_implementation.InvalidHandle, rclpy_implementation.RCLError):
            # A ROS shutdown can invalidate publishers during an in-flight callback.
            if self.context.ok():
                raise

    def _publish_image(self, m):
        width, height = self.src_size
        data = m.data
        if (m.width, m.height) != self.src_size or m.encoding != "rgb8" or len(data) != width * height * 3:
            self.get_logger().error("Pinhole image size or RGB format differs from the distortion configuration",
                                    throttle_duration_sec=5.0)
            return
        self.info.header.stamp = m.header.stamp
        self.pub_info.publish(self.info)
        raw = self.pub.get_subscription_count()
        compressed = self.pub_compressed.get_subscription_count()
        if not (raw or compressed):
            return
        src = np.frombuffer(data, np.uint8).reshape(height, width, 3)
        out = cv2.remap(src, self.mx, self.my, cv2.INTER_LINEAR, borderMode=cv2.BORDER_CONSTANT)
        if raw:
            msg = Image(header=self.info.header, height=self.h, width=self.w, encoding="rgb8",
                        is_bigendian=0, step=self.w * 3)
            msg.data = out.tobytes()
            self.pub.publish(msg)
        if compressed:
            ok, jpeg = cv2.imencode(".jpg", cv2.cvtColor(out, cv2.COLOR_RGB2BGR))
            if ok:
                msg = CompressedImage(header=self.info.header, format="jpeg")
                msg.data = jpeg.tobytes()
                self.pub_compressed.publish(msg)


def main():
    rclpy.init()
    node = OverheadCameraDistortion()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        try:
            rclpy.try_shutdown()
        except rclpy_implementation.RCLError:
            if node.context.ok():
                raise
        finally:
            node.destroy_node()


if __name__ == "__main__":
    main()
