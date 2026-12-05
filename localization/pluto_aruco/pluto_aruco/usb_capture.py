"""Publish a calibrated-size RunCam feed from a local or Windows USB device."""
import contextlib
from pathlib import Path
import struct
import subprocess
import sys
import threading
import time

import cv2


FRAME_SIZE = (1280, 720)  # runcam_intrinsics_v3.npz
WINDOWS_APIS = {"msmf": cv2.CAP_MSMF, "dshow": cv2.CAP_DSHOW}


def capture_jpeg(device, backend):
    source = int(device) if device.isdecimal() else device
    capture = cv2.VideoCapture(source, backend)
    try:
        if not capture.isOpened():
            raise RuntimeError(f"Cannot open camera {device}. Check its index and close any other camera preview.")
        capture.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
        capture.set(cv2.CAP_PROP_FRAME_WIDTH, FRAME_SIZE[0])
        capture.set(cv2.CAP_PROP_FRAME_HEIGHT, FRAME_SIZE[1])
        capture.set(cv2.CAP_PROP_FPS, 30)
        capture.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        last_frame = time.monotonic()
        while True:
            ok, frame = capture.read()
            if not ok:
                if time.monotonic() - last_frame > 3.0:
                    raise RuntimeError(f"Camera {device} stopped delivering frames.")
                time.sleep(0.03)
                continue
            last_frame = time.monotonic()
            if frame.shape[1::-1] != FRAME_SIZE:
                raise RuntimeError(f"Expected a 1280x720 feed for the RunCam calibration, got {frame.shape[1::-1]}.")
            ok, jpeg = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, 80])
            if ok:
                yield jpeg.tobytes()
    finally:
        capture.release()


def main():
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import CompressedImage

    rclpy.init()
    node = Node("runcam_usb")
    source = node.declare_parameter("camera_device", "0").value
    backend = node.declare_parameter("camera_backend", "v4l2").value
    windows_api = node.declare_parameter("windows_api", "msmf").value
    python = node.declare_parameter("windows_python", "/mnt/c/Windows/py.exe").value
    pub = node.create_publisher(CompressedImage, "/ceiling_camera/image/compressed", qos_profile_sensor_data)
    stop = threading.Event()
    lock = threading.Lock()
    latest = None
    failure = None
    process = None
    opening = time.monotonic()
    first_frame = False
    published = 0
    last_report = opening

    def windows_frames():
        nonlocal process
        script = subprocess.check_output(["wslpath", "-w", str(Path(__file__).resolve())], text=True).strip()
        launcher = [python, "-3"] if Path(python).name.lower() == "py.exe" else [python]
        process = subprocess.Popen([*launcher, script, source, windows_api], stdout=subprocess.PIPE, cwd="/mnt/c")
        with process.stdout as stream:
            while not stop.is_set():
                header = stream.read(4)
                if len(header) != 4:
                    raise RuntimeError("Windows camera reader exited. Check the camera index and Windows OpenCV.")
                size, = struct.unpack("<I", header)
                if not 0 < size <= 4_000_000:
                    raise RuntimeError("Invalid Windows camera frame size.")
                frame = stream.read(size)
                if len(frame) != size:
                    raise RuntimeError("Windows camera feed ended mid-frame.")
                yield frame

    def read():
        nonlocal latest, failure
        try:
            frames = windows_frames() if backend == "windows" else capture_jpeg(source, cv2.CAP_V4L2)
            with contextlib.closing(frames):
                for frame in frames:
                    if stop.is_set():
                        break
                    stamp = node.get_clock().now().to_msg()
                    with lock:
                        latest = (stamp, frame)
        except (RuntimeError, OSError, subprocess.SubprocessError) as error:
            failure = str(error)

    def publish_latest():
        nonlocal first_frame, latest, published, last_report
        if failure is not None:
            raise RuntimeError(failure)
        with lock:
            sample, latest = latest, None
        if sample is not None:
            if not first_frame:
                node.get_logger().info(f"Received first 1280x720 frame from {backend} camera {source}")
                first_frame = True
                last_report = time.monotonic()
            msg = CompressedImage()
            msg.header.stamp, msg.data = sample
            msg.header.frame_id = "ceiling_camera_optical"
            msg.format = "jpeg"
            pub.publish(msg)
            published += 1
        elif not first_frame and time.monotonic() - opening > 5.0:
            node.get_logger().warn(f"Still waiting for a frame from {backend} camera {source}",
                                   throttle_duration_sec=5.0)
        now = time.monotonic()
        if first_frame and now - last_report >= 5.0:
            node.get_logger().info(f"USB frames published: {published / (now - last_report):.1f} fps")
            last_report, published = now, 0

    try:
        if backend not in ("windows", "v4l2"):
            raise ValueError("camera_backend must be windows or v4l2")
        if backend == "windows" and windows_api not in WINDOWS_APIS:
            raise ValueError("windows_api must be msmf or dshow")
        reader = threading.Thread(target=read, daemon=True)
        source_api = windows_api if backend == "windows" else backend
        node.get_logger().info(f"Opening camera {source} using {source_api}")
        reader.start()
        node.create_timer(1.0 / 60.0, publish_latest)
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        stop.set()
        if process is not None and process.poll() is None:
            process.terminate()
            try:
                process.wait(timeout=2)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait()
        if "reader" in locals():
            reader.join(timeout=1.0)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    # This branch runs under Windows Python, which only needs OpenCV.
    cv2.setNumThreads(1)
    for jpeg in capture_jpeg(sys.argv[1], WINDOWS_APIS[sys.argv[2]]):
        sys.stdout.buffer.write(struct.pack("<I", len(jpeg)) + jpeg)
        sys.stdout.buffer.flush()
