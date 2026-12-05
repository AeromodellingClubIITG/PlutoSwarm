"""Nonblocking, private sensor and estimate channel for the hardware manager."""
from dataclasses import dataclass
import json
import math
import socket
import subprocess
import sys
import time

from geometry_msgs.msg import PoseStamped
from rclpy.time import Time

from .pose_source import declare_pose_parameters


@dataclass(frozen=True)
class FusionSnapshot:
    sent_ns: int
    camera_stamp_ns: int
    valid: bool
    imu_active: bool
    tof_active: bool
    estimate: tuple
    pose_relocks: int


class FusionProcess:
    def __init__(self, node, *, imu_topic, use_imu, msp_imu, pose_timeout):
        params = declare_pose_parameters(node)
        self.tof_input = params["tof.input"]
        self.tof_timeout = params["tof.timeout_s"]
        params["tof.topic"] = node.resolve_topic_name(params["tof.topic"])
        self.node = node
        self.use_imu = use_imu
        self.msp_imu = msp_imu
        self.timeout_ns = round(pose_timeout * 1e9)
        self.socket = None
        self.process = None
        self.imu_seen_ns = None
        self.latest = None
        self._last_sent_ns = None
        self._worker_gaps = []    # (start, end) monotonic seconds between consecutive worker snapshots
        self.config = {
            "namespace": node.get_namespace(),
            "camera_topic": node.resolve_topic_name("pose"),
            "imu_topic": node.resolve_topic_name(imu_topic),
            "use_imu": use_imu,
            "msp_imu": msp_imu,
            "pose_timeout": pose_timeout,
            "pose_params": params,
            "outputs": {topic: node.resolve_topic_name(topic)
                        for topic in ("filtered_pose", "filtered_odom", "tof_measurement")},
        }

    def start(self):
        control, worker = socket.socketpair(socket.AF_UNIX, socket.SOCK_DGRAM)
        try:
            with worker:
                for channel in (control, worker):
                    channel.setblocking(False)
                    channel.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, 8192)
                fd = worker.fileno()
                self.process = subprocess.Popen(
                    [sys.executable, "-m", "pluto_rc_interface.fusion_worker", str(fd), json.dumps(self.config)],
                    pass_fds=(fd,),
                )
        except BaseException:
            control.close()
            raise
        self.socket = control

    def close(self):
        if self.socket is not None:
            self.socket.close()
            self.socket = None
        if self.process is not None and self.process.poll() is None:
            self.process.terminate()
            try:
                self.process.wait(timeout=1.0)
            except subprocess.TimeoutExpired:
                self.process.kill()
                self.process.wait()

    def refresh(self):
        """Drain available estimates without waiting for the worker."""
        if self.socket is None:
            return
        packet = None
        for _ in range(32):
            try:
                received = self.socket.recv(4096)
            except OSError:
                break
            packet = received
            # The worker sends every 1/30 s. A longer spacing between its own send stamps means the
            # worker process (not this one) stalled.
            sent_ns = int(received[1:received.index(b",")])
            if self._last_sent_ns is not None and sent_ns - self._last_sent_ns >= 250_000_000:
                self._worker_gaps.append((self._last_sent_ns * 1e-9, sent_ns * 1e-9))
                del self._worker_gaps[:-64]
            self._last_sent_ns = sent_ns
        if packet is None:
            return
        sent, camera_stamp, stamp, pos, vel, yaw, quaternion, valid, imu, tof, relocks = json.loads(packet)
        if not 0 <= time.monotonic_ns() - sent < self.timeout_ns:
            return
        if self.latest is not None and sent <= self.latest.sent_ns:
            return
        msg = None
        if pos is not None:
            if not all(map(math.isfinite, (*pos, *vel, yaw, *quaternion))):
                return
            msg = PoseStamped()
            msg.header.frame_id = "world"
            msg.header.stamp = Time(nanoseconds=stamp).to_msg()
            msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = pos
            msg.pose.orientation.x, msg.pose.orientation.y, msg.pose.orientation.z, msg.pose.orientation.w = quaternion
        self.latest = FusionSnapshot(sent, camera_stamp, valid, imu, tof, (pos, vel, yaw, msg), relocks)

    def valid(self):
        snapshot = self.latest
        if snapshot is None:
            return False
        now = self.node.get_clock().now().nanoseconds
        # Both the camera sample and the worker heartbeat must be fresh. IMU freshness is not
        # required: without it the worker's EKF predicts at constant velocity between camera poses.
        return (snapshot.valid and snapshot.estimate[3] is not None
                and 0 <= now - snapshot.camera_stamp_ns < self.timeout_ns
                and 0 <= time.monotonic_ns() - snapshot.sent_ns < self.timeout_ns)

    def drain_worker_gaps(self):
        gaps, self._worker_gaps = self._worker_gaps, []
        return gaps

    def imu_active(self):
        if not self.use_imu:
            return False
        if self.msp_imu:
            return self.imu_seen_ns is not None and time.monotonic_ns() - self.imu_seen_ns < 200_000_000
        snapshot = self.latest
        return (snapshot is not None and snapshot.imu_active
                and time.monotonic_ns() - snapshot.sent_ns < self.timeout_ns)

    def tof_active(self):
        snapshot = self.latest
        return (snapshot is not None and snapshot.tof_active
                and time.monotonic_ns() - snapshot.sent_ns < self.tof_timeout * 1e9)

    @property
    def pose_relocks(self):
        return self.latest.pose_relocks if self.latest is not None else 0

    def get(self):
        snapshot = self.latest
        return snapshot.estimate if snapshot is not None else (None, (0.0, 0.0, 0.0), 0.0, None)

    def _send(self, *sample):
        if self.socket is not None:
            try:
                self.socket.send(json.dumps(sample).encode())
            except OSError:
                # A full receive buffer or a stopped worker must never stall control.
                pass

    def update_imu(self, msg):
        self.imu_seen_ns = time.monotonic_ns()
        stamp = msg.header.stamp
        q, a = msg.orientation, msg.linear_acceleration
        self._send("imu", stamp.sec * 1_000_000_000 + stamp.nanosec,
                   (q.x, q.y, q.z, q.w), (a.x, a.y, a.z), bool(msg.orientation_covariance[0] != -1.0))

    def update_msp_tof(self, range_mm, tilt_cosine, firmware_altitude, stamp):
        self._send("tof", stamp.sec * 1_000_000_000 + stamp.nanosec, range_mm, tilt_cosine, firmware_altitude)

    def update_firmware_altitude(self, altitude, vario, stamp):
        self._send("firmware", round(stamp * 1e9), altitude, vario)

    def update_baro(self, altitude, vario):
        self._send("baro", self.node.get_clock().now().nanoseconds, altitude, vario)
