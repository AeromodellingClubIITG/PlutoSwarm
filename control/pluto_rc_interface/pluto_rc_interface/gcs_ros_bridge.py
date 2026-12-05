"""Background ROS 2 bridge for the Pluto GCS PyQt5 interface."""

from __future__ import annotations

import json
import math
import threading
import time
from collections import deque
from typing import Dict, List, Optional, Sequence

from PyQt5.QtCore import QObject, pyqtSignal
from PyQt5.QtGui import QImage

from .mission_recording import MissionRecording

try:
    import cv2
    import numpy as np
except ImportError:
    cv2 = None
    np = None

try:
    import rclpy
    from geometry_msgs.msg import PoseStamped
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import CompressedImage, Image
    from std_msgs.msg import Bool, Int32MultiArray, String
    from std_srvs.srv import Trigger
    from pluto_interfaces.msg import DroneState, PositionTarget, SwarmSafety

    ROS_AVAILABLE = True
except ImportError:
    ROS_AVAILABLE = False

MISSION_ACTIONS = ("start", "land", "disarm")
DRONE_ACTIONS = ("land", "disarm")
SERVICE_TIMEOUT_S = 5.0      # a call without a response by then is reported as failed
LINK_WINDOW_S = 5.0          # lost-reply / skipped-poll counts are shown over this window
UI_REFRESH_S = 0.1           # telemetry snapshot rate to the GUI (10 Hz is plenty for a table and a map)


def _quat_to_yaw(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class _ImageStreamHelper:
    """Decodes compressed/raw ROS image messages for display.

    Incoming frames are always counted for the FPS badge, but only decoded while the stream is enabled
    (its view is visible) and at most `max_fps` times per second, so a hidden or fast camera costs no
    decode/convert work on the ROS thread.
    """

    def __init__(self, signal, max_fps: float = 15.0):
        self._signal = signal
        self.enabled = True
        self.max_fps = max_fps
        self._last_rx = 0.0
        self._last_decode = 0.0
        self._fps_ema = 0.0
        self._last_compressed_ts = 0.0

    def _note_rx(self) -> bool:
        """Update the receive-rate estimate; True if this frame should be decoded."""
        now = time.monotonic()
        if self._last_rx > 0.0:
            inst = 1.0 / max(now - self._last_rx, 1e-3)
            self._fps_ema = inst if self._fps_ema == 0.0 else (0.85 * self._fps_ema + 0.15 * inst)
        self._last_rx = now
        if not self.enabled or cv2 is None or np is None:
            return False
        if self.max_fps > 0 and now - self._last_decode < 1.0 / self.max_fps:
            return False
        self._last_decode = now
        return True

    def _emit_bgr(self, bgr) -> None:
        if bgr is None:
            return
        rgb = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
        h, w, ch = rgb.shape
        qimg = QImage(rgb.data, w, h, ch * w, QImage.Format_RGB888).copy()
        self._signal.emit(qimg, self._fps_ema)

    def on_compressed(self, msg: "CompressedImage") -> None:
        self._last_compressed_ts = time.monotonic()
        if not self._note_rx():
            return
        arr = np.frombuffer(msg.data, dtype=np.uint8)
        self._emit_bgr(cv2.imdecode(arr, cv2.IMREAD_COLOR))

    def on_raw(self, msg: "Image") -> None:
        if time.monotonic() - self._last_compressed_ts < 1.0:
            return   # the compressed stream is active; ignore the duplicate raw one
        if not self._note_rx():
            return
        enc = (msg.encoding or "").lower()
        arr = np.frombuffer(msg.data, dtype=np.uint8)
        if enc in ("bgr8", "rgb8") and msg.height * msg.width * 3 <= arr.size:
            img = arr[: msg.height * msg.width * 3].reshape((msg.height, msg.width, 3))
            if enc == "rgb8":
                img = cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
            self._emit_bgr(img)
        elif enc == "mono8" and msg.height * msg.width <= arr.size:
            img = arr[: msg.height * msg.width].reshape((msg.height, msg.width))
            self._emit_bgr(cv2.cvtColor(img, cv2.COLOR_GRAY2BGR))


class RosBridge(QObject):
    """Subscribes to camera, simulation world camera, drone state, pose, target, and safety topics,
    and sends operator commands (mission /swarm/* and per-drone services) with acknowledgements."""

    camera_frame_ready = pyqtSignal(QImage, float)  # image, fps
    sim_frame_ready = pyqtSignal(QImage, float)     # Gazebo 3D observer image, fps
    floor_lock_changed = pyqtSignal(bool)
    detected_drones_changed = pyqtSignal(list)
    aruco_overlay_changed = pyqtSignal(dict)
    swarm_phase_changed = pyqtSignal(str)
    swarm_safety_changed = pyqtSignal(dict)
    drone_snapshot_updated = pyqtSignal(dict)  # {drone_id: {...}}
    ros_status_changed = pyqtSignal(bool, str)
    command_result = pyqtSignal(str, str, bool, str)   # target ("mission" or "pluto_N"), action, ok, message

    def __init__(self, parent: Optional[QObject] = None):
        super().__init__(parent)
        self._lock = threading.RLock()
        self._running = False
        self._thread: Optional[threading.Thread] = None
        self._node = None
        self._executor = None
        self._watched_ids: List[int] = []
        self._drone_subs: Dict[int, list] = {}
        self._drone_clients: Dict[int, Dict[str, object]] = {}
        self._mission_clients: Dict[str, object] = {}
        self._pending: List[tuple] = []          # (future, target, action, deadline)
        self._snapshot: Dict[int, dict] = {}
        self._mission_recording: Optional[MissionRecording] = None
        self._link_history: Dict[int, deque] = {}
        self._cam_stream = _ImageStreamHelper(self.camera_frame_ready)
        self._sim_stream = _ImageStreamHelper(self.sim_frame_ready)
        self.phase = ""
        self.safety_rx = 0.0

    # ------------------------------------------------------------------ lifecycle
    def start(self, drone_ids: Sequence[int]) -> None:
        self._watched_ids = sorted(set(int(i) for i in drone_ids))
        if not ROS_AVAILABLE:
            self.ros_status_changed.emit(False, "ROS 2 (rclpy) not sourced — offline config mode")
            return
        if self._running:
            self.update_drone_ids(self._watched_ids)
            return
        self._running = True
        self._thread = threading.Thread(target=self._run_loop, daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._running = False
        if self._thread is not None:
            self._thread.join(timeout=2.0)
            self._thread = None

    def update_drone_ids(self, drone_ids: Sequence[int]) -> None:
        new_ids = sorted(set(int(i) for i in drone_ids))
        with self._lock:
            self._watched_ids = new_ids
            if self._node is not None:
                self._sync_drone_subscriptions(new_ids)

    def set_stream_enabled(self, stream: str, enabled: bool) -> None:
        """Enable decoding of the 'camera' or 'sim' stream (only while its view is visible)."""
        (self._cam_stream if stream == "camera" else self._sim_stream).enabled = bool(enabled)

    def start_mission_recording(self, drone_ids: Sequence[int], kinds: Optional[Dict[int, str]] = None) -> None:
        with self._lock:
            self._mission_recording = MissionRecording(drone_ids, kinds)

    def finish_mission_recording(self) -> Optional[MissionRecording]:
        with self._lock:
            recording = self._mission_recording
            self._mission_recording = None
            if recording is not None:
                recording.finish()
            return recording

    # ------------------------------------------------------------------ commands
    def mission_service_ready(self, action: str) -> bool:
        client = self._mission_clients.get(action)
        return client is not None and client.service_is_ready()

    def call_mission(self, action: str) -> bool:
        """Call /swarm/<action>. The result arrives on command_result. False if it could not be sent."""
        return self._call(self._mission_clients.get(action), "mission", action)

    def call_drones(self, action: str, drone_ids: Optional[Sequence[int]] = None) -> List[int]:
        """Call /pluto_N/<action> for the given (default: all watched) drones; returns the ids it was sent to."""
        with self._lock:
            ids = list(self._watched_ids if drone_ids is None else drone_ids)
            clients = {i: self._drone_clients.get(i, {}).get(action) for i in ids}
        return [i for i, client in clients.items() if self._call(client, f"pluto_{i}", action)]

    # Backwards-compatible helpers
    def call_land_all(self) -> None:
        self.call_drones("land")

    def call_disarm_all(self) -> None:
        self.call_drones("disarm")

    def _call(self, client, target: str, action: str) -> bool:
        if not ROS_AVAILABLE or self._node is None or client is None:
            self.command_result.emit(target, action, False, "ROS bridge not connected")
            return False
        try:
            if not client.service_is_ready():
                self.command_result.emit(target, action, False, "service unavailable")
                return False
            future = client.call_async(Trigger.Request())
        except Exception as exc:   # rclpy raises if the node is being destroyed
            self.command_result.emit(target, action, False, f"call failed: {exc}")
            return False
        with self._lock:
            self._pending.append((future, target, action, time.monotonic() + SERVICE_TIMEOUT_S))
        return True

    def _poll_pending(self) -> None:
        now = time.monotonic()
        with self._lock:
            pending, self._pending = self._pending, []
        keep = []
        for future, target, action, deadline in pending:
            if future.done():
                try:
                    res = future.result()
                    ok, message = bool(res.success), str(res.message)
                except Exception as exc:
                    ok, message = False, f"call failed: {exc}"
                self.command_result.emit(target, action, ok, message)
            elif now > deadline:
                future.cancel()
                self.command_result.emit(target, action, False, f"no response within {SERVICE_TIMEOUT_S:.0f} s")
            else:
                keep.append((future, target, action, deadline))
        with self._lock:
            self._pending = keep + self._pending

    # ------------------------------------------------------------------ ROS thread
    def _run_loop(self) -> None:
        own_init = False
        try:
            if not rclpy.ok():
                rclpy.init(args=None)
                own_init = True
            self._node = rclpy.create_node("pluto_gcs_gui_bridge")
            self._executor = SingleThreadedExecutor()
            self._executor.add_node(self._node)

            transient_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            image_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
            node = self._node
            node.create_subscription(CompressedImage, "/ceiling_camera/image/compressed",
                                     self._cam_stream.on_compressed, image_qos)
            node.create_subscription(Image, "/ceiling_camera/image", self._cam_stream.on_raw, image_qos)
            node.create_subscription(CompressedImage, "/sim_world/image/compressed",
                                     self._sim_stream.on_compressed, image_qos)
            node.create_subscription(Image, "/sim_world/image", self._sim_stream.on_raw, image_qos)
            node.create_subscription(Bool, "/ceiling_camera/floor_locked", self._on_floor_lock, transient_qos)
            node.create_subscription(Int32MultiArray, "/ceiling_camera/detected_drones",
                                     self._on_detected_drones, transient_qos)
            node.create_subscription(String, "/ceiling_camera/aruco_frames", self._on_aruco_frames, 5)
            phase_qos = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            node.create_subscription(String, "/swarm/phase", self._on_phase, phase_qos)
            node.create_subscription(SwarmSafety, "/swarm/safety", self._on_safety, 10)
            self._mission_clients = {a: node.create_client(Trigger, f"/swarm/{a}") for a in MISSION_ACTIONS}

            with self._lock:
                self._sync_drone_subscriptions(self._watched_ids)

            self.ros_status_changed.emit(True, "ROS 2 bridge connected")
            last_emit = 0.0
            while self._running and rclpy.ok():
                self._executor.spin_once(timeout_sec=0.02)
                self._poll_pending()
                now = time.monotonic()
                if now - last_emit >= UI_REFRESH_S:
                    with self._lock:
                        copy = {k: dict(v) for k, v in self._snapshot.items()}
                    self.drone_snapshot_updated.emit(copy)
                    last_emit = now
        except Exception as exc:
            self.ros_status_changed.emit(False, f"ROS 2 bridge error: {exc}")
        finally:
            if self._executor is not None:
                try:
                    self._executor.shutdown()
                except Exception:
                    pass
            if self._node is not None:
                try:
                    self._node.destroy_node()
                except Exception:
                    pass
                self._node = None
            if own_init:
                try:
                    rclpy.try_shutdown()
                except Exception:
                    pass

    def _sync_drone_subscriptions(self, drone_ids: List[int]) -> None:
        if self._node is None:
            return
        for did in list(self._drone_subs.keys()):
            if did not in drone_ids:
                for sub in self._drone_subs.pop(did):
                    try:
                        self._node.destroy_subscription(sub)
                    except Exception:
                        pass
                for client in self._drone_clients.pop(did, {}).values():
                    try:
                        self._node.destroy_client(client)
                    except Exception:
                        pass
                self._snapshot.pop(did, None)
                self._link_history.pop(did, None)

        for did in drone_ids:
            if did in self._drone_subs:
                continue
            self._snapshot.setdefault(did, {"id": did})
            self._drone_subs[did] = [
                self._node.create_subscription(DroneState, f"/pluto_{did}/state", self._make_state_cb(did), 10),
                self._node.create_subscription(PoseStamped, f"/pluto_{did}/filtered_pose",
                                               self._make_pose_cb(did, "filtered"), 10),
                self._node.create_subscription(PoseStamped, f"/pluto_{did}/pose",
                                               self._make_pose_cb(did, "pose"), 10),
                self._node.create_subscription(PositionTarget, f"/pluto_{did}/cmd_target",
                                               self._make_target_cb(did), 10),
            ]
            self._drone_clients[did] = {
                a: self._node.create_client(Trigger, f"/pluto_{did}/{a}") for a in DRONE_ACTIONS
            }

    def _on_floor_lock(self, msg: "Bool") -> None:
        self.floor_lock_changed.emit(bool(msg.data))

    def _on_detected_drones(self, msg: "Int32MultiArray") -> None:
        self.detected_drones_changed.emit([int(x) for x in msg.data])

    def _on_aruco_frames(self, msg: "String") -> None:
        try:
            data = json.loads(msg.data)
            if isinstance(data, dict):
                self.aruco_overlay_changed.emit(data)
        except Exception:
            pass

    def _on_phase(self, msg: "String") -> None:
        self.phase = str(msg.data)
        with self._lock:
            if self._mission_recording is not None:
                self._mission_recording.record_phase(self.phase, time.monotonic())
        self.swarm_phase_changed.emit(self.phase)

    def _on_safety(self, msg: "SwarmSafety") -> None:
        self.safety_rx = time.monotonic()
        values = {
            "freeze": bool(msg.freeze),
            "emergency_land": bool(msg.emergency_land),
            "bring_closer": bool(msg.bring_closer),
            "min_sep_m": float(msg.min_sep_m),
            "min_sep_pred_m": float(msg.min_sep_pred_m),
            "max_sep_m": float(msg.max_sep_m),
            "drone_a": int(msg.drone_a),
            "drone_b": int(msg.drone_b),
            "far_drone_a": int(msg.far_drone_a),
            "far_drone_b": int(msg.far_drone_b),
            "reason": str(msg.reason),
        }
        with self._lock:
            if self._mission_recording is not None:
                self._mission_recording.record_safety(values, self.safety_rx)
        self.swarm_safety_changed.emit({**values, "rx": self.safety_rx})

    def _link_deltas(self, did: int, now: float, lost: int, skipped: int) -> tuple:
        """Lost replies / skipped polls over the last LINK_WINDOW_S (counters reset on reconnect)."""
        hist = self._link_history.setdefault(did, deque())
        if hist and (lost < hist[-1][1] or skipped < hist[-1][2]):
            hist.clear()   # new MSP connection
        hist.append((now, lost, skipped))
        while len(hist) > 1 and now - hist[0][0] > LINK_WINDOW_S:
            hist.popleft()
        return lost - hist[0][1], skipped - hist[0][2]

    def _make_state_cb(self, did: int):
        def _cb(msg: "DroneState") -> None:
            now = time.monotonic()
            lost, skipped = int(msg.msp_lost_replies), int(msg.msp_polls_skipped)
            with self._lock:
                lost_d, skipped_d = self._link_deltas(did, now, lost, skipped)
                entry = self._snapshot.setdefault(did, {"id": did})
                entry.update(
                    {
                        "state": msg.state,
                        "link_ok": bool(msg.link_ok),
                        "armed": bool(msg.armed),
                        "ok_to_arm": bool(msg.ok_to_arm),
                        "pose_valid": bool(msg.pose_valid),
                        "tof_active": bool(msg.tof_active),
                        "vbat_v": float(msg.vbat_v),
                        "fw_alt_m": float(msg.fw_alt_m),
                        "roll_deg": float(msg.roll_deg),
                        "pitch_deg": float(msg.pitch_deg),
                        "heading_deg": float(msg.heading_deg),
                        "msp_status_age_s": float(msg.msp_status_age_s),
                        "msp_rtt_ms": float(msg.msp_rtt_ms),
                        "msp_lost_replies": lost,
                        "msp_polls_skipped": skipped,
                        "msp_lost_delta": lost_d,
                        "msp_skipped_delta": skipped_d,
                        "state_rx": now,
                    }
                )
                if self._mission_recording is not None:
                    self._mission_recording.record_state(did, {
                        "state": str(msg.state),
                        "link_ok": bool(msg.link_ok),
                        "armed": bool(msg.armed),
                        "pose_valid": bool(msg.pose_valid),
                        "tof_active": bool(msg.tof_active),
                        "imu_active": bool(msg.imu_active),
                        "msp_rtt_ms": float(msg.msp_rtt_ms),
                        "msp_status_age_s": float(msg.msp_status_age_s),
                        "msp_lost_replies": lost,
                        "msp_polls_skipped": skipped,
                        "tof_range_m": float(msg.tof_range_m),
                        "baro_alt_m": float(msg.baro_alt_m),
                        "fw_alt_m": float(msg.fw_alt_m),
                        "fw_vario_m_s": float(msg.fw_vario_m_s),
                        "vbat_v": float(msg.vbat_v),
                        "roll_deg": float(msg.roll_deg),
                        "pitch_deg": float(msg.pitch_deg),
                    }, now)
                if "x" not in entry and msg.pose_valid:
                    p = msg.pose.position
                    entry["x"] = float(p.x)
                    entry["y"] = float(p.y)
                    entry["z"] = float(p.z)
                    entry["yaw"] = _quat_to_yaw(msg.pose.orientation)

        return _cb

    def _make_pose_cb(self, did: int, source: str):
        def _cb(msg: "PoseStamped") -> None:
            p = msg.pose.position
            if not all(math.isfinite(v) for v in (p.x, p.y, p.z)):
                return
            with self._lock:
                entry = self._snapshot.setdefault(did, {"id": did})
                now = time.monotonic()
                if source == "pose" and self._mission_recording is not None:
                    self._mission_recording.record(did, "camera", (p.x, p.y, p.z), now)
                if (source == "filtered" or entry.get("pose_source") != "filtered"
                        or now - entry.get("pose_rx", 0.0) > 1.0):   # filtered pose stopped: use raw
                    entry["x"] = float(p.x)
                    entry["y"] = float(p.y)
                    entry["z"] = float(p.z)
                    entry["yaw"] = _quat_to_yaw(msg.pose.orientation)
                    entry["pose_source"] = source
                    entry["pose_rx"] = now
                    if self._mission_recording is not None:
                        self._mission_recording.record(did, "pose", (p.x, p.y, p.z), now)

        return _cb

    def _make_target_cb(self, did: int):
        def _cb(msg: "PositionTarget") -> None:
            with self._lock:
                entry = self._snapshot.setdefault(did, {"id": did})
                entry["tx"] = float(msg.position.x)
                entry["ty"] = float(msg.position.y)
                entry["tz"] = float(msg.position.z)
                if self._mission_recording is not None:
                    self._mission_recording.record(
                        did, "target", (msg.position.x, msg.position.y, msg.position.z), time.monotonic()
                    )

        return _cb
