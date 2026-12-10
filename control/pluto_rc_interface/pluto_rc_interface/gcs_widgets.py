"""Custom PyQt5 display widgets for Camera View, Simulation World, and Terminal Logs."""

from __future__ import annotations

import math
from typing import Dict, List, Optional, Sequence, Set

from PyQt5.QtCore import Qt, QPointF, QRectF, pyqtSignal
from PyQt5.QtGui import (
    QBrush,
    QColor,
    QFont,
    QImage,
    QPainter,
    QPen,
    QPixmap,
    QTextCharFormat,
    QTextCursor,
)
from PyQt5.QtWidgets import (
    QCheckBox,
    QComboBox,
    QFileDialog,
    QHBoxLayout,
    QLabel,
    QLineEdit,
    QPlainTextEdit,
    QPushButton,
    QStackedWidget,
    QVBoxLayout,
    QWidget,
)

try:
    from .gcs_ops import BAD, WARN, SafetyThresholds, pairwise_separations, separation_level
except ImportError:
    from pluto_rc_interface.gcs_ops import BAD, WARN, SafetyThresholds, pairwise_separations, separation_level

LEVEL_COLORS = {"ok": "#5FB37C", "warn": "#D9A441", "bad": "#D9605A"}


class CameraViewWidget(QWidget):
    """Displays the live ceiling camera feed with floor-lock and detected ArUco badges."""

    def __init__(self, parent: Optional[QWidget] = None):
        super().__init__(parent)
        self.setMinimumSize(360, 260)
        self._pixmap: Optional[QPixmap] = None
        self._fps = 0.0
        self._floor_locked = False
        self._detected_ids: List[int] = []

        layout = QVBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(4)

        header = QHBoxLayout()
        title = QLabel("<b>Camera View</b> (/ceiling_camera/image)")
        title.setStyleSheet("color: #E6E9EC;")
        header.addWidget(title)
        header.addStretch()

        self._lock_badge = QLabel("FLOOR: WAITING")
        self._lock_badge.setStyleSheet(
            "background:#2F363D; color:#E6E9EC; padding:2px 8px; border-radius:2px; font-size:11px; font-weight:bold;"
        )
        header.addWidget(self._lock_badge)

        self._det_badge = QLabel("Tags: --")
        self._det_badge.setStyleSheet(
            "background:#22272C; color:#8B949E; padding:2px 8px; border-radius:2px; font-size:11px;"
        )
        header.addWidget(self._det_badge)

        self._fps_badge = QLabel("0.0 FPS")
        self._fps_badge.setStyleSheet(
            "background:#22272C; color:#6FA8DC; padding:2px 8px; border-radius:2px; font-size:11px;"
        )
        header.addWidget(self._fps_badge)
        layout.addLayout(header)

        self._image_label = QLabel("Waiting for camera stream...\n(/ceiling_camera/image/compressed)")
        self._image_label.setAlignment(Qt.AlignCenter)
        self._image_label.setStyleSheet(
            "background:#14171A; color:#6B747D; border:1px solid #2F363D; border-radius:3px; font-size:13px;"
        )
        self._image_label.setMinimumHeight(220)
        layout.addWidget(self._image_label, stretch=1)

    def set_frame(self, image: QImage, fps: float) -> None:
        self._pixmap = QPixmap.fromImage(image)
        self._fps = fps
        self._fps_badge.setText(f"{fps:.1f} FPS")
        self._refresh_pixmap()

    def set_floor_locked(self, locked: bool) -> None:
        self._floor_locked = locked
        if locked:
            self._lock_badge.setText("FLOOR: LOCKED")
            self._lock_badge.setStyleSheet(
                "background:#2F6B45; color:#D5EEDD; padding:2px 8px; border-radius:2px; font-size:11px; font-weight:bold;"
            )
        else:
            self._lock_badge.setText("FLOOR: WAITING")
            self._lock_badge.setStyleSheet(
                "background:#8A5A1C; color:#F2E4C0; padding:2px 8px; border-radius:2px; font-size:11px; font-weight:bold;"
            )

    def set_detected_drones(self, ids: List[int]) -> None:
        self._detected_ids = list(ids)
        self._det_badge.setText(f"Tags: {ids}" if ids else "Tags: none")

    def clear(self) -> None:
        self._pixmap = None
        self._image_label.setPixmap(QPixmap())
        self._image_label.setText("Waiting for camera stream...\n(/ceiling_camera/image/compressed)")
        self._fps_badge.setText("0.0 FPS")

    def resizeEvent(self, event) -> None:
        super().resizeEvent(event)
        self._refresh_pixmap()

    def _refresh_pixmap(self) -> None:
        if self._pixmap is None or self._pixmap.isNull():
            return
        scaled = self._pixmap.scaled(
            self._image_label.size(), Qt.KeepAspectRatio, Qt.SmoothTransformation
        )
        self._image_label.setPixmap(scaled)


class SimWorldCanvas(QWidget):
    """2D top-down simulation world arena painter."""

    def __init__(self, parent: Optional[QWidget] = None):
        super().__init__(parent)
        self.setMinimumSize(320, 220)
        self._arena_size = 3.0
        self._arena_center = (1.5, 1.5)
        self._real_ids: Set[int] = set()
        self._virtual_ids: Set[int] = set()
        self._arena_marker_ids: List[int] = [6, 5, 7, 4]
        self._snapshots: Dict[int, dict] = {}
        self._safety: dict = {}
        self._task = "circle"
        self._circle_radius = None
        self._line_spacing = None
        self._thresholds = SafetyThresholds()
        self._fence = None
        self._fence_z = 0.6
        self._show_fence = True

    def set_geofence(self, fence, z: float = 0.6) -> None:
        """FovGeofence (or None) drawn as the allowed flight area at height z."""
        self._fence, self._fence_z = fence, float(z)
        self.update()

    def set_show_fence(self, on: bool) -> None:
        self._show_fence = bool(on)
        self.update()

    def set_thresholds(self, thresholds: SafetyThresholds) -> None:
        self._thresholds = thresholds
        self.update()

    def configure(
        self,
        arena_size: float,
        arena_center: tuple[float, float],
        real_ids: Sequence[int],
        virtual_ids: Sequence[int],
        arena_marker_ids: Sequence[int],
        task: str,
        *,
        circle_radius: Optional[float] = None,
        line_spacing: Optional[float] = None,
    ) -> None:
        self._arena_size = max(0.5, float(arena_size))
        self._arena_center = (float(arena_center[0]), float(arena_center[1]))
        self._real_ids = set(int(i) for i in real_ids)
        self._virtual_ids = set(int(i) for i in virtual_ids)
        self._arena_marker_ids = [int(m) for m in arena_marker_ids]
        self._task = task
        self._circle_radius = circle_radius
        self._line_spacing = line_spacing
        self.update()

    def update_state(self, snapshots: Dict[int, dict], safety: dict) -> None:
        self._snapshots = snapshots
        self._safety = safety
        self.update()

    def paintEvent(self, event) -> None:
        painter = QPainter(self)
        painter.setRenderHint(QPainter.Antialiasing)

        rect = self.rect()
        painter.fillRect(rect, QColor("#14171A"))

        pad = 28.0
        avail_w = max(50.0, rect.width() - 2 * pad)
        avail_h = max(50.0, rect.height() - 2 * pad)
        side_px = min(avail_w, avail_h)
        ox = (rect.width() - side_px) / 2.0
        oy = (rect.height() - side_px) / 2.0

        cx, cy = self._arena_center
        half = self._arena_size / 2.0
        x_min, x_max = cx - half, cx + half
        y_min, y_max = cy - half, cy + half

        def w2s(wx: float, wy: float) -> QPointF:
            nx = (wx - x_min) / self._arena_size
            ny = (wy - y_min) / self._arena_size
            return QPointF(ox + nx * side_px, oy + (1.0 - ny) * side_px)

        # Arena background
        arena_rect = QRectF(ox, oy, side_px, side_px)
        painter.fillRect(arena_rect, QColor("#171B1F"))

        # Grid every 0.5 m
        painter.setPen(QPen(QColor("#22272C"), 1))
        step = 0.5
        gx = math.ceil(x_min / step) * step
        while gx <= x_max + 1e-6:
            p1, p2 = w2s(gx, y_min), w2s(gx, y_max)
            painter.drawLine(p1, p2)
            gx += step
        gy = math.ceil(y_min / step) * step
        while gy <= y_max + 1e-6:
            p1, p2 = w2s(x_min, gy), w2s(x_max, gy)
            painter.drawLine(p1, p2)
            gy += step

        # Arena border
        painter.setPen(QPen(QColor("#4A525A"), 2))
        painter.drawRect(arena_rect)

        # Geofence: allowed flight area (drone centre) at takeoff height
        if self._fence is not None and self._show_fence:
            hx, hy = self._fence.half_extents(self._fence_z)
            if hx > 0 and hy > 0:
                fx, fy = self._fence.camera_xy
                p_tl, p_br = w2s(fx - hx, fy + hy), w2s(fx + hx, fy - hy)
                fence_rect = QRectF(p_tl, p_br).normalized()
                painter.setPen(QPen(QColor("#6FB7C4"), 1.5, Qt.DashLine))
                painter.setBrush(QBrush(QColor(34, 211, 238, 18)))
                painter.drawRect(fence_rect)
                painter.setPen(QColor("#6FB7C4"))
                painter.setFont(QFont("Monospace", 8))
                painter.drawText(QPointF(fence_rect.x() + 4, fence_rect.y() + 12),
                                 f"geofence @ {self._fence_z:.2f} m")
        painter.setBrush(Qt.NoBrush)

        # Formation preview guide
        center_pt = w2s(cx, cy)
        painter.setPen(QPen(QColor("#2F363D"), 1.5, Qt.DashLine))
        if self._task in ("circle", "circle_to_line"):
            radius = self._circle_radius or self._arena_size * 0.28
            r_px = radius / self._arena_size * side_px
            painter.drawEllipse(center_pt, r_px, r_px)
        if self._task in ("line", "circle_to_line"):
            drone_count = len(self._real_ids | self._virtual_ids)
            half_length = self._arena_size * 0.30
            if self._line_spacing is not None:
                half_length = max(0, drone_count - 1) * self._line_spacing / 2.0
            p1 = w2s(cx - half_length, cy)
            p2 = w2s(cx + half_length, cy)
            painter.drawLine(p1, p2)

        # Floor marker corners
        corners = [
            (x_min + 0.08, y_min + 0.08),
            (x_min + 0.08, y_max - 0.08),
            (x_max - 0.08, y_min + 0.08),
            (x_max - 0.08, y_max - 0.08),
        ]
        painter.setFont(QFont("Monospace", 8))
        for idx, (mx, my) in enumerate(corners):
            if idx < len(self._arena_marker_ids):
                pt = w2s(mx, my)
                painter.setPen(QPen(QColor("#6B747D"), 1))
                painter.setBrush(QBrush(QColor("#22272C")))
                painter.drawRect(QRectF(pt.x() - 9, pt.y() - 9, 18, 18))
                painter.setPen(QColor("#8B949E"))
                painter.drawText(QRectF(pt.x() - 9, pt.y() - 9, 18, 18), Qt.AlignCenter, str(self._arena_marker_ids[idx]))

        # Separation lines for close pairs (3D distance), coloured by the safety monitor thresholds
        all_ids = sorted(self._real_ids | self._virtual_ids)
        t = self._thresholds
        for a, b, dist in pairwise_separations(self._snapshots, all_ids):
            if dist >= t.release_dist + 0.25:
                break
            level = separation_level(dist, t)
            col = QColor(LEVEL_COLORS[level] if level in (BAD, WARN) else "#6B747D")
            pa = w2s(self._snapshots[a]["x"], self._snapshots[a]["y"])
            pb = w2s(self._snapshots[b]["x"], self._snapshots[b]["y"])
            painter.setPen(QPen(col, 2 if level in (BAD, WARN) else 1, Qt.DashLine))
            painter.drawLine(pa, pb)
            mid = QPointF((pa.x() + pb.x()) / 2.0, (pa.y() + pb.y()) / 2.0)
            painter.setFont(QFont("Monospace", 8, QFont.Bold))
            painter.setPen(col)
            painter.drawText(QPointF(mid.x() + 4, mid.y() - 4), f"{dist:.2f} m")

        # Draw drones
        for did in all_ids:
            snap = self._snapshots.get(did)
            if not snap or "x" not in snap or "y" not in snap:
                continue
            pos = w2s(snap["x"], snap["y"])
            is_real = did in self._real_ids
            color = QColor("#6FA8DC") if is_real else QColor("#5FB37C")
            if self._safety.get("emergency_land") or self._safety.get("freeze"):
                if did in (self._safety.get("drone_a"), self._safety.get("drone_b")):
                    color = QColor("#D9605A")

            # Target setpoint
            if "tx" in snap and "ty" in snap:
                tpos = w2s(snap["tx"], snap["ty"])
                painter.setPen(QPen(color.darker(140), 1, Qt.DotLine))
                painter.drawLine(pos, tpos)
                painter.setPen(QPen(color, 1.5))
                painter.drawLine(QPointF(tpos.x() - 4, tpos.y() - 4), QPointF(tpos.x() + 4, tpos.y() + 4))
                painter.drawLine(QPointF(tpos.x() - 4, tpos.y() + 4), QPointF(tpos.x() + 4, tpos.y() - 4))

            # Safety rings: half the repel / emergency-land distance, so two touching rings = that distance
            px_per_m = side_px / self._arena_size
            painter.setBrush(Qt.NoBrush)
            painter.setPen(QPen(QColor(251, 191, 36, 110), 1, Qt.DashLine))
            painter.drawEllipse(pos, t.freeze_dist / 2.0 * px_per_m, t.freeze_dist / 2.0 * px_per_m)
            painter.setPen(QPen(QColor(248, 113, 113, 140), 1, Qt.DotLine))
            painter.drawEllipse(pos, t.critical_land_dist / 2.0 * px_per_m, t.critical_land_dist / 2.0 * px_per_m)

            # Drone body
            r = 11.0
            painter.setPen(QPen(color, 2))
            painter.setBrush(QBrush(QColor(color.red(), color.green(), color.blue(), 60)))
            painter.drawEllipse(pos, r, r)

            # Heading arrow
            yaw = float(snap.get("yaw", 0.0))
            tip = QPointF(pos.x() + math.cos(yaw) * (r + 7), pos.y() - math.sin(yaw) * (r + 7))
            painter.drawLine(pos, tip)

            # Label
            tag = f"{'R' if is_real else 'V'}{did}"
            painter.setPen(QColor("#E6E9EC"))
            painter.setFont(QFont("SansSerif", 8, QFont.Bold))
            painter.drawText(QRectF(pos.x() - 16, pos.y() - 8, 32, 16), Qt.AlignCenter, tag)
            painter.setFont(QFont("Monospace", 8))
            painter.setPen(QColor("#B4BBC3"))
            painter.drawText(
                QPointF(pos.x() + 13, pos.y() + 4),
                f"z={snap.get('z', 0.0):.2f}m",
            )

        # Legend
        painter.setFont(QFont("Monospace", 8))
        legend = [("#6FA8DC", "R real"), ("#5FB37C", "V virtual"), ("#D9A441", f"repel {t.freeze_dist:.2f} m"),
                  ("#D9605A", f"land {t.critical_land_dist:.2f} m"), ("#6FB7C4", "geofence")]
        lx, ly = 8.0, 14.0
        for col, text in legend:
            painter.setPen(QColor(col))
            painter.drawText(QPointF(lx, ly), text)
            ly += 13.0

        # Axis labels
        painter.setPen(QColor("#6B747D"))
        painter.setFont(QFont("Monospace", 8))
        painter.drawText(QPointF(ox, oy + side_px + 14), f"({x_min:.1f}, {y_min:.1f})")
        painter.drawText(QPointF(ox + side_px - 60, oy - 6), f"({x_max:.1f}, {y_max:.1f})")


class SimWorldWidget(QWidget):
    """Simulation World view combining live Gazebo 3D camera feed and 2D tactical map."""

    view_changed = pyqtSignal(bool)   # True while the 3D Gazebo view is shown

    def __init__(self, parent: Optional[QWidget] = None):
        super().__init__(parent)
        self._sim_pixmap: Optional[QPixmap] = None
        self._auto_switched = False

        layout = QVBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(4)

        header = QHBoxLayout()
        title = QLabel("<b>Simulation World</b>")
        title.setStyleSheet("color: #E6E9EC;")
        header.addWidget(title)

        self._view_combo = QComboBox()
        self._view_combo.addItems(["3D Gazebo (/sim_world/image)", "2D Tactical Map"])
        self._view_combo.currentIndexChanged.connect(self._on_view_changed)
        header.addWidget(self._view_combo)
        header.addStretch()

        self._sim_fps_badge = QLabel("3D: -- FPS")
        self._sim_fps_badge.setStyleSheet(
            "background:#22272C; color:#6FA8DC; padding:2px 8px; border-radius:2px; font-size:11px;"
        )
        header.addWidget(self._sim_fps_badge)

        self._phase_badge = QLabel("PHASE: IDLE")
        self._phase_badge.setStyleSheet(
            "background:#22272C; color:#B4BBC3; padding:2px 8px; border-radius:2px; font-size:11px; font-weight:bold;"
        )
        header.addWidget(self._phase_badge)

        self._sep_badge = QLabel("Min Sep: --")
        self._sep_badge.setStyleSheet(
            "background:#22272C; color:#8B949E; padding:2px 8px; border-radius:2px; font-size:11px;"
        )
        header.addWidget(self._sep_badge)

        self._max_sep_badge = QLabel("Max Sep: --")
        self._max_sep_badge.setToolTip("Largest distance between any two drones (cohesion pulls in above the limit)")
        self._max_sep_badge.setStyleSheet(
            "background:#22272C; color:#8B949E; padding:2px 8px; border-radius:2px; font-size:11px;"
        )
        header.addWidget(self._max_sep_badge)

        self._fence_chk = QCheckBox("Geofence")
        self._fence_chk.setChecked(True)
        self._fence_chk.setToolTip("Show the allowed flight area at takeoff height on the 2D map")
        self._fence_chk.toggled.connect(lambda on: self.canvas.set_show_fence(on))
        header.addWidget(self._fence_chk)
        layout.addLayout(header)

        self._stack = QStackedWidget()
        self._gz_label = QLabel(
            "Waiting for Gazebo 3D simulation stream...\n(/sim_world/image)\n\n"
            "Tip: Switch to '2D Tactical Map' above anytime for pose/target overlay."
        )
        self._gz_label.setAlignment(Qt.AlignCenter)
        self._gz_label.setStyleSheet(
            "background:#14171A; color:#6B747D; border:1px solid #2F363D; border-radius:3px; font-size:13px;"
        )
        self._gz_label.setMinimumSize(320, 220)
        self._stack.addWidget(self._gz_label)

        self.canvas = SimWorldCanvas(self)
        self._stack.addWidget(self.canvas)
        layout.addWidget(self._stack, stretch=1)

        # The 2D tactical map is the default view (3D Gazebo stays one click away in the combo).
        self._view_combo.setCurrentIndex(1)

    def _on_view_changed(self, idx: int) -> None:
        self._stack.setCurrentIndex(idx)
        if idx == 0:
            self._refresh_sim_pixmap()
        self.view_changed.emit(idx == 0)

    def is_3d_view(self) -> bool:
        return self._stack.currentIndex() == 0

    def set_sim_frame(self, image: QImage, fps: float) -> None:
        self._sim_pixmap = QPixmap.fromImage(image)
        self._sim_fps_badge.setText(f"3D: {fps:.1f} FPS")
        if self._stack.currentIndex() == 0:
            self._refresh_sim_pixmap()

    def clear_sim_frame(self) -> None:
        self._sim_pixmap = None
        self._auto_switched = False
        self._gz_label.setPixmap(QPixmap())
        self._gz_label.setText(
            "Waiting for Gazebo 3D simulation stream...\n(/sim_world/image)\n\n"
            "Tip: Switch to '2D Tactical Map' above anytime for pose/target overlay."
        )
        self._sim_fps_badge.setText("3D: -- FPS")

    def resizeEvent(self, event) -> None:
        super().resizeEvent(event)
        if self._stack.currentIndex() == 0:
            self._refresh_sim_pixmap()

    def _refresh_sim_pixmap(self) -> None:
        if self._sim_pixmap is None or self._sim_pixmap.isNull():
            return
        scaled = self._sim_pixmap.scaled(
            self._gz_label.size(), Qt.KeepAspectRatio, Qt.SmoothTransformation
        )
        self._gz_label.setPixmap(scaled)

    def set_phase(self, phase: str) -> None:
        self._phase_badge.setText(f"PHASE: {phase.upper()}")

    def update_state(self, snapshots: Dict[int, dict], safety: dict) -> None:
        self.canvas.update_state(snapshots, safety)
        if safety:
            min_sep = safety.get("min_sep_m", float("nan"))
            pred = safety.get("min_sep_pred_m", float("nan"))
            if math.isfinite(min_sep) and min_sep >= 0.0:
                text = f"Min Sep: {min_sep:.2f} m"
                if math.isfinite(pred) and pred >= 0.0:
                    text += f" (pred {pred:.2f})"
                self._sep_badge.setText(text)
            max_sep = safety.get("max_sep_m", float("nan"))
            if math.isfinite(max_sep) and max_sep >= 0.0:
                self._max_sep_badge.setText(f"Max Sep: {max_sep:.2f} m")
                self._max_sep_badge.setStyleSheet(
                    "background:#4F3A14; color:#F2E4C0; padding:2px 8px; border-radius:2px; font-size:11px;"
                    if safety.get("bring_closer") else
                    "background:#22272C; color:#8B949E; padding:2px 8px; border-radius:2px; font-size:11px;"
                )
            if safety.get("emergency_land"):
                self._sep_badge.setStyleSheet(
                    "background:#8E3430; color:#F5D3D0; padding:2px 8px; border-radius:2px; font-size:11px; font-weight:bold;"
                )
            elif safety.get("freeze"):
                self._sep_badge.setStyleSheet(
                    "background:#8A5A1C; color:#F2E4C0; padding:2px 8px; border-radius:2px; font-size:11px; font-weight:bold;"
                )
            else:
                self._sep_badge.setStyleSheet(
                    "background:#1F3D2B; color:#BFE3CC; padding:2px 8px; border-radius:2px; font-size:11px;"
                )


class TerminalLogWidget(QWidget):
    """Color-coded terminal output viewer showing all Stack and Mission messages."""

    def __init__(self, parent: Optional[QWidget] = None):
        super().__init__(parent)
        self._entries: List[tuple[str, str]] = []  # (source, line)
        self._filter = "All"

        layout = QVBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(4)

        bar = QHBoxLayout()
        title = QLabel("<b>Terminal Status & Logs</b>")
        title.setStyleSheet("color: #E6E9EC;")
        bar.addWidget(title)
        bar.addStretch()

        bar.addWidget(QLabel("Filter:"))
        self._filter_box = QComboBox()
        self._filter_box.addItems(["All", "Stack", "Mission", "GCS"])
        self._filter_box.currentTextChanged.connect(self._on_filter_changed)
        bar.addWidget(self._filter_box)

        self._search = QLineEdit()
        self._search.setPlaceholderText("Search")
        self._search.setClearButtonEnabled(True)
        self._search.setMaximumWidth(140)
        self._search.textChanged.connect(lambda _t: self._on_filter_changed(self._filter))
        bar.addWidget(self._search)

        self._errors_only = QCheckBox("Errors only")
        self._errors_only.toggled.connect(lambda _c: self._on_filter_changed(self._filter))
        bar.addWidget(self._errors_only)

        self._autoscroll = QCheckBox("Auto-scroll")
        self._autoscroll.setChecked(True)
        bar.addWidget(self._autoscroll)

        clear_btn = QPushButton("Clear")
        clear_btn.clicked.connect(self.clear)
        bar.addWidget(clear_btn)

        save_btn = QPushButton("Save Log")
        save_btn.clicked.connect(self._save_log)
        bar.addWidget(save_btn)
        layout.addLayout(bar)

        self._edit = QPlainTextEdit()
        self._edit.setReadOnly(True)
        self._edit.setMaximumBlockCount(4000)
        self._edit.setFont(QFont("Monospace", 9))
        self._edit.setStyleSheet(
            "background:#101316; color:#E6E9EC; border:1px solid #2F363D; border-radius:3px;"
        )
        layout.addWidget(self._edit, stretch=1)

    def append_line(self, source: str, line: str) -> None:
        text = line.rstrip("\r\n")
        if not text:
            return
        self._entries.append((source, text))
        if len(self._entries) > 4000:
            self._entries = self._entries[-4000:]
        if self._shown(source, text):
            self._insert_formatted(source, text)

    def _shown(self, source: str, text: str) -> bool:
        if self._filter not in ("All", source):
            return False
        upper = text.upper()
        if self._errors_only.isChecked() and not any(k in upper for k in ("ERROR", "FAIL", "CRITICAL", "EXCEPTION", "WARN")):
            return False
        needle = self._search.text().strip().lower()
        return not needle or needle in text.lower()

    def clear(self) -> None:
        self._entries.clear()
        self._edit.clear()

    def _on_filter_changed(self, value: str) -> None:
        self._filter = value
        self._edit.clear()
        for src, text in self._entries:
            if self._shown(src, text):
                self._insert_formatted(src, text)

    def _insert_formatted(self, source: str, text: str) -> None:
        upper = text.upper()
        color = "#B4BBC3"
        if "ERROR" in upper or "FAIL" in upper or "CRITICAL" in upper or "EXCEPTION" in upper:
            color = "#D9605A"
        elif "WARN" in upper:
            color = "#D9A441"
        elif "[OK]" in upper or "LOCKED" in upper or "READY" in upper or "COMPLETE" in upper:
            color = "#5FB37C"
        elif source == "Mission":
            color = "#6FA8DC"

        cursor = self._edit.textCursor()
        cursor.movePosition(QTextCursor.End)
        fmt = QTextCharFormat()
        fmt.setForeground(QColor(color))
        cursor.insertText(f"[{source}] {text}\n", fmt)
        if self._autoscroll.isChecked():
            self._edit.setTextCursor(cursor)
            self._edit.ensureCursorVisible()

    def _save_log(self) -> None:
        path, _ = QFileDialog.getSaveFileName(self, "Save Terminal Log", "pluto_gcs.log", "Log Files (*.log *.txt)")
        if path:
            with open(path, "w", encoding="utf-8") as f:
                for src, text in self._entries:
                    f.write(f"[{src}] {text}\n")
