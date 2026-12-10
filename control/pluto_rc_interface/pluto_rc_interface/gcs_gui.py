"""PyQt5 Ground Control Station (GCS) for Pluto 1.2 Hybrid / Simulation Swarm."""

from __future__ import annotations

import json
import sys
import time
from dataclasses import replace
from datetime import datetime
from pathlib import Path
from typing import Dict, List, Optional

import threading

from PyQt5.QtCore import Qt, QTimer, QUrl, pyqtSignal
from PyQt5.QtGui import QColor, QDesktopServices, QFont
from PyQt5.QtWidgets import (
    QApplication,
    QCheckBox,
    QComboBox,
    QDialog,
    QDoubleSpinBox,
    QFileDialog,
    QFormLayout,
    QGridLayout,
    QGroupBox,
    QHBoxLayout,
    QHeaderView,
    QInputDialog,
    QLabel,
    QLineEdit,
    QMenu,
    QMainWindow,
    QMessageBox,
    QPushButton,
    QScrollArea,
    QSpinBox,
    QSplitter,
    QTabWidget,
    QTableWidget,
    QTableWidgetItem,
    QTextBrowser,
    QVBoxLayout,
    QWidget,
)

try:
    from .gcs_branding import DRONA_BLUE, DRONA_BLUE_LIGHT, DRONA_STYLESHEET, DronaLogoWidget, arrow_stylesheet
    from .gcs_config import (
        ARUCO_ID_MAX,
        ARUCO_ID_MIN,
        REAL_DRONE_MAX,
        REAL_DRONE_MIN,
        VIRTUAL_DRONE_MAX,
        VIRTUAL_DRONE_MIN,
        MISSION_TASKS,
        LaunchConfig,
        MissionConfig,
        RealDroneConfig,
        VirtualDroneConfig,
        build_hybrid_launch_cmd,
        build_mission_cmd,
        default_config_paths,
        is_valid_ipv4,
        load_initial_state,
        load_safety_thresholds,
        suggest_next_free_id,
        validate_fleet,
        write_configured_yamls,
    )
    from .gcs_ops import (
        BAD,
        OK,
        WARN,
        LandSupervisor,
        effective_state,
        link_health,
        pairwise_separations,
        safety_summary,
        separation_level,
        stop_stack_blocker,
    )
    from .gcs_process import LogTail, ManagedProcess, find_live_session, new_run_dir, save_session
    from .gcs_ros_bridge import RosBridge
    from .gcs_widgets import LEVEL_COLORS, CameraViewWidget, SimWorldWidget, TerminalLogWidget
    from .mission_recording import MissionRecording
except ImportError:
    from pluto_rc_interface.gcs_branding import (
        DRONA_BLUE,
        DRONA_BLUE_LIGHT,
        DRONA_STYLESHEET,
        DronaLogoWidget,
        arrow_stylesheet,
    )
    from pluto_rc_interface.gcs_config import (
        ARUCO_ID_MAX,
        ARUCO_ID_MIN,
        REAL_DRONE_MAX,
        REAL_DRONE_MIN,
        VIRTUAL_DRONE_MAX,
        VIRTUAL_DRONE_MIN,
        MISSION_TASKS,
        LaunchConfig,
        MissionConfig,
        RealDroneConfig,
        VirtualDroneConfig,
        build_hybrid_launch_cmd,
        build_mission_cmd,
        default_config_paths,
        is_valid_ipv4,
        load_initial_state,
        load_safety_thresholds,
        suggest_next_free_id,
        validate_fleet,
        write_configured_yamls,
    )
    from pluto_rc_interface.gcs_ops import (
        BAD,
        OK,
        WARN,
        LandSupervisor,
        effective_state,
        link_health,
        pairwise_separations,
        safety_summary,
        separation_level,
        stop_stack_blocker,
    )
    from pluto_rc_interface.gcs_process import LogTail, ManagedProcess, find_live_session, new_run_dir, save_session
    from pluto_rc_interface.gcs_ros_bridge import RosBridge
    from pluto_rc_interface.gcs_widgets import LEVEL_COLORS, CameraViewWidget, SimWorldWidget, TerminalLogWidget
    from pluto_rc_interface.mission_recording import MissionRecording


class PlutoGCSWindow(QMainWindow):
    STATUS_COLUMNS = ["Drone", "Type", "State", "MSP Link", "Pose", "Alt (m)", "Battery", "Pos (x, y)", "Closest"]
    _flight_report_done = pyqtSignal(int, str, object, object, str)

    def __init__(self):
        super().__init__()
        self.setWindowTitle("Drona Aviation – Pluto 1.2 Swarm Ground Control Station")
        avail = QApplication.primaryScreen().availableGeometry() if QApplication.primaryScreen() else None
        if avail is not None:
            self.resize(min(1380, int(avail.width() * 0.96)), min(900, int(avail.height() * 0.94)))
        else:
            self.resize(1380, 900)
        self.setStyleSheet(DRONA_STYLESHEET + arrow_stylesheet())

        self._paths = default_config_paths()
        (
            self._real_drones,
            self._virtual_drones,
            self._arena_markers,
            self._launch_cfg,
            self._mission_cfg,
        ) = load_initial_state(self._paths)

        self._thresholds = load_safety_thresholds(self._paths)
        self._run_dir: Optional[Path] = None      # persistent per-run directory (configs, logs, session)
        self._stack: Optional[ManagedProcess] = None
        self._mission: Optional[ManagedProcess] = None
        self._mission_number = 0
        self._finished_recordings: Dict[int, MissionRecording] = {}
        self._flight_reports: Dict[int, Path] = {}    # mission number -> report.md
        self._flight_tracking: Dict[int, dict] = {}
        self._flight_report_dialog = None
        self._mission_plot = None
        self._flight_report_done.connect(self._on_flight_report_done)
        self._tails: Dict[str, LogTail] = {}
        self._stack_stop_deadline: Optional[float] = None
        self._land_sup: Optional[LandSupervisor] = None
        self._close_after_land = False
        self._phase = ""
        self._mission_t0: Optional[float] = None
        self._suppress_table_signals = False
        self._latest_snapshots: Dict[int, dict] = {}
        self._latest_safety: dict = {}

        self._ros_bridge = RosBridge(self)
        self._build_ui()
        self._populate_setup_tables()
        self._load_mission_fields()
        self._load_safety_fields()
        self._validate_and_refresh()

        self._ros_bridge.camera_frame_ready.connect(self._camera_widget.set_frame)
        self._ros_bridge.sim_frame_ready.connect(self._sim_widget.set_sim_frame)
        self._ros_bridge.floor_lock_changed.connect(self._camera_widget.set_floor_locked)
        self._ros_bridge.detected_drones_changed.connect(self._camera_widget.set_detected_drones)
        self._ros_bridge.swarm_phase_changed.connect(self._sim_widget.set_phase)
        self._ros_bridge.swarm_safety_changed.connect(self._on_safety_update)
        self._ros_bridge.drone_snapshot_updated.connect(self._on_snapshot_update)
        self._ros_bridge.ros_status_changed.connect(self._on_ros_status)
        self._ros_bridge.swarm_phase_changed.connect(self._on_phase)
        self._ros_bridge.command_result.connect(self._on_command_result)
        self._sim_widget.view_changed.connect(lambda _is_3d: self._update_stream_flags())
        self._sim_widget.canvas.set_thresholds(self._thresholds)
        self._refresh_fence_overlay()

        self._ros_bridge.start(self._all_ids())
        self._update_stream_flags()

        self._ops_timer = QTimer(self)
        self._ops_timer.timeout.connect(self._ops_tick)
        self._ops_timer.start(200)
        QTimer.singleShot(0, self._offer_reattach)

    # ------------------------------------------------------------------ UI setup
    def _build_ui(self) -> None:
        central = QWidget()
        self.setCentralWidget(central)
        root = QVBoxLayout(central)
        root.setContentsMargins(10, 10, 10, 10)
        root.setSpacing(8)

        # Top Drona Aviation branded header bar
        top_bar = QHBoxLayout()
        top_bar.addWidget(DronaLogoWidget())
        top_bar.addStretch()

        self._ros_status_lbl = QLabel("\u25CF ROS 2: Connecting...")
        self._ros_status_lbl.setStyleSheet(
            "background:#22272C; border:1px solid #2F363D; border-radius:3px; padding:4px 12px; color:#8B949E; font-size:12px;"
        )
        self._header_phase_lbl = QLabel("Mission: idle")
        self._header_phase_lbl.setStyleSheet(
            "background:#22272C; border:1px solid #2F363D; border-radius:3px; padding:4px 12px; color:#8B949E; font-size:12px;"
        )
        self._header_phase_lbl.setProperty("pad", "4px 12px")
        top_bar.addWidget(self._header_phase_lbl)
        top_bar.addWidget(self._ros_status_lbl)
        root.addLayout(top_bar)

        self._safety_lbl = QLabel("Separation monitor: no data")
        self._safety_lbl.setWordWrap(True)
        root.addWidget(self._safety_lbl)

        self._tabs = QTabWidget()
        root.addWidget(self._tabs, stretch=1)

        self._tabs.addTab(self._build_setup_tab(), "Setup")
        self._tabs.addTab(self._build_mission_tab(), "Mission")
        self._mute_cli_flags(self._tabs.widget(1))
        self._tabs.addTab(self._build_display_tab(), "Flight")

        self._tabs.currentChanged.connect(self._on_tab_changed)

    @staticmethod
    def _mute_cli_flags(tab: QWidget) -> None:
        """Render the '(--flag unit)' part of form labels in a muted colour so the label itself reads first."""
        import re
        for lbl in tab.findChildren(QLabel):
            m = re.fullmatch(r"(.*?)\s*\((--[^)]*)\):?", lbl.text())
            if m and lbl.text().endswith(":"):
                lbl.setTextFormat(Qt.RichText)
                lbl.setText(f"{m.group(1)} <span style='color:#6B747D; font-size:11px'>{m.group(2)}</span>")

    def _on_tab_changed(self, index: int) -> None:
        self._update_stream_flags()

    def _update_stream_flags(self) -> None:
        """Decode camera frames only while the display tab (and, for Gazebo, the 3D view) is visible."""
        display = self._tabs.currentIndex() == 2 and not self.isMinimized()
        self._ros_bridge.set_stream_enabled("camera", display)
        self._ros_bridge.set_stream_enabled("sim", display and self._sim_widget.is_3d_view())

    def changeEvent(self, event) -> None:
        super().changeEvent(event)
        if hasattr(self, "_sim_widget"):
            self._update_stream_flags()

    def _all_ids(self) -> List[int]:
        return sorted([d.aruco_id for d in self._real_drones] + [d.aruco_id for d in self._virtual_drones])

    def _build_setup_tab(self) -> QWidget:
        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        container = QWidget()
        scroll.setWidget(container)
        layout = QVBoxLayout(container)
        layout.setSpacing(10)

        # Fleet counts + Arena markers row
        top_row = QHBoxLayout()

        fleet_box = QGroupBox("Fleet size")
        fleet_form = QFormLayout(fleet_box)
        self._real_count_spin = QSpinBox()
        self._real_count_spin.setRange(REAL_DRONE_MIN, REAL_DRONE_MAX)
        self._real_count_spin.setValue(len(self._real_drones))
        self._real_count_spin.valueChanged.connect(self._on_real_count_changed)
        fleet_form.addRow("Real Drones (0 - 4):", self._real_count_spin)

        self._virtual_count_spin = QSpinBox()
        self._virtual_count_spin.setRange(VIRTUAL_DRONE_MIN, VIRTUAL_DRONE_MAX)
        self._virtual_count_spin.setValue(len(self._virtual_drones))
        self._virtual_count_spin.valueChanged.connect(self._on_virtual_count_changed)
        fleet_form.addRow("Virtual Drones (0 - 6):", self._virtual_count_spin)

        self._total_drones_lbl = QLabel()
        fleet_form.addRow("Total Swarm:", self._total_drones_lbl)
        top_row.addWidget(fleet_box, stretch=1)

        arena_box = QGroupBox("Arena floor markers (reserved)")
        arena_layout = QVBoxLayout(arena_box)
        arena_hint = QLabel(
            "Marker IDs used at the arena corners cannot be assigned to any real or virtual drone:"
        )
        arena_hint.setWordWrap(True)
        arena_hint.setStyleSheet("color:#8B949E; font-size:12px;")
        arena_layout.addWidget(arena_hint)
        self._arena_markers_edit = QLineEdit(", ".join(str(m) for m in self._arena_markers))
        self._arena_markers_edit.textChanged.connect(self._on_arena_markers_changed)
        arena_layout.addWidget(self._arena_markers_edit)
        top_row.addWidget(arena_box, stretch=1)

        yaml_box = QGroupBox("Launch && YAML settings")
        yaml_form = QFormLayout(yaml_box)
        self._cam_dev_edit = QLineEdit(self._launch_cfg.camera_device)
        yaml_form.addRow("Camera Device:", self._cam_dev_edit)

        self._seed_spin = QSpinBox()
        self._seed_spin.setRange(-1, 999999)
        self._seed_spin.setValue(self._launch_cfg.spawn_seed)
        yaml_form.addRow("Spawn Seed (-1 = random):", self._seed_spin)

        self._gz_gui_check = QCheckBox("Open Gazebo 3D GUI window")
        self._gz_gui_check.setChecked(self._launch_cfg.gui)
        yaml_form.addRow("", self._gz_gui_check)

        self._cam_win_check = QCheckBox("Open separate OpenCV camera window")
        self._cam_win_check.setChecked(self._launch_cfg.camera_window)
        yaml_form.addRow("", self._cam_win_check)
        top_row.addWidget(yaml_box, stretch=1)

        layout.addLayout(top_row)

        # Tables row: Real Drones (with IP + ArUco ID) and Virtual Drones (ArUco ID only, no IP)
        tables_row = QHBoxLayout()

        real_box = QGroupBox("Real drones (IP address && ArUco ID)")
        real_v = QVBoxLayout(real_box)
        self._real_table = QTableWidget(0, 5)
        self._real_table.setHorizontalHeaderLabels(["Drone", "ArUco ID", "IP Address", "Port", "Status"])
        self._real_table.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        self._real_table.setAlternatingRowColors(True)
        real_v.addWidget(self._real_table)
        tables_row.addWidget(real_box, stretch=3)

        virt_box = QGroupBox("Virtual drones (ArUco ID only, no IP)")
        virt_v = QVBoxLayout(virt_box)
        self._virtual_table = QTableWidget(0, 4)
        self._virtual_table.setHorizontalHeaderLabels(["Drone", "ArUco ID", "SITL Port", "Status"])
        self._virtual_table.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        self._virtual_table.setAlternatingRowColors(True)
        virt_v.addWidget(self._virtual_table)
        tables_row.addWidget(virt_box, stretch=2)

        tables_row.setAlignment(Qt.AlignTop)
        layout.addLayout(tables_row)
        layout.addStretch(1)

        # Validation banner + YAML Save / Next buttons
        self._validation_banner = QLabel()
        self._validation_banner.setWordWrap(True)
        self._validation_banner.setStyleSheet("padding:8px 12px; border-radius:3px; font-weight:600;")
        layout.addWidget(self._validation_banner)

        btn_row = QHBoxLayout()
        save_yaml_btn = QPushButton("Save to YAML")
        save_yaml_btn.setStyleSheet(f"QPushButton {{background-color:{DRONA_BLUE}; border-color:{DRONA_BLUE};}} "
            "QPushButton:disabled {background-color:#14171A; color:#556069; border-color:#22282D;}")
        save_yaml_btn.clicked.connect(self._on_save_yamls)
        btn_row.addWidget(save_yaml_btn)

        reload_yaml_btn = QPushButton("Reload from YAML")
        reload_yaml_btn.clicked.connect(self._on_reload_yamls)
        btn_row.addWidget(reload_yaml_btn)

        btn_row.addStretch()
        layout.addLayout(btn_row)

        return scroll

    def _build_mission_tab(self) -> QWidget:
        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        container = QWidget()
        scroll.setWidget(container)
        layout = QVBoxLayout(container)
        layout.setSpacing(10)

        top_grid = QHBoxLayout()

        # Formation & De-confliction
        form_box = QGroupBox("Formation && trajectory")
        f_layout = QFormLayout(form_box)

        self._task_combo = QComboBox()
        for task, label in MISSION_TASKS.items():
            self._task_combo.addItem(f"{label} (--task {task})", task)
        self._task_combo.currentIndexChanged.connect(self._on_mission_param_changed)
        f_layout.addRow("Formation:", self._task_combo)

        self._circle_radius_spin = self._make_dspin(0.0, 20.0, 0.01, 2)
        self._circle_radius_spin.setSpecialValueText("Auto")
        self._circle_radius_spin.setToolTip("Horizontal radius. Auto uses the planner's arena and clearance settings.")
        f_layout.addRow("Circle radius (m):", self._circle_radius_spin)

        self._line_spacing_spin = self._make_dspin(0.0, 20.0, 0.01, 2)
        self._line_spacing_spin.setSpecialValueText("Auto")
        self._line_spacing_spin.setToolTip("Horizontal distance between adjacent line slots.")
        f_layout.addRow("Line spacing (m):", self._line_spacing_spin)

        self._method_combo = QComboBox()
        self._method_combo.addItem("Method 2: Z-Slice (Default)", 2)
        self._method_combo.addItem("Method 1: Sequential", 1)
        self._method_combo.addItem("Method 3: Snake", 3)
        self._method_combo.currentIndexChanged.connect(self._on_mission_param_changed)
        f_layout.addRow("De-confliction:", self._method_combo)

        self._alt_spin = self._make_dspin(0.1, 3.0, 0.05, 2)
        f_layout.addRow("Takeoff / base alt (--alt m):", self._alt_spin)

        self._wave_alt_spin = self._make_dspin(0.1, 3.0, 0.05, 2)
        f_layout.addRow("Wave / formation alt (--wave-alt m):", self._wave_alt_spin)

        self._wave_amp_spin = self._make_dspin(0.0, 1.0, 0.05, 2)
        f_layout.addRow("Wave amplitude (--wave-amp m):", self._wave_amp_spin)

        self._wave_dur_spin = self._make_dspin(1.0, 120.0, 1.0, 1)
        f_layout.addRow("Wave duration (--wave-dur s):", self._wave_dur_spin)

        self._hold_dur_spin = self._make_dspin(0.0, 120.0, 1.0, 1)
        f_layout.addRow("Hold duration (--hold-dur s):", self._hold_dur_spin)

        self._time_scale_spin = self._make_dspin(1.0, 5.0, 0.1, 2)
        f_layout.addRow("Time scale (--time-scale):", self._time_scale_spin)

        top_grid.addWidget(form_box, stretch=1)

        # Arena & Safety parameters
        arena_box = QGroupBox("Arena, safety && geofence")
        a_layout = QFormLayout(arena_box)

        center_row = QHBoxLayout()
        self._center_x_spin = self._make_dspin(-10.0, 10.0, 0.1, 2)
        self._center_y_spin = self._make_dspin(-10.0, 10.0, 0.1, 2)
        center_row.addWidget(QLabel("X:"))
        center_row.addWidget(self._center_x_spin)
        center_row.addWidget(QLabel("Y:"))
        center_row.addWidget(self._center_y_spin)
        a_layout.addRow("Arena center (--arena-center m):", center_row)

        self._arena_size_spin = self._make_dspin(0.5, 20.0, 0.1, 2)
        a_layout.addRow("Arena size (--arena-size m):", self._arena_size_spin)

        self._ceiling_spin = self._make_dspin(1.0, 10.0, 0.05, 3)
        a_layout.addRow("Ceiling (--ceiling m):", self._ceiling_spin)

        self._d_safe_spin = self._make_dspin(0.1, 2.0, 0.05, 2)
        a_layout.addRow("Min separation (--d-safe m):", self._d_safe_spin)

        self._clearance_spin = self._make_dspin(0.0, 1.0, 0.05, 2)
        a_layout.addRow("Planning clearance (m):", self._clearance_spin)

        self._slack_spin = self._make_dspin(0.0, 0.5, 0.05, 2)
        a_layout.addRow("Proximity slack (m):", self._slack_spin)

        self._acquire_spin = self._make_dspin(5.0, 120.0, 5.0, 1)
        a_layout.addRow("Acquire timeout (s):", self._acquire_spin)

        gf_row = QHBoxLayout()
        self._geofence_edit = QLineEdit()
        self._geofence_edit.textChanged.connect(self._on_mission_param_changed)
        gf_browse = QPushButton("Browse")
        gf_browse.clicked.connect(self._browse_geofence)
        gf_row.addWidget(self._geofence_edit, stretch=1)
        gf_row.addWidget(gf_browse)
        a_layout.addRow("Geofence YAML (--geofence):", gf_row)

        self._req_safety_chk = QCheckBox("Require safety monitor (--require-safety)")
        self._req_safety_chk.stateChanged.connect(self._on_mission_param_changed)
        a_layout.addRow("", self._req_safety_chk)

        self._req_pads_chk = QCheckBox("Require pad poses && floor lock (--require-pad-poses)")
        self._req_pads_chk.stateChanged.connect(self._on_mission_param_changed)
        a_layout.addRow("", self._req_pads_chk)

        self._sim_time_chk = QCheckBox("Use sim time (--use-sim-time)")
        self._sim_time_chk.stateChanged.connect(self._on_mission_param_changed)
        a_layout.addRow("", self._sim_time_chk)

        self._wait_start_chk = QCheckBox("Wait for takeoff confirmation (--wait-start)")
        self._wait_start_chk.setToolTip("After preflight the mission holds on the pads until Confirm Takeoff")
        self._wait_start_chk.stateChanged.connect(self._on_mission_param_changed)
        a_layout.addRow("", self._wait_start_chk)

        top_grid.addWidget(arena_box, stretch=1)
        layout.addLayout(top_grid)

        safety_box = QGroupBox("Safety monitor")
        safety_layout = QGridLayout(safety_box)
        self._safety_fields = {}
        for index, (name, label) in enumerate((
            ("critical_land_dist", "Emergency land at or below (m)"),
            ("freeze_dist", "Repel below (m)"),
            ("max_sep_dist", "Start attraction at (m)"),
            ("cohesion_release_dist", "Stop attraction at (m)"),
        )):
            field = self._make_dspin(0.01, 20.0, 0.01, 2, self._on_safety_settings_changed)
            field.setToolTip(name)
            self._safety_fields[name] = field
            row, col = divmod(index, 2)
            safety_layout.addWidget(QLabel(label), row, 2 * col)
            safety_layout.addWidget(field, row, 2 * col + 1)
        self._safety_settings_msg = QLabel()
        self._safety_settings_msg.setWordWrap(True)
        safety_layout.addWidget(self._safety_settings_msg, 2, 0, 1, 4)
        layout.addWidget(safety_box)

        # Command Preview
        cmd_box = QGroupBox("Mission command")
        cmd_v = QVBoxLayout(cmd_box)
        self._cmd_preview = QLineEdit()
        self._cmd_preview.setReadOnly(True)
        self._cmd_preview.setFont(QFont("Monospace", 10))
        cmd_v.addWidget(self._cmd_preview)
        layout.addWidget(cmd_box)
        layout.addStretch(1)

        btn_row = QHBoxLayout()
        reset_btn = QPushButton("Reset to defaults")
        reset_btn.clicked.connect(self._reset_mission_defaults)
        btn_row.addWidget(reset_btn)
        btn_row.addStretch()

        layout.addLayout(btn_row)

        return scroll

    def _build_display_tab(self) -> QWidget:
        widget = QWidget()
        layout = QVBoxLayout(widget)
        layout.setSpacing(8)

        # Control Bar
        ctrl = QHBoxLayout()
        self._launch_btn = QPushButton("Launch stack")
        self._launch_btn.setStyleSheet(f"QPushButton {{background-color:{DRONA_BLUE}; border-color:{DRONA_BLUE}; padding:8px 16px;}} "
            "QPushButton:disabled {background-color:#14171A; color:#556069; border-color:#22282D;}")
        self._launch_btn.clicked.connect(self._start_stack)
        ctrl.addWidget(self._launch_btn)

        self._stop_stack_btn = QPushButton("Stop stack")
        self._stop_stack_btn.setEnabled(False)
        self._stop_stack_btn.clicked.connect(lambda: self._stop_stack())
        ctrl.addWidget(self._stop_stack_btn)

        ctrl.addSpacing(12)

        self._start_mission_btn = QPushButton("Start mission")
        self._start_mission_btn.setStyleSheet("QPushButton {background-color:#2F6B45; border-color:#3E8A5A; padding:8px 16px;} "
            "QPushButton:disabled {background-color:#14171A; color:#556069; border-color:#22282D;}")
        self._start_mission_btn.clicked.connect(self._start_mission)
        ctrl.addWidget(self._start_mission_btn)

        self._takeoff_btn = QPushButton("Confirm takeoff")
        self._takeoff_btn.setToolTip("Enabled once the mission reports READY (preflight passed); calls /swarm/start")
        self._takeoff_btn.setStyleSheet("QPushButton {background-color:#2B6A68; border-color:#3A8A87; padding:8px 14px;} "
            "QPushButton:disabled {background-color:#14171A; color:#556069; border-color:#22282D;}")
        self._takeoff_btn.setEnabled(False)
        self._takeoff_btn.clicked.connect(self._confirm_takeoff)
        ctrl.addWidget(self._takeoff_btn)

        self._flight_report_btn = QPushButton("Flight report")
        self._flight_report_btn.setToolTip(
            "Tracking error (same-instant and lag-compensated), noise, MSP link and separation. "
            "Saved after every mission to <run dir>/flight_reports/mission_NNN")
        self._flight_report_btn.setEnabled(False)
        self._flight_report_btn.clicked.connect(self._show_flight_report)
        ctrl.addWidget(self._flight_report_btn)

        ctrl.addStretch()

        self._land_btn = QPushButton("Land all")
        self._land_btn.setToolTip("Ctrl+Shift+L. Stops the mission (/swarm/land) and lands every drone directly, "
                                  "re-sending until each reports IDLE")
        self._land_btn.setStyleSheet("QPushButton {background-color:#8A5A1C; border-color:#A8741F; padding:10px 28px; font-weight:600;} "
            "QPushButton:disabled {background-color:#14171A; color:#556069; border-color:#22282D;}")
        self._land_btn.setMinimumWidth(140)
        self._land_btn.setShortcut("Ctrl+Shift+L")
        self._land_btn.clicked.connect(lambda: self._land_all())
        ctrl.addWidget(self._land_btn)
        ctrl.addSpacing(36)

        self._disarm_btn = QPushButton("Emergency disarm")
        self._disarm_btn.setStyleSheet("QPushButton {background-color:#8E3430; border-color:#B04842; padding:10px 28px; font-weight:700;} "
            "QPushButton:disabled {background-color:#14171A; color:#556069; border-color:#22282D;}")
        self._disarm_btn.setMinimumWidth(180)
        self._disarm_btn.clicked.connect(self._disarm_all)
        ctrl.addWidget(self._disarm_btn)

        layout.addLayout(ctrl)

        # Run / safety status: separation monitor state, mission phase, operator command progress
        status_row = QHBoxLayout()
        self._phase_lbl = self._header_phase_lbl  # single phase indicator, lives in the header
        self._preflight_lbl = QLabel("Preflight: --")
        self._preflight_lbl.setTextFormat(Qt.RichText)
        self._preflight_lbl.setStyleSheet("padding:6px 10px; background:#1B1F23; border:1px solid #2F363D; border-radius:3px;")
        status_row.addWidget(self._preflight_lbl, stretch=1)
        self._clock_lbl = QLabel("T+ --:--")
        self._clock_lbl.setFont(QFont("Monospace", 10))
        self._clock_lbl.setStyleSheet("color:#B4BBC3; padding:0 8px;")
        status_row.addWidget(self._clock_lbl)
        self._run_lbl = QLabel("Run dir: --")
        self._run_lbl.hide()  # run dir is shown as a tooltip on the mission clock instead
        layout.addLayout(status_row)
        self._style_safety(WARN, "Separation monitor: no data")

        # Main vertical splitter: Top (Camera + Sim World) / Bottom (Telemetry + Terminal)
        v_split = QSplitter(Qt.Vertical)

        top_split = QSplitter(Qt.Horizontal)
        self._camera_widget = CameraViewWidget()
        self._sim_widget = SimWorldWidget()
        top_split.addWidget(self._camera_widget)
        top_split.addWidget(self._sim_widget)
        top_split.setSizes([640, 640])
        v_split.addWidget(top_split)

        bottom_split = QSplitter(Qt.Horizontal)

        # Drone status table
        status_wrap = QWidget()
        status_l = QVBoxLayout(status_wrap)
        status_l.setContentsMargins(0, 0, 0, 0)
        status_l.setSpacing(4)
        status_l.addWidget(QLabel("<b>Drone status &amp; telemetry</b>"))
        self._status_table = QTableWidget(0, len(self.STATUS_COLUMNS))
        self._status_table.setHorizontalHeaderLabels(self.STATUS_COLUMNS)
        self._status_table.horizontalHeaderItem(3).setToolTip(
            "MSP link: baseline reply time, MSP_STATUS age, and lost replies / skipped polls in the last 5 s")
        self._status_table.horizontalHeader().setSectionResizeMode(QHeaderView.ResizeToContents)
        self._status_table.horizontalHeader().setStretchLastSection(True)
        self._status_table.setAlternatingRowColors(True)
        self._status_table.setContextMenuPolicy(Qt.CustomContextMenu)
        self._status_table.customContextMenuRequested.connect(self._status_table_menu)
        status_l.addWidget(self._status_table)
        bottom_split.addWidget(status_wrap)

        self._terminal_widget = TerminalLogWidget()
        bottom_split.addWidget(self._terminal_widget)
        bottom_split.setSizes([720, 560])
        v_split.addWidget(bottom_split)

        v_split.setSizes([430, 310])
        layout.addWidget(v_split, stretch=1)
        return widget

    def _make_dspin(self, lo: float, hi: float, step: float, decimals: int, on_change=None) -> QDoubleSpinBox:
        s = QDoubleSpinBox()
        s.setRange(lo, hi)
        s.setSingleStep(step)
        s.setDecimals(decimals)
        s.valueChanged.connect(on_change or self._on_mission_param_changed)
        return s

    # --------------------------------------------------------- Setup Tab logic
    @staticmethod
    def _fit_table(table: QTableWidget) -> None:
        """Size a table to its rows (with a small floor) instead of stretching over the page."""
        rows = max(table.rowCount(), 2)
        h = table.horizontalHeader().height() + sum(table.rowHeight(r) for r in range(table.rowCount()))
        h += (rows - table.rowCount()) * 30 + 6
        table.setFixedHeight(h)

    def _populate_setup_tables(self) -> None:
        self._suppress_table_signals = True
        try:
            # Real drones table
            self._real_table.setRowCount(len(self._real_drones))
            for row, d in enumerate(self._real_drones):
                name_item = QTableWidgetItem(f"/pluto_{d.aruco_id}")
                name_item.setFlags(name_item.flags() & ~Qt.ItemIsEditable)
                self._real_table.setItem(row, 0, name_item)

                id_spin = QSpinBox()
                id_spin.setRange(ARUCO_ID_MIN, ARUCO_ID_MAX)
                id_spin.setValue(d.aruco_id)
                id_spin.valueChanged.connect(lambda val, r=row: self._on_real_id_edited(r, val))
                self._real_table.setCellWidget(row, 1, id_spin)

                ip_edit = QLineEdit(d.ip)
                ip_edit.textChanged.connect(lambda val, r=row: self._on_real_ip_edited(r, val))
                self._real_table.setCellWidget(row, 2, ip_edit)

                port_spin = QSpinBox()
                port_spin.setRange(1, 65535)
                port_spin.setValue(d.port)
                port_spin.valueChanged.connect(lambda val, r=row: self._on_real_port_edited(r, val))
                self._real_table.setCellWidget(row, 3, port_spin)

                st_item = QTableWidgetItem("OK")
                st_item.setFlags(st_item.flags() & ~Qt.ItemIsEditable)
                self._real_table.setItem(row, 4, st_item)

            # Virtual drones table
            self._virtual_table.setRowCount(len(self._virtual_drones))
            for row, d in enumerate(self._virtual_drones):
                name_item = QTableWidgetItem(f"/pluto_{d.aruco_id}")
                name_item.setFlags(name_item.flags() & ~Qt.ItemIsEditable)
                self._virtual_table.setItem(row, 0, name_item)

                id_spin = QSpinBox()
                id_spin.setRange(ARUCO_ID_MIN, ARUCO_ID_MAX)
                id_spin.setValue(d.aruco_id)
                id_spin.valueChanged.connect(lambda val, r=row: self._on_virtual_id_edited(r, val))
                self._virtual_table.setCellWidget(row, 1, id_spin)

                port_item = QTableWidgetItem(str(5760 + d.aruco_id))
                port_item.setFlags(port_item.flags() & ~Qt.ItemIsEditable)
                self._virtual_table.setItem(row, 2, port_item)

                st_item = QTableWidgetItem("OK")
                st_item.setFlags(st_item.flags() & ~Qt.ItemIsEditable)
                self._virtual_table.setItem(row, 3, st_item)
        finally:
            self._suppress_table_signals = False
        self._fit_table(self._real_table)
        self._fit_table(self._virtual_table)

    def _on_real_count_changed(self, count: int) -> None:
        while len(self._real_drones) < count:
            used = {d.aruco_id for d in self._real_drones} | {d.aruco_id for d in self._virtual_drones}
            nid = suggest_next_free_id(used, set(self._arena_markers))
            ip_last = 101 + len(self._real_drones)
            self._real_drones.append(RealDroneConfig(aruco_id=nid, ip=f"192.168.0.{ip_last}", port=23))
        if len(self._real_drones) > count:
            self._real_drones = self._real_drones[:count]
        self._populate_setup_tables()
        self._validate_and_refresh()

    def _on_virtual_count_changed(self, count: int) -> None:
        while len(self._virtual_drones) < count:
            used = {d.aruco_id for d in self._real_drones} | {d.aruco_id for d in self._virtual_drones}
            nid = suggest_next_free_id(used, set(self._arena_markers))
            self._virtual_drones.append(VirtualDroneConfig(aruco_id=nid))
        if len(self._virtual_drones) > count:
            self._virtual_drones = self._virtual_drones[:count]
        self._populate_setup_tables()
        self._validate_and_refresh()

    def _on_real_id_edited(self, row: int, val: int) -> None:
        if self._suppress_table_signals or row >= len(self._real_drones):
            return
        self._real_drones[row].aruco_id = int(val)
        self._real_table.item(row, 0).setText(f"/pluto_{val}")
        self._validate_and_refresh()

    def _on_real_ip_edited(self, row: int, val: str) -> None:
        if self._suppress_table_signals or row >= len(self._real_drones):
            return
        self._real_drones[row].ip = val.strip()
        self._validate_and_refresh()

    def _on_real_port_edited(self, row: int, val: int) -> None:
        if self._suppress_table_signals or row >= len(self._real_drones):
            return
        self._real_drones[row].port = int(val)
        self._validate_and_refresh()

    def _on_virtual_id_edited(self, row: int, val: int) -> None:
        if self._suppress_table_signals or row >= len(self._virtual_drones):
            return
        self._virtual_drones[row].aruco_id = int(val)
        self._virtual_table.item(row, 0).setText(f"/pluto_{val}")
        self._virtual_table.item(row, 2).setText(str(5760 + int(val)))
        self._validate_and_refresh()

    def _on_arena_markers_changed(self, text: str) -> None:
        parsed = []
        for part in text.replace(";", ",").split(","):
            part = part.strip()
            if part:
                try:
                    parsed.append(int(part))
                except ValueError:
                    pass
        self._arena_markers = parsed
        self._validate_and_refresh()

    def _validate_and_refresh(self) -> bool:
        total = len(self._real_drones) + len(self._virtual_drones)
        self._total_drones_lbl.setText(
            f"<b>{total}</b> ({len(self._real_drones)} real + {len(self._virtual_drones)} virtual)"
        )
        ok, errors = validate_fleet(self._real_drones, self._virtual_drones, self._arena_markers)

        arena_set = set(self._arena_markers)
        all_ids = [d.aruco_id for d in self._real_drones] + [d.aruco_id for d in self._virtual_drones]

        for row, d in enumerate(self._real_drones):
            msg = "OK"
            if d.aruco_id in arena_set:
                msg = f"ID {d.aruco_id} used in arena!"
            elif all_ids.count(d.aruco_id) > 1:
                msg = f"Duplicate ID {d.aruco_id}"
            elif not is_valid_ipv4(d.ip):
                msg = "Invalid IP"
            item = self._real_table.item(row, 4)
            if item:
                item.setText(msg)
                item.setForeground(QColor("#5FB37C" if msg == "OK" else "#D9605A"))

        for row, d in enumerate(self._virtual_drones):
            msg = "OK"
            if d.aruco_id in arena_set:
                msg = f"ID {d.aruco_id} used in arena!"
            elif all_ids.count(d.aruco_id) > 1:
                msg = f"Duplicate ID {d.aruco_id}"
            item = self._virtual_table.item(row, 3)
            if item:
                item.setText(msg)
                item.setForeground(QColor("#5FB37C" if msg == "OK" else "#D9605A"))

        if ok:
            self._validation_banner.setText(
                f"Configuration valid: {len(self._real_drones)} real + {len(self._virtual_drones)} virtual drones. "
                f"Arena markers {self._arena_markers} are excluded."
            )
            self._validation_banner.setStyleSheet(
                "background:#1F3D2B; color:#BFE3CC; padding:8px 12px; border-radius:3px; font-weight:600;"
            )
        else:
            self._validation_banner.setText("Configuration issues:\n• " + "\n• ".join(errors))
            self._validation_banner.setStyleSheet(
                "background:#4A2321; color:#EBC1BE; padding:8px 12px; border-radius:3px; font-weight:600;"
            )

        self._fleet_ok = ok
        # Re-apply the "pad poses only with a real drone" rule from _on_mission_param_changed on every
        # fleet change: dropping to 0 real drones must also drop --require-pad-poses, or the all-virtual
        # mission waits for a floor lock nothing publishes and aborts.
        self._mission_cfg.require_pad_poses = self._req_pads_chk.isChecked() and len(self._real_drones) > 0
        self._mission_cfg.use_sim_time = self._sim_time_chk.isChecked() or len(self._real_drones) == 0
        self._refresh_buttons()
        self._update_command_preview()
        self._ros_bridge.update_drone_ids(all_ids)
        self._sim_widget.canvas.configure(
            self._mission_cfg.arena_size,
            (self._mission_cfg.arena_center_x, self._mission_cfg.arena_center_y),
            [d.aruco_id for d in self._real_drones],
            [d.aruco_id for d in self._virtual_drones],
            self._arena_markers,
            self._mission_cfg.task,
            circle_radius=self._mission_cfg.circle_radius,
            line_spacing=self._mission_cfg.line_spacing,
        )
        self._refresh_status_table()
        return ok

    def _sync_launch_cfg_from_ui(self) -> None:
        self._launch_cfg.camera_device = self._cam_dev_edit.text().strip() or "/dev/video0"
        self._launch_cfg.spawn_seed = self._seed_spin.value()
        self._launch_cfg.gui = self._gz_gui_check.isChecked()
        self._launch_cfg.camera_window = self._cam_win_check.isChecked()
        self._launch_cfg.takeoff_altitude = self._mission_cfg.alt

    def _on_save_yamls(self) -> None:
        valid = self._validate_and_refresh()
        error = self._thresholds.validation_error()
        if not valid or error:
            QMessageBox.warning(self, "Invalid Configuration", error or "Fix configuration errors before saving YAML files.")
            return
        self._sync_launch_cfg_from_ui()
        written = write_configured_yamls(
            None, self._paths, self._real_drones, self._virtual_drones, self._arena_markers, self._launch_cfg,
            safety_thresholds=self._thresholds, mission=self._mission_cfg,
        )
        self._terminal_widget.append_line("GCS", f"[OK] Saved YAML files: {list(written.values())}")
        QMessageBox.information(self, "Saved", "YAML configuration files updated successfully.")

    def _on_reload_yamls(self) -> None:
        (
            self._real_drones,
            self._virtual_drones,
            self._arena_markers,
            self._launch_cfg,
            saved_mission,
        ) = load_initial_state(self._paths)
        self._real_count_spin.setValue(len(self._real_drones))
        self._virtual_count_spin.setValue(len(self._virtual_drones))
        self._arena_markers_edit.setText(", ".join(str(m) for m in self._arena_markers))
        self._cam_dev_edit.setText(self._launch_cfg.camera_device)
        self._seed_spin.setValue(self._launch_cfg.spawn_seed)
        if not self._stack_running() and not self._mission_running():
            self._thresholds = load_safety_thresholds(self._paths)
            self._load_safety_fields()
        if not self._mission_running():
            self._circle_radius_spin.setValue(saved_mission.circle_radius or 0.0)
            self._line_spacing_spin.setValue(saved_mission.line_spacing or 0.0)
        self._populate_setup_tables()
        self._validate_and_refresh()

    # ------------------------------------------------------- Mission Tab logic
    def _load_safety_fields(self) -> None:
        for name, field in self._safety_fields.items():
            previous = field.blockSignals(True)
            field.setValue(getattr(self._thresholds, name))
            field.blockSignals(previous)
        self._sim_widget.canvas.set_thresholds(self._thresholds)

    def _on_safety_settings_changed(self) -> None:
        values = {name: field.value() for name, field in self._safety_fields.items()}
        if values["freeze_dist"] != self._thresholds.freeze_dist:
            values["release_dist"] = values["freeze_dist"]
        self._thresholds = replace(self._thresholds, **values)
        self._sim_widget.canvas.set_thresholds(self._thresholds)
        self._update_command_preview()
        self._refresh_buttons()

    def _load_mission_fields(self) -> None:
        m = self._mission_cfg
        widgets = [
            self._task_combo, self._method_combo, self._circle_radius_spin, self._line_spacing_spin,
            self._alt_spin, self._wave_alt_spin,
            self._wave_amp_spin, self._wave_dur_spin, self._hold_dur_spin, self._time_scale_spin,
            self._center_x_spin, self._center_y_spin, self._arena_size_spin, self._ceiling_spin,
            self._d_safe_spin, self._clearance_spin, self._slack_spin, self._acquire_spin,
            self._geofence_edit, self._req_safety_chk, self._req_pads_chk, self._sim_time_chk,
            self._wait_start_chk,
        ]
        for w in widgets:
            w.blockSignals(True)
        try:
            idx = self._task_combo.findData(m.task)
            self._task_combo.setCurrentIndex(idx if idx >= 0 else 0)
            idx = self._method_combo.findData(m.method)
            if idx >= 0:
                self._method_combo.setCurrentIndex(idx)
            self._circle_radius_spin.setValue(m.circle_radius or 0.0)
            self._line_spacing_spin.setValue(m.line_spacing or 0.0)
            self._alt_spin.setValue(m.alt)
            self._wave_alt_spin.setValue(m.wave_alt)
            self._wave_amp_spin.setValue(m.wave_amp)
            self._wave_dur_spin.setValue(m.wave_dur)
            self._hold_dur_spin.setValue(m.hold_dur)
            self._time_scale_spin.setValue(m.time_scale)
            self._center_x_spin.setValue(m.arena_center_x)
            self._center_y_spin.setValue(m.arena_center_y)
            self._arena_size_spin.setValue(m.arena_size)
            self._ceiling_spin.setValue(m.ceiling)
            self._d_safe_spin.setValue(m.d_safe)
            self._clearance_spin.setValue(m.planning_clearance)
            self._slack_spin.setValue(m.proximity_slack)
            self._acquire_spin.setValue(m.acquire_timeout)
            self._geofence_edit.setText(m.geofence)
            self._req_safety_chk.setChecked(m.require_safety)
            # Without a real drone the box has no effect; keep it checked so adding one re-arms pad checks.
            self._req_pads_chk.setChecked(m.require_pad_poses or not self._real_drones)
            if self._real_drones:
                self._sim_time_chk.setChecked(m.use_sim_time)
            self._wait_start_chk.setChecked(m.wait_start)
        finally:
            for w in widgets:
                w.blockSignals(False)
        self._update_command_preview()

    def _on_mission_param_changed(self) -> None:
        m = self._mission_cfg
        m.task = str(self._task_combo.currentData())
        m.method = int(self._method_combo.currentData())
        m.circle_radius = self._circle_radius_spin.value() or None
        m.line_spacing = self._line_spacing_spin.value() or None
        m.alt = self._alt_spin.value()
        m.wave_alt = self._wave_alt_spin.value()
        m.wave_amp = self._wave_amp_spin.value()
        m.wave_dur = self._wave_dur_spin.value()
        m.hold_dur = self._hold_dur_spin.value()
        m.time_scale = self._time_scale_spin.value()
        m.arena_center_x = self._center_x_spin.value()
        m.arena_center_y = self._center_y_spin.value()
        m.arena_size = self._arena_size_spin.value()
        m.ceiling = self._ceiling_spin.value()
        m.d_safe = self._d_safe_spin.value()
        m.planning_clearance = self._clearance_spin.value()
        m.proximity_slack = self._slack_spin.value()
        m.acquire_timeout = self._acquire_spin.value()
        m.geofence = self._geofence_edit.text().strip()
        self._refresh_fence_overlay()
        m.require_safety = self._req_safety_chk.isChecked()
        # Both real-only/hybrid (physical RunCam) and virtual-only (simulated Gazebo RunCam) publish
        # /ceiling_camera/floor_locked and /pluto_N/camera_pose.
        m.require_pad_poses = self._req_pads_chk.isChecked()
        m.use_sim_time = self._sim_time_chk.isChecked() or len(self._real_drones) == 0
        m.wait_start = self._wait_start_chk.isChecked()
        self._update_command_preview()
        self._refresh_buttons()
        self._sim_widget.canvas.configure(
            m.arena_size,
            (m.arena_center_x, m.arena_center_y),
            [d.aruco_id for d in self._real_drones],
            [d.aruco_id for d in self._virtual_drones],
            self._arena_markers,
            m.task,
            circle_radius=m.circle_radius,
            line_spacing=m.line_spacing,
        )

    def _refresh_fence_overlay(self) -> None:
        """Load the configured geofence for the 2D tactical map (silently none if unreadable)."""
        fence = None
        try:
            from pluto_rc_interface import geofence as _geofence
            path = self._mission_cfg.geofence.strip()
            fence = _geofence.load(path) if path else None
        except Exception:
            fence = None
        self._sim_widget.canvas.set_geofence(fence, self._mission_cfg.alt)

    def _reset_mission_defaults(self) -> None:
        self._mission_cfg = MissionConfig(
            geofence=str(self._paths["geofence"]),
            require_pad_poses=True,
        )
        self._load_mission_fields()
        self._on_mission_param_changed()

    def _browse_geofence(self) -> None:
        path, _ = QFileDialog.getOpenFileName(
            self, "Select Geofence YAML", str(self._paths["geofence"].parent), "YAML (*.yaml *.yml)"
        )
        if path:
            self._geofence_edit.setText(path)

    def _update_command_preview(self) -> None:
        all_ids = sorted(
            [d.aruco_id for d in self._real_drones] + [d.aruco_id for d in self._virtual_drones]
        )
        cmd = build_mission_cmd(all_ids, self._mission_cfg, self._thresholds)
        self._cmd_preview.setText(" ".join(cmd))

    # ---------------------------------------------------- Process & Flight ops
    # The stack and the mission run detached (own session, output to <run dir>/<name>.log): closing or
    # crashing the GUI cannot kill them, and a restarted GUI can re-attach (see _offer_reattach).
    STACK_STOP_GRACE_S = 15.0

    def _stack_running(self) -> bool:
        return self._stack is not None and self._stack.running()

    def _mission_running(self) -> bool:
        return self._mission is not None and self._mission.running()

    def _ensure_run_dir(self, fresh: bool = False) -> Path:
        if self._run_dir is None or fresh:
            self._run_dir = new_run_dir()
            self._run_lbl.setText(f"Run dir: {self._run_dir}")
            self._log("GCS", f"Run directory: {self._run_dir}")
        return self._run_dir

    def _save_session(self) -> None:
        if self._run_dir is None:
            return
        procs = {name: p for name, p in (("stack", self._stack), ("mission", self._mission)) if p is not None}
        try:
            save_session(self._run_dir, procs, {"drone_ids": self._all_ids()})
        except OSError as exc:
            self._log("GCS", f"WARN: could not save session file: {exc}")

    def _log(self, source: str, line: str) -> None:
        self._terminal_widget.append_line(source, line)
        if self._run_dir is not None and source == "GCS":
            try:
                with open(self._run_dir / "gcs.log", "a", encoding="utf-8") as f:
                    f.write(f"{datetime.now().isoformat(timespec='seconds')} {line}\n")
            except OSError:
                pass

    def _spawn(self, name: str, marker: str, cmd: List[str]) -> Optional[ManagedProcess]:
        proc = ManagedProcess(name, self._ensure_run_dir(), marker=marker)
        try:
            proc.start(cmd, cwd=self._paths["workspace"])
        except OSError as exc:
            self._log("GCS", f"ERROR: could not start {name}: {exc}")
            QMessageBox.critical(self, f"Cannot start {name}", str(exc))
            return None
        self._tails[name] = LogTail(proc.log_path, from_start=False)
        self._log("GCS", f"Started {name} (pid {proc.pid}), log {proc.log_path}")
        return proc

    def _start_stack(self) -> None:
        if not self._validate_and_refresh() or self._stack_running() or self._thresholds.validation_error():
            return
        self._sync_launch_cfg_from_ui()
        run_dir = self._ensure_run_dir(fresh=not self._mission_running())
        gen = write_configured_yamls(
            run_dir, self._paths, self._real_drones, self._virtual_drones, self._arena_markers, self._launch_cfg,
            safety_thresholds=self._thresholds, mission=self._mission_cfg,
        )
        cmd = build_hybrid_launch_cmd(gen, self._paths, self._launch_cfg, len(self._real_drones) > 0,
                                      geofence=self._mission_cfg.geofence)
        (run_dir / "stack_cmd.txt").write_text(" ".join(cmd) + "\n")
        self._log("GCS", f"Launching stack: {' '.join(cmd)}")
        self._stack = self._spawn("stack", "hybrid.launch.py", cmd)
        self._stack_stop_deadline = None
        self._save_session()
        self._refresh_buttons()

    def _stop_stack(self, force: bool = False) -> None:
        if not self._stack_running():
            return
        blocker = stop_stack_blocker(self._latest_snapshots, self._all_ids(), self._mission_running(),
                                     time.monotonic())
        if blocker and not force:
            reply = QMessageBox.warning(
                self, "Stop stack",
                f"Stopping the stack ends the drone managers, but {blocker}.\n\n"
                "Use Land All first. Stop the stack anyway?",
                QMessageBox.Yes | QMessageBox.No, QMessageBox.No)
            if reply != QMessageBox.Yes:
                return
            self._log("GCS", f"WARN: stopping the stack although {blocker}")
        self._log("GCS", "Stopping stack (SIGINT to the launch process group)...")
        self._stack.interrupt()
        self._stack_stop_deadline = time.monotonic() + self.STACK_STOP_GRACE_S
        self._refresh_buttons()

    def _start_mission(self) -> None:
        if not self._validate_and_refresh() or self._mission_running() or self._thresholds.validation_error():
            return
        if not self._stack_running():
            reply = QMessageBox.question(
                self, "Start mission",
                "The GCS has no stack running. Start the mission anyway (stack launched elsewhere)?",
                QMessageBox.Yes | QMessageBox.No, QMessageBox.No)
            if reply != QMessageBox.Yes:
                return
        if self._mission is not None:
            self._on_mission_finished()
        drone_ids = self._all_ids()
        cmd = build_mission_cmd(drone_ids, self._mission_cfg, self._thresholds)
        run_dir = self._ensure_run_dir()
        (run_dir / "mission_cmd.txt").write_text(" ".join(cmd) + "\n")
        self._log("GCS", f"Starting mission: {' '.join(cmd)}")
        self._phase = ""
        kinds = {d.aruco_id: "real" for d in self._real_drones}
        kinds.update({d.aruco_id: "sim" for d in self._virtual_drones})
        self._ros_bridge.start_mission_recording(drone_ids, kinds)
        self._mission = self._spawn("mission", "swarm_mission_node", cmd)
        if self._mission is not None:
            self._mission_number += 1
        else:
            self._ros_bridge.finish_mission_recording()
        self._save_session()
        self._refresh_buttons()

    def _on_mission_finished(self) -> None:
        code = self._mission.returncode
        self._log("GCS", "Mission exited" + (f" with code {code}" if code is not None else ""))
        self._drain_and_forget("mission")
        self._mission = None
        recording = self._ros_bridge.finish_mission_recording()
        if recording is not None and recording.has_samples():
            number = self._mission_number
            self._finished_recordings[number] = recording
            out_dir = self._ensure_run_dir() / "flight_reports" / f"mission_{number:03d}"
            self._log("GCS", f"Writing flight report for mission {number} to {out_dir}")
            threading.Thread(target=self._write_flight_report, args=(recording, out_dir, number),
                             daemon=True).start()
        self._save_session()

    def _write_flight_report(self, recording: MissionRecording, out_dir: Path, number: int) -> None:
        """Worker thread: the report takes a few seconds (lag search, plots) and must not block the GUI."""
        try:
            if __package__:
                from .flight_report import tracking_log_lines, write_flight_report
            else:
                from pluto_rc_interface.flight_report import tracking_log_lines, write_flight_report
            report = write_flight_report(recording, out_dir, number)
            summary = json.loads((out_dir / "summary.json").read_text(encoding="utf-8"))
            tracking = {name: drone["tracking"] for name, drone in summary["drones"].items()}
            self._flight_report_done.emit(number, str(report), tracking, tracking_log_lines(tracking), "")
        except Exception as exc:
            self._flight_report_done.emit(number, "", {}, [], f"{type(exc).__name__}: {exc}")

    def _on_flight_report_done(self, number: int, report: str, tracking: dict,
                               lines: list[str], error: str) -> None:
        if error:
            self._log("GCS", f"WARN: flight report for mission {number} failed: {error}")
            return
        report_path = Path(report)
        self._flight_reports[number] = report_path
        self._flight_tracking[number] = tracking
        self._flight_report_btn.setEnabled(True)
        self._log_mission_tracking(report_path.parent.parent.parent / "mission.log", number, lines)
        self._log("GCS", f"Flight report for mission {number}: {report}")

    def _log_mission_tracking(self, log_path: Path, number: int, lines: list[str]) -> None:
        lines = [f"Mission {number} flight report — {lines[0]}", *lines[1:]]
        try:
            with log_path.open("a", encoding="utf-8") as log:
                log.write("\n" + "\n".join(lines) + "\n")
        except OSError as exc:
            self._log("GCS", f"WARN: could not append mission {number} tracking RMS to {log_path}: {exc}")
        else:
            tail = self._tails.get("mission")
            if tail is not None and tail.path == log_path:
                return  # The active tail will display the appended lines.
        for line in lines:
            self._log("Mission", line)

    def _show_flight_report(self) -> None:
        if self._flight_report_dialog is not None:
            self._flight_report_dialog.raise_()
            self._flight_report_dialog.activateWindow()
            return
        if not self._flight_reports:
            return
        mission_ids = list(reversed(self._flight_reports))
        selected = 0
        if len(mission_ids) > 1:
            labels = [f"Mission {number}" for number in mission_ids]
            label, accepted = QInputDialog.getItem(self, "Flight report", "Mission", labels, editable=False)
            if not accepted:
                return
            selected = labels.index(label)
        number = mission_ids[selected]
        report = self._flight_reports[number]

        dialog = QDialog(self)
        dialog.setWindowTitle(f"Mission {number} — Flight report")
        dialog.resize(1100, 800)
        layout = QVBoxLayout(dialog)
        path_lbl = QLabel(f"Saved to {report.parent}")
        path_lbl.setTextInteractionFlags(Qt.TextSelectableByMouse)
        layout.addWidget(path_lbl)
        browser = QTextBrowser()
        browser.document().setBaseUrl(QUrl.fromLocalFile(str(report.parent) + "/"))
        try:
            browser.setMarkdown(report.read_text())
        except OSError as exc:
            browser.setPlainText(f"Could not read {report}: {exc}")
        layout.addWidget(browser)
        buttons = QHBoxLayout()
        folder_btn = QPushButton("Open report folder")
        folder_btn.clicked.connect(lambda: QDesktopServices.openUrl(QUrl.fromLocalFile(str(report.parent))))
        buttons.addWidget(folder_btn)
        plot_btn = QPushButton("Interactive XYZ plot")
        plot_btn.setEnabled(number in self._finished_recordings)
        plot_btn.clicked.connect(lambda: self._show_mission_plot(number))
        buttons.addWidget(plot_btn)
        buttons.addStretch()
        layout.addLayout(buttons)
        dialog.setAttribute(Qt.WA_DeleteOnClose)
        dialog.finished.connect(lambda _: self._discard_flight_report_dialog(number))
        self._flight_report_dialog = dialog
        dialog.show()

    def _discard_flight_report_dialog(self, number: int) -> None:
        # The report is on disk; free the in-memory samples kept for the interactive plot.
        self._flight_report_dialog = None
        if self._mission_plot is None:
            self._finished_recordings.pop(number, None)

    def _show_mission_plot(self, number: int) -> None:
        if self._mission_plot is not None:
            self._mission_plot.raise_()
            self._mission_plot.activateWindow()
            return
        recording = self._finished_recordings.get(number)
        if recording is None:
            return
        try:
            if __package__:
                from .mission_plot import MissionPlotDialog
            else:
                from pluto_rc_interface.mission_plot import MissionPlotDialog
        except ImportError as exc:
            QMessageBox.warning(self, "Mission XYZ", f"Matplotlib could not be loaded.\n{exc}")
            return
        plot = MissionPlotDialog(number, recording, self, tracking=self._flight_tracking.get(number))
        plot.setAttribute(Qt.WA_DeleteOnClose)
        plot.finished.connect(lambda _: self._discard_mission_plot(number))
        self._mission_plot = plot
        plot.show()

    def _discard_mission_plot(self, number: int) -> None:
        self._mission_plot = None
        if self._flight_report_dialog is None:
            self._finished_recordings.pop(number, None)

    def _confirm_takeoff(self) -> None:
        if not self._mission_running() or self._phase != "ready":
            return
        self._log("GCS", "Confirming takeoff (/swarm/start)...")
        self._ros_bridge.call_mission("start")

    def _land_all(self) -> None:
        ids = self._all_ids()
        if self._mission_running():
            self._ros_bridge.call_mission("land")
        # Land every drone directly as well: this works without (or with a hung) mission, and the
        # managers ignore trajectory setpoints once they are LANDING.
        self._land_sup = LandSupervisor(ids=ids, started_at=time.monotonic())
        self._log("GCS", f"LAND ALL requested for {', '.join(f'pluto_{i}' for i in ids)}")
        self._supervise_landing()

    def _supervise_landing(self) -> None:
        sup = self._land_sup
        if sup is None:
            return
        now = time.monotonic()
        snaps = self._latest_snapshots
        if sup.done(snaps, now):
            self._log("GCS", "[OK] All drones are on the ground (IDLE, disarmed)")
            self._land_sup = None
            return
        stuck = sup.gave_up(snaps, now)
        if stuck:
            self._log("GCS", "ERROR: landing not confirmed for "
                      + ", ".join(f"pluto_{i} ({effective_state(snaps.get(i) or {}, now)})" for i in stuck)
                      + ". Check them; use EMERGENCY DISARM only if they are on the ground or unsafe.")
            self._land_sup = None
            return
        due = sup.due(snaps, now)
        if due:
            sent = self._ros_bridge.call_drones("land", due)
            sup.mark_sent(due, now)   # count unavailable services too, so the attempt limit still ends it
            retry = [i for i in due if sup.attempts.get(i, 0) > 1]
            if retry:
                self._log("GCS", "Re-sending land to " + ", ".join(f"pluto_{i}" for i in retry))
            if not sent and due:
                self._log("GCS", "WARN: no land service reachable for "
                          + ", ".join(f"pluto_{i}" for i in due))

    def _disarm_all(self) -> None:
        reply = QMessageBox.question(
            self,
            "Emergency Disarm",
            "Disarm all drones immediately? Airborne drones will fall.",
            QMessageBox.Yes | QMessageBox.No,
            QMessageBox.No,
        )
        if reply != QMessageBox.Yes:
            return
        self._land_sup = None
        if self._mission_running():
            self._ros_bridge.call_mission("disarm")
        sent = self._ros_bridge.call_drones("disarm")
        self._log("GCS", f"EMERGENCY DISARM sent to {', '.join(f'pluto_{i}' for i in sent) or 'no drone'}")

    def _on_command_result(self, target: str, action: str, ok: bool, message: str) -> None:
        if action == "land" and not ok and message.startswith("nothing to land in state IDLE"):
            ok = True   # already on the ground
        prefix = "[OK]" if ok else "ERROR:"
        self._log("GCS", f"{prefix} {target} {action}: {message}")
        if target == "mission" and action == "start" and not ok:
            QMessageBox.warning(self, "Takeoff not confirmed", message)

    def _ops_tick(self) -> None:
        self._update_mission_clock()
        for name, tail in list(self._tails.items()):
            source = "Stack" if name == "stack" else "Mission"
            for line in tail.read_lines():
                self._terminal_widget.append_line(source, line)
        if self._mission is not None and not self._mission.running():
            self._on_mission_finished()
        if self._stack is not None:
            if not self._stack.running():
                code = self._stack.returncode
                self._log("GCS", "Stack exited" + (f" with code {code}" if code is not None else ""))
                self._drain_and_forget("stack")
                self._stack = None
                self._stack_stop_deadline = None
                self._camera_widget.clear()
                self._sim_widget.clear_sim_frame()
                self._save_session()
            elif self._stack_stop_deadline is not None and time.monotonic() > self._stack_stop_deadline:
                self._log("GCS", "WARN: stack did not stop in time; killing its process group")
                self._stack.kill()
                self._stack_stop_deadline = None
        self._supervise_landing()
        if self._close_after_land:
            self._continue_close_after_land()
        self._refresh_buttons()

    def _drain_and_forget(self, name: str) -> None:
        tail = self._tails.pop(name, None)
        if tail is not None:
            for line in tail.read_lines():
                self._terminal_widget.append_line("Stack" if name == "stack" else "Mission", line)

    def _refresh_buttons(self) -> None:
        ok = getattr(self, "_fleet_ok", True)
        stack, mission = self._stack_running(), self._mission_running()
        safety_error = self._thresholds.validation_error()
        for field in self._safety_fields.values():
            field.setEnabled(not (stack or mission))
        self._safety_settings_msg.setText(safety_error or (
            "Stop the stack and mission to edit safety distances." if stack or mission
            else "Safety distances apply on the next stack launch. Attraction is disabled in line formation."
        ))
        self._circle_radius_spin.setEnabled(not mission and self._mission_cfg.task in ("circle", "circle_to_line"))
        self._line_spacing_spin.setEnabled(not mission and self._mission_cfg.task in ("line", "circle_to_line"))
        self._launch_btn.setEnabled(ok and not safety_error and not stack and not self._close_after_land)
        self._stop_stack_btn.setEnabled(stack and self._stack_stop_deadline is None)
        self._start_mission_btn.setEnabled(ok and not safety_error and not mission and not self._close_after_land)
        self._takeoff_btn.setEnabled(mission and self._phase == "ready")
        why_fleet = safety_error or ("" if ok else "Fix the fleet configuration on the Setup tab first.")
        self._launch_btn.setToolTip(
            "Stack already running." if stack else (why_fleet or "Launch the simulation / hardware stack."))
        self._start_mission_btn.setToolTip(
            "Mission already running." if mission else (why_fleet or "Start the mission node."))
        self._takeoff_btn.setToolTip(
            "Calls /swarm/start." if self._takeoff_btn.isEnabled()
            else "Available once the mission reports READY (preflight passed).")
        if not mission:
            text, level = "Mission: not running", None
        else:
            phase = self._phase or "starting"
            text = f"Mission: {phase.upper()}"
            level = {"ready": OK, "recovery": WARN, "abort": BAD, "disarm": BAD, "land": WARN}.get(phase)
        if self._land_sup is not None:
            text += " | landing supervised"
        self._phase_lbl.setText(text)
        self._refresh_preflight()
        self.setWindowTitle(f"Drona Aviation \u2013 Pluto Swarm GCS \u2013 {text}")
        if level is None:
            self._phase_lbl.setStyleSheet("background:#22272C; border:1px solid #2F363D; border-radius:3px; padding:4px 12px; color:#8B949E; font-size:12px;")
        else:
            self._set_level_style(self._phase_lbl, level)

    # ----------------------------------------------------------- Re-attach / close
    def _offer_reattach(self) -> None:
        try:
            session = find_live_session()
        except OSError:
            session = None
        if not session:
            return
        live = session.get("live", [])
        reply = QMessageBox.question(
            self, "Re-attach to running session",
            f"A previous GCS run is still active ({', '.join(live)} running).\n{session['run_dir']}\n\n"
            "Re-attach to monitor and control it?",
            QMessageBox.Yes | QMessageBox.No, QMessageBox.Yes)
        if reply != QMessageBox.Yes:
            self._log("GCS", f"WARN: {', '.join(live)} from {session['run_dir']} keep running unattached")
            return
        self._run_dir = Path(session["run_dir"])
        self._run_lbl.setText(f"Run dir: {self._run_dir}")
        for name, info in session.get("processes", {}).items():
            if name not in live:
                continue
            proc = ManagedProcess(name, self._run_dir, marker=info.get("marker", ""))
            if proc.attach(int(info["pid"]), info.get("cmd", ()), info.get("started_at", 0.0)):
                setattr(self, f"_{name}", proc)
                self._tails[name] = LogTail(proc.log_path, from_start=True, max_backlog=32 * 1024)
                self._log("GCS", f"Re-attached to {name} (pid {proc.pid})")
        ids = session.get("drone_ids") or []
        if self._stack_running() and (self._run_dir / "sim_config.yaml").is_file():
            self._thresholds = load_safety_thresholds({"sim_config": self._run_dir / "sim_config.yaml"})
            self._load_safety_fields()
            self._update_command_preview()
        if ids and sorted(ids) != self._all_ids():
            self._log("GCS", f"WARN: the attached run flies drones {ids}; the setup tab shows {self._all_ids()}")
            self._ros_bridge.update_drone_ids(sorted(set(ids) | set(self._all_ids())))
        self._refresh_buttons()

    def _continue_close_after_land(self) -> None:
        if self._mission_running() or self._land_sup is not None:
            return
        if self._stack_running():
            if self._stack_stop_deadline is None:
                blocker = stop_stack_blocker(self._latest_snapshots, self._all_ids(), False, time.monotonic())
                if blocker:
                    self._log("GCS", f"ERROR: not stopping the stack because {blocker}; close cancelled")
                    self._close_after_land = False
                    return
                self._stop_stack(force=True)
            return
        self._close_after_land = False
        self._save_session()
        self._ros_bridge.stop()
        self._force_close = True
        self.close()

    # --------------------------------------------------------- Telemetry updates
    @staticmethod
    def _set_level_style(label: QLabel, level: str) -> None:
        bg = {OK: "#1F3D2B", WARN: "#4F3A14", BAD: "#4A2321"}[level]
        fg = {OK: "#BFE3CC", WARN: "#EBD9A8", BAD: "#fee2e2"}[level]
        pad = label.property("pad") or "6px 10px"
        label.setStyleSheet(f"padding:{pad}; border-radius:3px; background:{bg}; color:{fg}; font-weight:600;")

    def _on_ros_status(self, connected: bool, message: str) -> None:
        color = "#5FB37C" if connected else "#D9A441"
        self._ros_status_lbl.setText(f"\u25CF ROS 2: {message}")
        self._ros_status_lbl.setStyleSheet(
            f"background:#22272C; border:1px solid #2F363D; border-radius:3px; padding:4px 12px; color:{color}; font-size:12px;"
        )
        self._log("GCS", message)

    def _on_phase(self, phase: str) -> None:
        if phase != self._phase:
            self._log("GCS", f"Mission phase: {phase}")
        self._phase = phase
        self._refresh_buttons()

    def _on_safety_update(self, safety: dict) -> None:
        self._latest_safety = safety
        self._sim_widget.update_state(self._latest_snapshots, self._latest_safety)
        self._refresh_safety_banner()

    def _style_safety(self, level: str, text: str) -> None:
        """Idle 'no data' is neutral; only real conditions get a coloured strip."""
        self._safety_lbl.setText(text)
        if text == "Separation monitor: no data":
            self._safety_lbl.setStyleSheet(
                "padding:6px 10px; border-radius:3px; background:#1B1F23; color:#8B949E; border:1px solid #2F363D;")
        else:
            self._set_level_style(self._safety_lbl, level)

    def _refresh_safety_banner(self) -> None:
        rx = self._latest_safety.get("rx")
        age = time.monotonic() - rx if rx else 0.0
        level, text = safety_summary(self._latest_safety, self._phase, self._thresholds, age)
        self._style_safety(level, text)

    def _on_snapshot_update(self, snapshots: Dict[int, dict]) -> None:
        self._latest_snapshots = snapshots
        self._sim_widget.update_state(self._latest_snapshots, self._latest_safety)
        self._refresh_status_table()
        self._refresh_preflight()
        if self._latest_safety:
            self._refresh_safety_banner()

    def _refresh_preflight(self) -> None:
        """One-line checklist explaining whether the swarm is ready to take off."""
        now = time.monotonic()
        snaps = {i: self._latest_snapshots.get(i, {}) for i in self._all_ids()}
        offline = [i for i, sn in snaps.items() if effective_state(sn, now) == "OFFLINE"]
        bad_link = [i for i, sn in snaps.items() if i not in offline and link_health(sn, now)[0] == BAD]
        no_pose = [i for i, sn in snaps.items() if not sn.get("pose_valid")]
        rx = self._latest_safety.get("rx")
        sep_level = (safety_summary(self._latest_safety, self._phase, self._thresholds,
                                    now - rx if rx else 0.0)[0] if self._latest_safety else WARN)
        names = lambda ids: ", ".join(f"pluto_{i}" for i in ids)
        checks = [
            ("Stack", self._stack_running(), ""),
            ("Mission", self._mission_running(), ""),
            ("Drones online", not offline, names(offline)),
            ("Link", not bad_link, names(bad_link)),
            ("Pose", not no_pose, names(no_pose)),
            ("Separation", sep_level == OK, ""),
        ]
        parts = []
        for name, good, detail in checks:
            col = LEVEL_COLORS[OK] if good else LEVEL_COLORS[BAD]
            tail = f" <span style='color:#8B949E'>({detail})</span>" if detail and not good else ""
            parts.append(f"<span style='color:{col}'>\u25CF</span> {name}{tail}")
        self._preflight_lbl.setText("&nbsp;&nbsp;&nbsp;".join(parts))

    def _update_mission_clock(self) -> None:
        running = self._mission_running()
        if running and self._mission_t0 is None:
            self._mission_t0 = time.monotonic()
        elif not running:
            self._mission_t0 = None
        if self._mission_t0 is None:
            self._clock_lbl.setText("T+ --:--")
        else:
            secs = int(time.monotonic() - self._mission_t0)
            self._clock_lbl.setText(f"T+ {secs // 60:02d}:{secs % 60:02d}")
        self._clock_lbl.setToolTip(f"Time since the mission process started.\nRun dir: {self._run_dir or '--'}")

    def _status_table_menu(self, pos) -> None:
        row = self._status_table.rowAt(pos.y())
        item = self._status_table.item(row, 0) if row >= 0 else None
        if item is None:
            return
        name = item.text()
        try:
            did = int(name.rsplit("_", 1)[1])
        except (IndexError, ValueError):
            return
        menu = QMenu(self)
        land = menu.addAction(f"Land {name}")
        disarm = menu.addAction(f"Disarm {name}")
        chosen = menu.exec_(self._status_table.viewport().mapToGlobal(pos))
        if chosen is land:
            sent = self._ros_bridge.call_drones("land", [did])
            self._log("GCS", f"LAND requested for {name}" + ("" if sent else " (not sent)"))
        elif chosen is disarm:
            reply = QMessageBox.question(
                self, "Disarm drone", f"Disarm {name} immediately? If airborne it will fall.",
                QMessageBox.Yes | QMessageBox.No, QMessageBox.No)
            if reply == QMessageBox.Yes:
                sent = self._ros_bridge.call_drones("disarm", [did])
                self._log("GCS", f"DISARM requested for {name}" + ("" if sent else " (not sent)"))

    def _refresh_status_table(self) -> None:
        rows = [(d.aruco_id, "Real") for d in self._real_drones] + [
            (d.aruco_id, "Virtual") for d in self._virtual_drones
        ]
        now = time.monotonic()
        closest: Dict[int, tuple] = {}
        for a, b, dist in pairwise_separations(self._latest_snapshots, [r[0] for r in rows]):
            closest.setdefault(a, (b, dist))
            closest.setdefault(b, (a, dist))
        self._status_table.setRowCount(len(rows))
        for idx, (did, kind) in enumerate(rows):
            snap = self._latest_snapshots.get(did, {})
            state = effective_state(snap, now)
            link_level, link_text = link_health(snap, now)
            near = closest.get(did)
            cells = [
                (f"/pluto_{did}", None),
                (kind, None),
                (state + (" (armed)" if snap.get("armed") and state in ("IDLE", "LANDING") else ""),
                 BAD if state == "OFFLINE" else None),
                (link_text, link_level),
                ("VALID" if snap.get("pose_valid") else "NO POSE",
                 OK if snap.get("pose_valid") else (WARN if state in ("IDLE", "OFFLINE") else BAD)),
                (f"{snap['z']:.2f}" if "z" in snap else "--", None),
                (f"{snap['vbat_v']:.2f} V" if snap.get("vbat_v") else "--", None),
                (f"({snap['x']:.2f}, {snap['y']:.2f})" if "x" in snap and "y" in snap else "--", None),
                (f"pluto_{near[0]} {near[1]:.2f} m" if near else "--",
                 separation_level(near[1], self._thresholds) if near else None),
            ]
            for col, (text, level) in enumerate(cells):
                item = self._status_table.item(idx, col)
                if item is None:
                    item = QTableWidgetItem(text)
                    item.setFlags(item.flags() & ~Qt.ItemIsEditable)
                    self._status_table.setItem(idx, col, item)
                else:
                    item.setText(text)
                item.setForeground(QColor(LEVEL_COLORS[level]) if level else QColor("#E6E9EC"))
                if col >= 3:
                    item.setFont(QFont("Monospace", 9))

    def closeEvent(self, event) -> None:
        if getattr(self, "_force_close", False) or not (self._stack_running() or self._mission_running()):
            self._ops_timer.stop()
            self._save_session()
            self._ros_bridge.stop()
            super().closeEvent(event)
            return
        running = [n for n, r in (("stack", self._stack_running()), ("mission", self._mission_running())) if r]
        box = QMessageBox(self)
        box.setIcon(QMessageBox.Warning)
        box.setWindowTitle("Close GCS")
        box.setText(f"The {' and '.join(running)} {'is' if len(running) == 1 else 'are'} still running.")
        box.setInformativeText(
            "Leave running: processes keep running on their own; reopen the GCS to re-attach.\n"
            "Land && stop all: land every drone, end the mission, stop the stack, then close.")
        detach_btn = box.addButton("Leave running", QMessageBox.AcceptRole)
        stop_btn = box.addButton("Land && stop all", QMessageBox.DestructiveRole)
        box.addButton(QMessageBox.Cancel)
        box.setDefaultButton(QMessageBox.Cancel)
        box.exec_()
        clicked = box.clickedButton()
        if clicked is detach_btn:
            self._log("GCS", f"GCS closed; {', '.join(running)} left running in {self._run_dir}")
            self._ops_timer.stop()
            self._save_session()
            self._ros_bridge.stop()
            super().closeEvent(event)
            return
        event.ignore()
        if clicked is stop_btn:
            self._close_after_land = True
            self._log("GCS", "Closing after landing: landing all drones, then stopping mission and stack")
            self._land_all()
            if self._mission_running():
                self._mission.interrupt()   # SIGINT: the mission lands its drones before exiting
            self._refresh_buttons()


def main(args: Optional[List[str]] = None) -> None:
    app = QApplication(sys.argv if args is None else args)
    win = PlutoGCSWindow()
    win.show()
    sys.exit(app.exec_())


if __name__ == "__main__":
    main()
