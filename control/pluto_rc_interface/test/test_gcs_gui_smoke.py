"""Headless smoke test of the GCS window: telemetry display, takeoff gating, supervised landing, and
detached stack start/stop. ROS is stubbed out; processes are harmless Python sleepers."""

import math
import os
import sys
import time
from types import SimpleNamespace

import pytest

pytest.importorskip("PyQt5")
os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

from PyQt5.QtWidgets import QApplication  # noqa: E402

from pluto_rc_interface import gcs_gui  # noqa: E402


@pytest.fixture
def window(monkeypatch, tmp_path):
    monkeypatch.setenv("PLUTO_GCS_RUN_ROOT", str(tmp_path))
    monkeypatch.setattr(gcs_gui.RosBridge, "start", lambda self, ids: None)
    app = QApplication.instance() or QApplication([])
    win = gcs_gui.PlutoGCSWindow()
    calls = []
    monkeypatch.setattr(win._ros_bridge, "call_drones",
                        lambda action, ids=None: calls.append((action, list(ids or []))) or list(ids or []))
    monkeypatch.setattr(win._ros_bridge, "call_mission", lambda action: calls.append(("mission", action)) or True)
    win.calls = calls
    yield win
    for proc in (win._stack, win._mission):
        if proc is not None and proc.running():
            proc.kill()
    win._force_close = True
    win.close()
    app.processEvents()


def snapshots(states, now=None):
    now = time.monotonic() if now is None else now
    out = {}
    for i, (state, x) in states.items():
        out[i] = {"id": i, "state": state, "armed": state not in ("IDLE",), "link_ok": True,
                  "pose_valid": True, "state_rx": now, "x": x, "y": 1.0, "z": 0.6, "vbat_v": 4.0,
                  "msp_status_age_s": 0.1, "msp_rtt_ms": 20.0}
    return out


def test_telemetry_safety_and_takeoff_gating(window):
    ids = window._all_ids()
    assert len(ids) >= 2
    a, b = ids[0], ids[1]
    window._on_snapshot_update(snapshots({a: ("FLYING", 1.0), b: ("FLYING", 1.5)}))
    table = window._status_table
    assert table.columnCount() == len(window.STATUS_COLUMNS)
    row = next(row for row in range(table.rowCount()) if table.item(row, 0).text() == f"/pluto_{a}")
    assert "20 ms" in table.item(row, 3).text()
    assert "0.50 m" in table.item(row, 8).text()

    window._on_safety_update({"freeze": True, "min_sep_m": 0.5, "min_sep_pred_m": 0.48, "drone_a": a,
                              "drone_b": b, "reason": "", "rx": time.monotonic()})
    assert "REPULSION" in window._safety_lbl.text()

    assert not window._takeoff_btn.isEnabled()
    window._mission = type("FakeMission", (), {"running": lambda self: True})()
    window._on_phase("ready")
    assert window._takeoff_btn.isEnabled()
    window._confirm_takeoff()
    assert ("mission", "start") in window.calls
    window._mission = None
    window._on_phase("done")
    assert not window._takeoff_btn.isEnabled()


def test_land_all_supervises_until_grounded(window):
    ids = window._all_ids()
    window._on_snapshot_update(snapshots({i: ("FLYING", 0.8 * n) for n, i in enumerate(ids)}))
    window._land_all()
    assert ("land", ids) in window.calls
    assert window._land_sup is not None
    window._on_snapshot_update(snapshots({i: ("IDLE", 0.8 * n) for n, i in enumerate(ids)}))
    window._ops_tick()
    assert window._land_sup is None


def test_detached_stack_start_and_stop(window, monkeypatch):
    from pluto_rc_interface.gcs_config import load_safety_thresholds

    window._task_combo.setCurrentIndex(window._task_combo.findData("circle_to_line"))
    window._circle_radius_spin.setValue(0.72)
    window._line_spacing_spin.setValue(0.70)
    fields = window._safety_fields
    fields["freeze_dist"].setValue(0.44)
    fields["critical_land_dist"].setValue(0.45)
    assert not window._launch_btn.isEnabled()
    fields["critical_land_dist"].setValue(0.28)
    fields["max_sep_dist"].setValue(2.10)
    fields["cohesion_release_dist"].setValue(1.85)
    assert "--circle-radius 0.72 --line-spacing 0.7" in window._cmd_preview.text()
    sleeper = [sys.executable, "-c", "import time; time.sleep(30)", "hybrid.launch.py"]
    monkeypatch.setattr(gcs_gui, "build_hybrid_launch_cmd", lambda *a, **k: sleeper)
    window._start_stack()
    assert window._stack_running()
    assert (window._run_dir / "session.json").is_file()
    assert (window._run_dir / "stack_cmd.txt").is_file()
    thresholds = load_safety_thresholds({"sim_config": window._run_dir / "sim_config.yaml"})
    assert thresholds == window._thresholds
    assert (thresholds.critical_land_dist, thresholds.freeze_dist, thresholds.release_dist,
            thresholds.max_sep_dist, thresholds.cohesion_release_dist) == (0.28, 0.44, 0.44, 2.10, 1.85)
    assert all(not field.isEnabled() for field in fields.values())
    assert not window._launch_btn.isEnabled() and window._stop_stack_btn.isEnabled()

    window._on_snapshot_update(snapshots({i: ("IDLE", 0.8 * n) for n, i in enumerate(window._all_ids())}))
    window._stop_stack()
    deadline = time.monotonic() + 10
    while window._stack is not None and time.monotonic() < deadline:
        window._ops_tick()
        time.sleep(0.05)
    assert window._stack is None
    assert window._launch_btn.isEnabled()


def test_finished_mission_report_and_plot(window, monkeypatch, tmp_path):
    pytest.importorskip("matplotlib")
    mission = SimpleNamespace(running=lambda: True, returncode=0)
    monkeypatch.setattr(window, "_stack_running", lambda: True)
    monkeypatch.setattr(window, "_spawn", lambda *args: mission)
    monkeypatch.setattr(window, "_save_session", lambda: None)

    window._start_mission()
    assert not window._flight_report_btn.isEnabled()
    drone_id, delayed_drone = window._all_ids()[:2]
    bridge = window._ros_bridge
    recording = bridge._mission_recording
    recording.started_at -= 12.0
    bridge._on_phase(SimpleNamespace(data="transit"))
    pose = SimpleNamespace(position=SimpleNamespace(x=1.0, y=2.0, z=0.6),
                           orientation=SimpleNamespace(x=0.0, y=0.0, z=0.0, w=1.0))
    bridge._make_pose_cb(drone_id, "filtered")(SimpleNamespace(pose=pose))
    bridge._make_pose_cb(drone_id, "pose")(SimpleNamespace(pose=pose))
    bridge._make_target_cb(drone_id)(SimpleNamespace(position=SimpleNamespace(x=1.5, y=2.5, z=0.7)))
    assert len(recording.traces[drone_id].camera) == 1
    for step in range(200):
        t = step * 0.05
        at = recording.started_at + t
        delays = (0.30, 0.20, 0.60)
        recording.record(delayed_drone, "target", (math.sin(t),) * 3, at)
        recording.record(delayed_drone, "pose", tuple(math.sin(t - delay) for delay in delays), at)
    mission.running = lambda: False
    window._ops_tick()

    app = QApplication.instance()
    deadline = time.monotonic() + 20.0
    while not window._flight_report_btn.isEnabled() and time.monotonic() < deadline:
        app.processEvents()
        time.sleep(0.02)
    assert window._flight_report_btn.isEnabled()
    report = window._flight_reports[window._mission_number]
    assert report.is_file() and (report.parent / "summary.json").is_file()
    assert report.parent.parent.name == "flight_reports"
    mission_log = (window._run_dir / "mission.log").read_text()
    assert f"pluto_{delayed_drone} fitted delays: X 0.30 s, Y 0.20 s, Z 0.60 s" in mission_log
    assert "3D " in mission_log and " / 0.0" in mission_log

    window._flight_report_btn.click()
    assert window._flight_report_dialog is not None
    window._show_mission_plot(window._mission_number)
    plot = window._mission_plot
    assert plot._drones.count() == len(window._all_ids())
    assert [axis.get_ylabel() for axis in plot._figure.axes] == ["X (m)", "Y (m)", "Z (m)"]
    x_axis = plot._figure.axes[0]
    assert [line.get_ydata()[0] for line in x_axis.lines[:2]] == [1.0, 1.5]
    plot._drones.setCurrentIndex(1)
    for axis, delay in zip(plot._figure.axes, delays):
        shifted = axis.lines[2]
        assert shifted.get_label() == f"Setpoint delayed {delay:.2f} s"
        assert shifted.get_xdata()[0] == pytest.approx(delay)
    assert "transit" in [phase for phase, _, _ in plot._phase_regions]
    image_path = tmp_path / plot._canvas.get_default_filename()
    plot._canvas.print_figure(image_path)
    assert image_path.stat().st_size > 0
    plot.close()
    window._flight_report_dialog.close()
    assert window._mission_number not in window._finished_recordings
    assert window._flight_report_btn.isEnabled()   # the report stays available from disk


def test_task_combo_offers_orbit_center(window):
    tasks = [window._task_combo.itemData(i) for i in range(window._task_combo.count())]
    assert tasks == ["circle", "line", "orbit_center", "circle_to_line"]
    window._task_combo.setCurrentIndex(tasks.index("orbit_center"))
    assert window._mission_cfg.task == "orbit_center"
    window._mission_cfg.task = "line"
    window._load_mission_fields()
    assert window._task_combo.currentData() == "line"
    window._mission_cfg.task = "orbit_center"
    window._load_mission_fields()
    assert window._task_combo.currentData() == "orbit_center"


def test_dropping_to_all_virtual_drops_pad_poses_and_floor_lock(window):
    """With 0 real drones nothing publishes /ceiling_camera/floor_locked, so the mission must not be
    launched with --require-pad-poses (it would abort: "Camera floor lock is required before take-off")."""
    from pluto_rc_interface.gcs_config import build_mission_cmd

    window._real_count_spin.setValue(1)
    window._req_pads_chk.setChecked(True)
    window._sim_time_chk.setChecked(False)
    cmd = build_mission_cmd(window._all_ids(), window._mission_cfg)
    assert "--require-pad-poses" in cmd
    assert "--use-sim-time" not in cmd
    window._real_count_spin.setValue(0)
    cmd = build_mission_cmd(window._all_ids(), window._mission_cfg)
    assert "--require-pad-poses" not in cmd
    assert "--use-sim-time" in cmd
    window._load_mission_fields()
    assert window._req_pads_chk.isChecked()      # still armed for when a real drone is added back
    window._real_count_spin.setValue(1)
    cmd = build_mission_cmd(window._all_ids(), window._mission_cfg)
    assert "--require-pad-poses" in cmd
    assert "--use-sim-time" not in cmd
