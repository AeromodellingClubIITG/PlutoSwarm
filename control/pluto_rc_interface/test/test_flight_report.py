"""Flight report on a synthetic mission with a known response delay, noise, MSP stats and separation."""

import json
import math

import numpy as np
import pytest

from pluto_rc_interface.flight_report import compute, write_flight_report
from pluto_rc_interface.mission_recording import MissionRecording

Z_LAG_S, XY_LAG_S, NOISE_M = 0.6, 0.3, 0.01


def setpoint(t):
    """Hover, then a Z wave and an XY sweep (like the wave phase)."""
    moving = t > 10.0
    x = 1.0 + np.where(moving, 0.5 * np.sin(0.4 * (t - 10.0)), 0.0)
    y = 1.0 + np.where(moving, 0.5 * (1 - np.cos(0.4 * (t - 10.0))), 0.0)
    z = 0.6 + np.where(moving, 0.15 * np.sin(1.2 * (t - 10.0)), 0.0)
    return np.stack([x, y, z], axis=1)


def synthetic_recording():
    rng = np.random.default_rng(0)
    rec = MissionRecording([0, 1], {0: "real", 1: "sim"})
    rec.started_at = 0.0
    t = np.arange(0.0, 40.0, 0.02)
    target = setpoint(t)
    lagged = np.stack([setpoint(t - XY_LAG_S)[:, 0], setpoint(t - XY_LAG_S)[:, 1], setpoint(t - Z_LAG_S)[:, 2]], axis=1)
    rec.record_phase("transit", 2.0)
    rec.record_phase("wave", 10.0)
    for k, tk in enumerate(t):
        for drone, offset in ((0, 0.0), (1, 0.6)):
            if tk >= 2.0:
                rec.record(drone, "target", tuple(target[k] + [offset, 0, 0]), tk)
            pose = lagged[k] + [offset, 0, 0] + rng.normal(0, NOISE_M, 3)
            rec.record(drone, "pose", tuple(pose), tk)
            rec.record(drone, "camera", tuple(pose + rng.normal(0, 0.005, 3)), tk)
        if k % 5 == 0:
            for drone in (0, 1):
                rec.record_state(drone, {"state": "FLYING" if tk >= 1.0 else "IDLE", "link_ok": tk < 30 or tk > 31,
                                         "pose_valid": True, "tof_active": True, "msp_rtt_ms": 20.0 + k % 7,
                                         "msp_status_age_s": 0.05, "msp_lost_replies": k // 500,
                                         "msp_polls_skipped": 0, "tof_range_m": 0.6 + rng.normal(0, 0.004),
                                         "baro_alt_m": math.nan, "fw_alt_m": 0.6, "vbat_v": 4.1 - tk / 400}, tk)
    rec.record_safety({"freeze": False, "emergency_land": False, "bring_closer": False, "min_sep_m": 0.6,
                       "reason": ""}, 5.0)
    rec.duration = 40.0
    return rec


def test_lag_and_errors():
    summary = compute(synthetic_recording())
    tracking = summary["drones"][0]["tracking"]
    assert tracking["lag"]["z"]["lag_s"] == pytest.approx(Z_LAG_S, abs=0.04)
    assert tracking["lag"]["x"]["lag_s"] == pytest.approx(XY_LAG_S, abs=0.04)
    # Compensated error is the noise; same-instant also contains the delay.
    assert tracking["lag_compensated"]["z"]["rms"] == pytest.approx(NOISE_M, abs=0.003)
    assert tracking["same_instant"]["z"]["rms"] > 3 * tracking["lag_compensated"]["z"]["rms"]
    assert "wave" in tracking["by_phase"]
    noise = summary["drones"][0]["noise"]
    assert noise["filtered_pose"]["z"]["airborne"]["std"] == pytest.approx(NOISE_M, rel=0.25)
    msp = summary["drones"][0]["msp"]
    assert msp["link_drops"] == 1 and msp["lost_replies"] == 3
    assert summary["separation"]["0-1"]["3d"]["min"] == pytest.approx(0.6, abs=0.06)


def test_static_setpoint_has_no_lag():
    rec = MissionRecording([0])
    rec.started_at = 0.0
    for k in range(200):
        rec.record(0, "target", (1.0, 1.0, 0.6), k * 0.05)
        rec.record(0, "pose", (1.01, 1.0, 0.6), k * 0.05)
    rec.duration = 10.0
    tracking = compute(rec)["drones"][0]["tracking"]
    assert tracking["lag"]["x"] is None
    assert tracking["same_instant"]["x"]["rms"] == pytest.approx(0.01)


def test_report_files(tmp_path):
    report = write_flight_report(synthetic_recording(), tmp_path / "mission_001", 1)
    text = report.read_text()
    for heading in ("Tracking error", "Noise", "MSP link", "Separation between drones"):
        assert heading in text
    files = {p.name for p in report.parent.iterdir()}
    assert {"summary.json", "pose.csv", "camera.csv", "setpoint.csv", "state.csv", "errors.csv",
            "separation.csv", "safety.csv", "phases.csv"} <= files
    summary = json.loads((report.parent / "summary.json").read_text())
    assert summary["drones"]["pluto_0"]["kind"] == "real"
    if pytest.importorskip("matplotlib"):
        assert {"pluto_0_xyz.png", "pluto_0_error.png", "separation.png", "msp.png"} <= files
