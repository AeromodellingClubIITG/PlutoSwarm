"""Flight report for one GCS mission, for real (MSP over Wi-Fi) and simulated (SITL) drones alike.

Written to a folder after every mission:
  report.md       human-readable summary (the tables for a test report)
  summary.json    every metric, SI units (m, s, ms)
  *.csv           the raw recorded samples, so any metric can be recomputed later
  *.png           trajectory, error, separation and MSP plots (needs matplotlib)

Tracking error is reported two ways, on the commanded setpoint (/pluto_N/cmd_target):
  same-instant     pose(t) - setpoint(t). Includes the drone's response delay, so a drone that
                   follows the path exactly but late still shows the full offset.
  lag-compensated  pose(t) - setpoint(t - lag), with one lag per drone and axis chosen to minimise
                   the RMS error (0 .. MAX_LAG_S). This is how closely the drone reproduces the
                   commanded path; the lag itself is reported next to it, as the response delay.
Report both: the compensated error alone hides the delay, the same-instant error alone mixes the
delay into the accuracy.

All times are GCS receive times (time.monotonic, relative to mission start).
"""

from __future__ import annotations

import csv
import json
import math
from datetime import datetime
from itertools import combinations
from pathlib import Path
from typing import Dict, List, Optional

import numpy as np

from .mission_recording import MissionRecording

AIRBORNE = ("TAKEOFF", "ACQUIRING", "FLYING", "LANDING", "MANUAL")
MAX_GAP_S = 0.5          # no interpolation across a longer gap between two samples
MAX_LAG_S = 1.5          # longest response delay searched for
LAG_STEP_S = 0.02
MIN_MOTION_M = 0.05      # setpoint std on an axis below this: the lag is not observable there
MIN_PAIRS = 20           # fewest pose/setpoint pairs a statistic is computed from
NOISE_WINDOW_S = 0.5     # noise = scatter about a centred moving mean over this window
STATE_MAX_AGE_S = 1.0    # a DroneState older than this says nothing about the drone's state
SEPARATION_RATE_HZ = 10.0
REPEL_RADIUS_M = 0.50    # safety monitor repel radius (README)
CRITICAL_SEP_M = 0.25    # safety monitor lands the swarm below this (README)
AXES = "xyz"


# ---------------------------------------------------------------------------------------- helpers
def _xyz(samples) -> tuple[np.ndarray, np.ndarray]:
    a = np.asarray(samples, dtype=float).reshape(-1, 4)
    order = np.argsort(a[:, 0], kind="stable")
    return a[order, 0], a[order, 1:]


def _interp(t_src: np.ndarray, v_src: np.ndarray, t_query: np.ndarray, max_gap: float = MAX_GAP_S) -> np.ndarray:
    """Linear interpolation of v_src (N, k) at t_query; NaN outside the data or across a gap > max_gap."""
    out = np.full((len(t_query), v_src.shape[1]), np.nan)
    n = len(t_src)
    if n == 0 or len(t_query) == 0:
        return out
    i = np.searchsorted(t_src, t_query, side="right")
    at_end = (i == n) & (t_query == t_src[-1])
    i = np.where(at_end, n - 1, i)
    i0 = np.clip(i - 1, 0, n - 1)
    i1 = np.clip(i, 0, n - 1)
    i0 = np.where(at_end, n - 1, i0)
    dt = t_src[i1] - t_src[i0]
    ok = (((i > 0) & (i < n)) | at_end) & (dt <= max_gap)
    w = np.where(dt > 0, (t_query - t_src[i0]) / np.where(dt > 0, dt, 1.0), 0.0)
    values = v_src[i0] + (v_src[i1] - v_src[i0]) * w[:, None]
    out[ok] = values[ok]
    return out


def _stats(e: np.ndarray) -> Optional[dict]:
    e = np.asarray(e, dtype=float)
    e = e[np.isfinite(e)]
    if len(e) == 0:
        return None
    a = np.abs(e)
    return {"n": int(len(e)), "mean": float(e.mean()), "std": float(e.std()),
            "rms": float(math.sqrt(np.mean(e * e))), "p95_abs": float(np.percentile(a, 95)),
            "max_abs": float(a.max())}


def _norm_stats(v: np.ndarray) -> Optional[dict]:
    """Statistics of the error magnitude (rows with all components finite)."""
    v = v[np.all(np.isfinite(v), axis=1)]
    if len(v) == 0:
        return None
    d = np.linalg.norm(v, axis=1)
    return {"n": int(len(d)), "mean": float(d.mean()), "rms": float(math.sqrt(np.mean(d * d))),
            "p95": float(np.percentile(d, 95)), "max": float(d.max())}


def _dist_stats(t: np.ndarray, d: np.ndarray, dt: float) -> Optional[dict]:
    ok = np.isfinite(d)
    if not ok.any():
        return None
    t, d = t[ok], d[ok]
    i = int(np.argmin(d))
    return {"n": int(len(d)), "min": float(d[i]), "t_min_s": float(t[i]), "mean": float(d.mean()),
            "p05": float(np.percentile(d, 5)), "max": float(d.max()),
            "time_below_repel_s": float(np.sum(d < REPEL_RADIUS_M) * dt),
            "time_below_critical_s": float(np.sum(d < CRITICAL_SEP_M) * dt)}


def _percentiles(v) -> Optional[dict]:
    v = np.asarray(v, dtype=float)
    v = v[np.isfinite(v)]
    if len(v) == 0:
        return None
    return {"n": int(len(v)), "mean": float(v.mean()), "p50": float(np.percentile(v, 50)),
            "p95": float(np.percentile(v, 95)), "max": float(v.max())}


def _counter_increase(values) -> int:
    """Increase of a per-connection cumulative counter; a drop means a reconnect (counter restarted)."""
    total, prev = 0, None
    for v in values:
        if prev is not None:
            total += v - prev if v >= prev else v
        prev = v
    return int(total)


def _noise_residuals(t: np.ndarray, v: np.ndarray, window: float = NOISE_WINDOW_S) -> np.ndarray:
    """v minus its centred moving mean over `window`; NaN where the window holds fewer than 3 samples."""
    out = np.full(len(v), np.nan)
    ok = np.isfinite(v)
    t, idx, v = t[ok], np.flatnonzero(ok), v[ok]
    if len(v) < 3:
        return out
    c = np.concatenate([[0.0], np.cumsum(v)])
    lo = np.searchsorted(t, t - window / 2, side="left")
    hi = np.searchsorted(t, t + window / 2, side="right")
    n = hi - lo
    mean = (c[hi] - c[lo]) / np.maximum(n, 1)
    good = n >= 3
    out[idx[good]] = v[good] - mean[good]
    return out


def _phase_at(regions, t: np.ndarray) -> np.ndarray:
    names = np.full(len(t), "", dtype=object)
    for phase, start, end in regions:
        names[(t >= start) & (t < end)] = phase
    return names


class _StateTimeline:
    """Latest DroneState at a given time."""

    def __init__(self, samples):
        self.t = np.array([s[0] for s in samples], dtype=float)
        self.values = [s[1] for s in samples]

    def column(self, key) -> np.ndarray:
        return np.array([v.get(key, math.nan) for v in self.values], dtype=float)

    def airborne(self, t: np.ndarray) -> Optional[np.ndarray]:
        """True where the drone reported an airborne state; None when no state was recorded."""
        if len(self.t) == 0:
            return None
        i = np.searchsorted(self.t, t, side="right") - 1
        fresh = (i >= 0) & (t - self.t[np.clip(i, 0, None)] <= STATE_MAX_AGE_S)
        flying = np.array([v.get("state") in AIRBORNE for v in self.values])
        return fresh & flying[np.clip(i, 0, None)]


# ---------------------------------------------------------------------------------------- metrics
def _best_lag(tp: np.ndarray, p: np.ndarray, tt: np.ndarray, v: np.ndarray) -> Optional[dict]:
    """Response delay on one axis: the shift of the setpoint that minimises the RMS error."""
    now = _interp(tt, v[:, None], tp)[:, 0]
    valid = np.isfinite(now)
    if valid.sum() < MIN_PAIRS or float(np.std(now[valid])) < MIN_MOTION_M:
        return None
    lags = np.arange(0.0, MAX_LAG_S + 1e-9, LAG_STEP_S)
    errors = np.stack([p - _interp(tt, v[:, None], tp - lag)[:, 0] for lag in lags])
    common = np.all(np.isfinite(errors), axis=0)
    if common.sum() < MIN_PAIRS:
        return None
    rms = np.sqrt(np.mean(errors[:, common] ** 2, axis=1))
    k = int(np.argmin(rms))
    return {"lag_s": float(lags[k]), "rms_at_lag": float(rms[k]), "rms_at_zero": float(rms[0]),
            "at_search_limit": bool(k == len(lags) - 1)}


def _tracking(trace, regions) -> Optional[dict]:
    if not trace.pose or not trace.target:
        return None
    tp, p = _xyz(trace.pose)
    tt, v = _xyz(trace.target)
    same = p - _interp(tt, v, tp)
    lags, comp = {}, np.full_like(same, np.nan)
    for k, axis in enumerate(AXES):
        lag = _best_lag(tp, p[:, k], tt, v[:, k])
        lags[axis] = lag
        shift = lag["lag_s"] if lag else 0.0
        comp[:, k] = p[:, k] - _interp(tt, v[:, [k]], tp - shift)[:, 0]
    flying = np.isfinite(same).all(axis=1)
    if flying.sum() < MIN_PAIRS:
        return None
    phases = _phase_at(regions, tp)
    result = {
        "lag": lags,
        "same_instant": {axis: _stats(same[:, k]) for k, axis in enumerate(AXES)},
        "lag_compensated": {axis: _stats(comp[:, k]) for k, axis in enumerate(AXES)},
        "same_instant_horizontal": _norm_stats(same[:, :2]),
        "same_instant_3d": _norm_stats(same),
        "lag_compensated_horizontal": _norm_stats(comp[:, :2]),
        "lag_compensated_3d": _norm_stats(comp),
        "tracked_time_s": float(np.sum(np.diff(tp)[flying[1:] & flying[:-1]])) if len(tp) > 1 else 0.0,
        "by_phase": {},
    }
    for phase, _, _ in regions:
        sel = phases == phase
        if np.isfinite(same[sel]).all(axis=1).sum() >= MIN_PAIRS and phase not in result["by_phase"]:
            result["by_phase"][phase] = {
                "same_instant_3d": _norm_stats(same[sel]),
                "lag_compensated_3d": _norm_stats(comp[sel]),
                "same_instant": {axis: _stats(same[sel, k]) for k, axis in enumerate(AXES)},
                "lag_compensated": {axis: _stats(comp[sel, k]) for k, axis in enumerate(AXES)},
            }
    result["_series"] = (tp, same, comp, phases)
    return result


def _noise(trace, timeline: _StateTimeline) -> dict:
    """Scatter about a 0.5 s moving mean, split into on the ground (static) and airborne."""
    def split(t, residual):
        airborne = timeline.airborne(t)
        if airborne is None:
            return {"all": _stats(residual)}
        return {"ground": _stats(residual[~airborne]), "airborne": _stats(residual[airborne])}

    out = {}
    for name, samples in (("camera", trace.camera), ("filtered_pose", trace.pose)):
        if samples:
            t, v = _xyz(samples)
            out[name] = {axis: split(t, _noise_residuals(t, v[:, k])) for k, axis in enumerate(AXES)}
    for name, key in (("tof_range", "tof_range_m"), ("baro_alt", "baro_alt_m"), ("fw_alt", "fw_alt_m")):
        values = timeline.column(key) if len(timeline.t) else np.array([])
        if np.isfinite(values).sum() >= 3:
            out[name] = split(timeline.t, _noise_residuals(timeline.t, values))
    return out


def _msp(timeline: _StateTimeline, duration: float) -> Optional[dict]:
    if len(timeline.t) == 0:
        return None
    link = [bool(v.get("link_ok")) for v in timeline.values]
    gaps = np.diff(timeline.t)
    span = timeline.t[-1] - timeline.t[0]
    return {
        "rtt_ms": _percentiles(timeline.column("msp_rtt_ms")),
        "status_age_s": _percentiles(timeline.column("msp_status_age_s")),
        "lost_replies": _counter_increase([int(v.get("msp_lost_replies", 0)) for v in timeline.values]),
        "polls_skipped": _counter_increase([int(v.get("msp_polls_skipped", 0)) for v in timeline.values]),
        "link_down_fraction": float(1.0 - np.mean(link)),
        "link_drops": int(sum(1 for a, b in zip(link, link[1:]) if a and not b)),
        "state_rate_hz": float((len(timeline.t) - 1) / span) if span > 0 else 0.0,
        "max_state_gap_s": float(gaps.max()) if len(gaps) else 0.0,
        "vbat_v": {"start": _first_finite(timeline.column("vbat_v")),
                   "end": _first_finite(timeline.column("vbat_v")[::-1])},
        "pose_valid_fraction": float(np.mean([bool(v.get("pose_valid")) for v in timeline.values])),
        "tof_active_fraction": float(np.mean([bool(v.get("tof_active")) for v in timeline.values])),
    }


def _first_finite(v) -> Optional[float]:
    v = v[np.isfinite(v)]
    return float(v[0]) if len(v) else None


def _separation(recording: MissionRecording, timelines) -> tuple[dict, Optional[tuple]]:
    ids = [i for i, tr in recording.traces.items() if tr.pose]
    if len(ids) < 2 or recording.duration <= 0:
        return {}, None
    dt = 1.0 / SEPARATION_RATE_HZ
    grid = np.arange(0.0, recording.duration, dt)
    positions, airborne = {}, {}
    for i in ids:
        t, v = _xyz(recording.traces[i].pose)
        positions[i] = _interp(t, v, grid)
        flying = timelines[i].airborne(grid)
        airborne[i] = np.ones(len(grid), bool) if flying is None else flying
    pairs, series = {}, {}
    for a, b in combinations(ids, 2):
        delta = positions[a] - positions[b]
        both = airborne[a] & airborne[b]
        d3 = np.where(both, np.linalg.norm(delta, axis=1), np.nan)
        dxy = np.where(both, np.linalg.norm(delta[:, :2], axis=1), np.nan)
        key = f"{a}-{b}"
        pairs[key] = {"3d": _dist_stats(grid, d3, dt), "horizontal": _dist_stats(grid, dxy, dt),
                      "vertical_at_min_3d_m": None}
        if pairs[key]["3d"] is not None:
            k = int(np.nanargmin(d3))
            pairs[key]["vertical_at_min_3d_m"] = float(abs(delta[k, 2]))
        series[key] = (d3, dxy)
    return pairs, (grid, series)


def _safety(recording: MissionRecording) -> Optional[dict]:
    if not recording.safety:
        return None
    values = [v for _, v in recording.safety]

    def rising(key):
        flags = [bool(v.get(key)) for v in values]
        return int(sum(1 for i, f in enumerate(flags) if f and (i == 0 or not flags[i - 1])))

    min_sep = np.array([v.get("min_sep_m", math.nan) for v in values], dtype=float)
    min_sep = min_sep[np.isfinite(min_sep) & (min_sep > 0)]
    return {"messages": len(values), "freeze_events": rising("freeze"),
            "emergency_land_events": rising("emergency_land"), "bring_closer_events": rising("bring_closer"),
            "min_sep_m": float(min_sep.min()) if len(min_sep) else None,
            "reasons": sorted({v.get("reason") for v in values if v.get("reason")})}


def compute(recording: MissionRecording) -> dict:
    regions = recording.phase_regions()
    timelines = {i: _StateTimeline(tr.state) for i, tr in recording.traces.items()}
    drones = {}
    for i, trace in recording.traces.items():
        drones[i] = {"kind": recording.kinds.get(i, "unknown"),
                     "samples": {"pose": len(trace.pose), "setpoint": len(trace.target),
                                 "camera": len(trace.camera), "state": len(trace.state)},
                     "tracking": _tracking(trace, regions),
                     "noise": _noise(trace, timelines[i]),
                     "msp": _msp(timelines[i], recording.duration)}
    pairs, separation_series = _separation(recording, timelines)
    return {"started": datetime.fromtimestamp(recording.started_wall).isoformat(timespec="seconds"),
            "duration_s": recording.duration,
            "phases": [{"phase": p, "start_s": s, "end_s": e} for p, s, e in regions],
            "drones": drones, "separation": pairs, "safety": _safety(recording),
            "_separation_series": separation_series}


# ---------------------------------------------------------------------------------------- output
def _cm(x, digits=1):
    return "–" if x is None else f"{100 * x:.{digits}f}"


def tracking_log_lines(tracking_by_drone: dict) -> list[str]:
    """Render the saved tracking metrics for the mission terminal."""
    lines = ["Tracking RMS in cm (same-instant / lag-compensated)"]

    def rms_pair(same, delayed):
        return f"{_cm(same and same['rms'])} / {_cm(delayed and delayed['rms'])}"

    for drone, tracking in tracking_by_drone.items():
        if tracking is None:
            lines.append(f"  {drone}: insufficient overlapping pose and setpoint samples")
            continue
        lags = []
        for axis, lag in tracking["lag"].items():
            if lag is None:
                label = "n/a"
            elif lag["at_search_limit"]:
                label = f"{lag['lag_s']:.2f} s (search limit)"
            else:
                label = f"{lag['lag_s']:.2f} s"
            lags.append(f"{axis.upper()} {label}")
        lines.append(f"  {drone} fitted delays: {', '.join(lags)}")
        axes = [f"{a.upper()} {rms_pair(tracking['same_instant'][a], tracking['lag_compensated'][a])}"
                for a in AXES]
        for label, key in (("XY", "horizontal"), ("3D", "3d")):
            axes.append(f"{label} {rms_pair(tracking[f'same_instant_{key}'], tracking[f'lag_compensated_{key}'])}")
        wave = tracking["by_phase"].get("wave")
        if wave:
            axes.append(f"wave 3D {rms_pair(wave['same_instant_3d'], wave['lag_compensated_3d'])}")
        lines.append(f"    {', '.join(axes)}")
    return lines


def _fmt(x, fmt="{:.2f}"):
    return "–" if x is None else fmt.format(x)


def _lag_label(lag: Optional[dict]) -> str:
    """How an axis's lag reads in the plots."""
    if lag is None:
        return "no lag (setpoint static)"
    if lag["at_search_limit"]:
        return f"lag at search limit {MAX_LAG_S:.2f} s (unreliable)"
    return f"lag {lag['lag_s']:.2f} s"


def _markdown(summary: dict, mission_number: int, plots: List[str]) -> str:
    out = [f"# Flight report — mission {mission_number}", "",
           f"Started {summary['started']}, recorded {summary['duration_s']:.1f} s.", ""]
    drones = summary["drones"]
    out += ["| Drone | Type | Pose samples | Setpoint samples | Camera samples | State samples |",
            "| --- | --- | ---: | ---: | ---: | ---: |"]
    for i, d in drones.items():
        s = d["samples"]
        out.append(f"| pluto_{i} | {d['kind']} | {s['pose']} | {s['setpoint']} | {s['camera']} | {s['state']} |")
    out += ["", "## Phases", "", "| Phase | Start (s) | End (s) | Duration (s) |", "| --- | ---: | ---: | ---: |"]
    for p in summary["phases"]:
        out.append(f"| {p['phase']} | {p['start_s']:.1f} | {p['end_s']:.1f} | {p['end_s'] - p['start_s']:.1f} |")

    out += ["", "## Tracking error (commanded setpoint vs achieved pose)", "",
            "*Same-instant*: pose(t) − setpoint(t). *Lag-compensated*: pose(t) − setpoint(t − lag), "
            "with the lag (response delay) per axis that minimises the RMS error, searched over "
            f"0–{MAX_LAG_S:.1f} s. The lag is not estimated on an axis whose setpoint barely moves "
            f"(std < {100 * MIN_MOTION_M:.0f} cm); there both errors are the same. All errors in cm.", "",
            "| Drone | Axis | Lag (s) | Same-instant RMS | P95 | Max | Lag-comp. RMS | P95 | Max | Bias |",
            "| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |"]
    unreliable = []
    for i, d in drones.items():
        tr = d["tracking"]
        if tr is None:
            out.append(f"| pluto_{i} | – | no overlapping pose and setpoint | | | | | | | |")
            continue
        for axis in AXES:
            s, c, lag = tr["same_instant"][axis], tr["lag_compensated"][axis], tr["lag"][axis]
            if lag is None:
                lag_txt = "n/a (static)"
            elif lag["at_search_limit"]:
                lag_txt = f"≥ {MAX_LAG_S:.2f} (unreliable)"
                unreliable.append(f"pluto_{i} {axis.upper()}")
            else:
                lag_txt = f"{lag['lag_s']:.2f}"
            out.append(f"| pluto_{i} | {axis.upper()} | {lag_txt} | {_cm(s and s['rms'])} | {_cm(s and s['p95_abs'])} | "
                       f"{_cm(s and s['max_abs'])} | {_cm(c and c['rms'])} | {_cm(c and c['p95_abs'])} | "
                       f"{_cm(c and c['max_abs'])} | {_cm(s and s['mean'])} |")
        for label, a, b in (("XY", "same_instant_horizontal", "lag_compensated_horizontal"),
                            ("3D", "same_instant_3d", "lag_compensated_3d")):
            s, c = tr[a], tr[b]
            out.append(f"| pluto_{i} | **{label}** | | **{_cm(s and s['rms'])}** | {_cm(s and s['p95'])} | "
                       f"{_cm(s and s['max'])} | **{_cm(c and c['rms'])}** | {_cm(c and c['p95'])} | "
                       f"{_cm(c and c['max'])} | |")

    if unreliable:
        out += ["", f"**Unreliable lag:** {', '.join(unreliable)}. The best fit is at the {MAX_LAG_S:.1f} s "
                "search limit, so the true delay is not measured (usually a single ramp, or an offset that "
                "was there before the setpoint moved). Do not quote that lag, nor the lag-compensated error "
                "on that axis; use the same-instant error there."]
    out += ["", "### 3D RMS error by phase (cm, same-instant / lag-compensated)", ""]
    phases = list(dict.fromkeys(p for d in drones.values() if d["tracking"] for p in d["tracking"]["by_phase"]))
    if phases:
        out += ["| Drone | " + " | ".join(phases) + " |", "| --- |" + " ---: |" * len(phases)]
        for i, d in drones.items():
            if d["tracking"] is None:
                continue
            cells = []
            for p in phases:
                b = d["tracking"]["by_phase"].get(p)
                cells.append("–" if b is None else
                             f"{_cm(b['same_instant_3d'] and b['same_instant_3d']['rms'])} / "
                             f"{_cm(b['lag_compensated_3d'] and b['lag_compensated_3d']['rms'])}")
            out.append(f"| pluto_{i} | " + " | ".join(cells) + " |")
    else:
        out.append("No phase has enough tracked samples.")

    out += ["", "## Noise", "",
            f"Standard deviation about a {NOISE_WINDOW_S:.1f} s centred moving mean, in cm. *Ground*: "
            "drone not in an airborne state (static on the pad, i.e. sensor noise). *Airborne*: also "
            "contains fast motion and vibration. Camera = raw ArUco pose, EKF = filtered pose.", "",
            "| Drone | Signal | Ground | Airborne |", "| --- | --- | ---: | ---: |"]
    names = {"camera": "Camera", "filtered_pose": "EKF"}
    for i, d in drones.items():
        for name, values in d["noise"].items():
            rows = ([(f"{names[name]} {axis.upper()}", values[axis]) for axis in AXES] if name in names
                    else [({"tof_range": "ToF range", "baro_alt": "Baro altitude", "fw_alt": "Firmware altitude"}[name], values)])
            for label, v in rows:
                ground = v.get("ground") or v.get("all")
                airborne = v.get("airborne")
                out.append(f"| pluto_{i} | {label} | {_cm(ground and ground['std'], 2)} | {_cm(airborne and airborne['std'], 2)} |")

    out += ["", "## MSP link", "",
            "Reply time is the client's baseline (fastest recent) round trip; status age is the time since "
            "the last MSP_STATUS reply, sampled at the DroneState rate.", "",
            "| Drone | Type | RTT mean / p95 / max (ms) | Status age mean / p95 / max (ms) | Lost replies | "
            "Skipped polls | Link drops | Link down | State rate (Hz) | Max state gap (s) | Battery (V) |",
            "| --- | --- | --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | --- |"]
    for i, d in drones.items():
        m = d["msp"]
        if m is None:
            out.append(f"| pluto_{i} | {d['kind']} | no DroneState received | | | | | | | | |")
            continue
        r, a = m["rtt_ms"], m["status_age_s"]
        rtt = "–" if r is None else f"{r['mean']:.1f} / {r['p95']:.1f} / {r['max']:.1f}"
        age = "–" if a is None else f"{1000 * a['mean']:.0f} / {1000 * a['p95']:.0f} / {1000 * a['max']:.0f}"
        vbat = f"{_fmt(m['vbat_v']['start'])} → {_fmt(m['vbat_v']['end'])}"
        out.append(f"| pluto_{i} | {d['kind']} | {rtt} | {age} | {m['lost_replies']} | {m['polls_skipped']} | "
                   f"{m['link_drops']} | {100 * m['link_down_fraction']:.1f} % | {m['state_rate_hz']:.1f} | "
                   f"{m['max_state_gap_s']:.2f} | {vbat} |")

    out += ["", "## Separation between drones", "",
            f"From the recorded poses at {SEPARATION_RATE_HZ:.0f} Hz, while both drones report an airborne state. "
            f"Repel radius {REPEL_RADIUS_M:.2f} m, emergency landing below {CRITICAL_SEP_M:.2f} m.", ""]
    if summary["separation"]:
        out += ["| Pair | Min 3D (m) | at (s) | Min horizontal (m) | Mean 3D (m) | 5th pct 3D (m) | "
                "Time < repel (s) | Time < critical (s) |",
                "| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |"]
        for key, p in summary["separation"].items():
            s3, sh = p["3d"], p["horizontal"]
            if s3 is None:
                out.append(f"| pluto_{key.replace('-', ' – pluto_')} | never airborne together | | | | | | |")
                continue
            out.append(f"| pluto_{key.replace('-', ' – pluto_')} | {s3['min']:.3f} | {s3['t_min_s']:.1f} | "
                       f"{_fmt(sh and sh['min'], '{:.3f}')} | {s3['mean']:.3f} | {s3['p05']:.3f} | "
                       f"{s3['time_below_repel_s']:.1f} | {s3['time_below_critical_s']:.1f} |")
    else:
        out.append("Fewer than two drones with poses.")
    safety = summary["safety"]
    if safety:
        out += ["", f"Safety monitor: minimum separation {_fmt(safety['min_sep_m'], '{:.3f}')} m over "
                    f"{safety['messages']} messages; {safety['freeze_events']} freeze, "
                    f"{safety['bring_closer_events']} bring-closer and {safety['emergency_land_events']} "
                    "emergency-landing events."]
        if safety["reasons"]:
            out.append("Reasons: " + "; ".join(safety["reasons"]) + ".")
    out += ["", "## Files", "",
            "Raw samples: `pose.csv` (EKF/filtered pose), `camera.csv` (raw ArUco), `setpoint.csv`, `state.csv` "
            "(MSP, ToF, baro, flight state), `safety.csv`, `phases.csv`; derived: `errors.csv`, "
            "`separation.csv`, `summary.json`."]
    if plots:
        out += ["", "## Plots", ""] + [f"![{p}]({p})" for p in plots]
    return "\n".join(out) + "\n"


def _write_csv(path: Path, header, rows) -> None:
    with path.open("w", newline="") as f:
        w = csv.writer(f)
        w.writerow(header)
        w.writerows(rows)


def _write_csvs(out: Path, recording: MissionRecording, summary: dict) -> None:
    for name, stream in (("pose", "pose"), ("camera", "camera"), ("setpoint", "target")):
        _write_csv(out / f"{name}.csv", ["t_s", "drone", "x_m", "y_m", "z_m"],
                   ((f"{s[0]:.4f}", i, *(f"{v:.4f}" for v in s[1:]))
                    for i, tr in recording.traces.items() for s in getattr(tr, stream)))
    keys = list(dict.fromkeys(k for tr in recording.traces.values() for _, v in tr.state for k in v))
    _write_csv(out / "state.csv", ["t_s", "drone", *keys],
               ((f"{t:.4f}", i, *(v.get(k, "") for k in keys))
                for i, tr in recording.traces.items() for t, v in tr.state))
    keys = list(dict.fromkeys(k for _, v in recording.safety for k in v))
    _write_csv(out / "safety.csv", ["t_s", *keys], ((f"{t:.4f}", *(v.get(k, "") for k in keys)) for t, v in recording.safety))
    _write_csv(out / "phases.csv", ["phase", "start_s", "end_s"],
               ((p["phase"], f"{p['start_s']:.3f}", f"{p['end_s']:.3f}") for p in summary["phases"]))
    rows = []
    for i, d in summary["drones"].items():
        if d["tracking"] is None:
            continue
        tp, same, comp, phases = d["tracking"]["_series"]
        for k in np.flatnonzero(np.isfinite(same).all(axis=1)):
            rows.append((f"{tp[k]:.4f}", i, phases[k], *(f"{v:.4f}" for v in same[k]),
                         *("" if not math.isfinite(v) else f"{v:.4f}" for v in comp[k])))
    _write_csv(out / "errors.csv", ["t_s", "drone", "phase", "ex_m", "ey_m", "ez_m",
                                    "ex_lagcomp_m", "ey_lagcomp_m", "ez_lagcomp_m"], rows)
    series = summary["_separation_series"]
    if series is not None:
        grid, pairs = series
        keys = list(pairs)
        _write_csv(out / "separation.csv",
                   ["t_s", *(f"{k}_3d_m" for k in keys), *(f"{k}_xy_m" for k in keys)],
                   ((f"{t:.2f}", *("" if not math.isfinite(pairs[k][0][j]) else f"{pairs[k][0][j]:.4f}" for k in keys),
                     *("" if not math.isfinite(pairs[k][1][j]) else f"{pairs[k][1][j]:.4f}" for k in keys))
                    for j, t in enumerate(grid)))


def _plots(out: Path, recording: MissionRecording, summary: dict) -> List[str]:
    from matplotlib.figure import Figure

    regions = recording.phase_regions()

    def shade(axes):
        for k, (_, start, end) in enumerate(regions):
            for axis in axes:
                axis.axvspan(start, end, color=f"C{k % 10}", alpha=0.06, linewidth=0)

    files = []
    for i, d in summary["drones"].items():
        trace = recording.traces[i]
        if not trace.pose:
            continue
        fig = Figure(figsize=(10, 7), layout="constrained")
        axes = fig.subplots(3, 1, sharex=True)
        tp, p = _xyz(trace.pose)
        tt, v = _xyz(trace.target) if trace.target else (np.array([]), np.zeros((0, 3)))
        lags = d["tracking"]["lag"] if d["tracking"] else {a: None for a in AXES}
        for k, axis in enumerate(axes):
            axis.plot(tp, p[:, k], label="Achieved pose", color="C0")
            if len(tt):
                gap = np.r_[False, np.diff(tt) > MAX_GAP_S]
                vk = np.where(gap, np.nan, v[:, k])
                axis.plot(tt, vk, "--", label="Commanded setpoint", color="C1")
                lag = lags[AXES[k]]
                if lag:
                    axis.plot(tt + lag["lag_s"], vk, ":", color="C2",
                              label=f"Setpoint delayed {lag['lag_s']:.2f} s"
                                    + (" (search limit, unreliable)" if lag["at_search_limit"] else ""))
            axis.set_ylabel(f"{AXES[k].upper()} (m)")
            axis.grid(alpha=0.25)
            axis.legend(loc="best", fontsize="small")
        shade(axes)
        axes[-1].set_xlabel("Time since mission start (s)")
        fig.suptitle(f"pluto_{i} ({d['kind']}) — commanded vs achieved")
        name = f"pluto_{i}_xyz.png"
        fig.savefig(out / name, dpi=110)
        files.append(name)

        if d["tracking"]:
            tq, same, comp, _ = d["tracking"]["_series"]
            fig = Figure(figsize=(10, 7), layout="constrained")
            axes = fig.subplots(3, 1, sharex=True)
            lags = d["tracking"]["lag"]
            for k, axis in enumerate(axes):
                # Same-instant solid underneath, lag-compensated dashed on top: where they are equal
                # (no lag on a static setpoint) the red still shows between the green dashes.
                axis.plot(tq, 100 * same[:, k], label="Same-instant", color="C3", linewidth=1.4)
                axis.plot(tq, 100 * comp[:, k], "--", label="Lag-compensated", color="C2", linewidth=1.0)
                axis.axhline(0, color="k", linewidth=0.5)
                axis.text(0.01, 0.95, _lag_label(lags[AXES[k]]), transform=axis.transAxes, va="top",
                          fontsize="small", bbox={"facecolor": "white", "alpha": 0.8, "edgecolor": "0.7"})
                axis.set_ylabel(f"{AXES[k].upper()} error (cm)")
                axis.grid(alpha=0.25)
            axes[0].legend(loc="best", fontsize="small")
            shade(axes)
            axes[-1].set_xlabel("Time since mission start (s)")
            fig.suptitle(f"pluto_{i} ({d['kind']}) — tracking error")
            name = f"pluto_{i}_error.png"
            fig.savefig(out / name, dpi=110)
            files.append(name)

    series = summary["_separation_series"]
    if series is not None:
        grid, pairs = series
        fig = Figure(figsize=(10, 4.5), layout="constrained")
        axis = fig.subplots()
        for key, (d3, _) in pairs.items():
            axis.plot(grid, d3, label=f"pluto_{key.replace('-', ' – pluto_')}", linewidth=1)
        axis.axhline(REPEL_RADIUS_M, color="C1", linestyle="--", linewidth=0.8, label="Repel radius")
        axis.axhline(CRITICAL_SEP_M, color="C3", linestyle="--", linewidth=0.8, label="Emergency landing")
        axis.set_xlabel("Time since mission start (s)")
        axis.set_ylabel("3D separation (m)")
        axis.grid(alpha=0.25)
        axis.legend(loc="best", fontsize="small")
        shade([axis])
        fig.savefig(out / "separation.png", dpi=110)
        files.append("separation.png")

    timelines = {i: _StateTimeline(tr.state) for i, tr in recording.traces.items() if tr.state}
    if timelines:
        fig = Figure(figsize=(10, 6), layout="constrained")
        rtt_axis, age_axis = fig.subplots(2, 1, sharex=True)
        for i, tl in timelines.items():
            rtt_axis.plot(tl.t, tl.column("msp_rtt_ms"), label=f"pluto_{i}", linewidth=0.8)
            age_axis.plot(tl.t, 1000 * tl.column("msp_status_age_s"), label=f"pluto_{i}", linewidth=0.8)
        rtt_axis.set_ylabel("MSP reply time (ms)")
        age_axis.set_ylabel("MSP_STATUS age (ms)")
        age_axis.set_xlabel("Time since mission start (s)")
        for axis in (rtt_axis, age_axis):
            axis.grid(alpha=0.25)
            axis.legend(loc="best", fontsize="small")
        shade([rtt_axis, age_axis])
        fig.savefig(out / "msp.png", dpi=110)
        files.append("msp.png")
    return files


def _public(summary: dict) -> dict:
    """The summary without the private numpy series."""
    out = {k: v for k, v in summary.items() if not k.startswith("_")}
    out["drones"] = {f"pluto_{i}": {**d, "tracking": None if d["tracking"] is None else
                                    {k: v for k, v in d["tracking"].items() if not k.startswith("_")}}
                     for i, d in summary["drones"].items()}
    return out


def write_flight_report(recording: MissionRecording, out_dir: Path, mission_number: int) -> Path:
    """Compute the report and write it to out_dir; returns the path of report.md."""
    out_dir = Path(out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    summary = compute(recording)
    _write_csvs(out_dir, recording, summary)
    try:
        plots = _plots(out_dir, recording, summary)
    except ImportError:
        plots = []
    (out_dir / "summary.json").write_text(json.dumps(_public(summary), indent=2))
    report = out_dir / "report.md"
    report.write_text(_markdown(summary, mission_number, plots))
    return report
