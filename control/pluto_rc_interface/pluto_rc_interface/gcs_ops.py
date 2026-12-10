"""Flight-operation logic for the Pluto GCS GUI, kept free of Qt and ROS so it can be unit-tested."""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from itertools import combinations
from typing import Dict, Iterable, List, Optional, Sequence, Tuple

# Manager states (DroneState.state)
GROUNDED = {"IDLE", "DISCONNECTED"}
AIRBORNE = {"ARMED", "TAKEOFF", "ACQUIRING", "FLYING", "LANDING", "MANUAL"}

OK, WARN, BAD = "ok", "warn", "bad"

STATE_STALE_S = 1.0          # DroneState older than this counts as missing
STATUS_AGE_WARN_S = 0.25     # MSP_STATUS older than this: link degraded
STATUS_AGE_BAD_S = 0.5       # DroneState.link_ok goes false at the manager's msp_timeout


@dataclass
class SafetyThresholds:
    """Separation monitor thresholds (hybrid_2_plus_2.yaml safety_monitor section)."""
    critical_land_dist: float = 0.25
    freeze_dist: float = 0.40
    release_dist: float = 0.40
    max_sep_dist: float = 2.00
    cohesion_release_dist: float = 1.80

    @classmethod
    def from_config(cls, section: Optional[dict]) -> "SafetyThresholds":
        section = section or {}
        values = {}
        for name in cls.__dataclass_fields__:
            if name in section:
                try:
                    values[name] = float(section[name])
                except (TypeError, ValueError):
                    pass
        return cls(**values)

    def validation_error(self) -> Optional[str]:
        if any(not math.isfinite(value) for value in vars(self).values()):
            return "Safety distances must be finite."
        if not 0 < self.critical_land_dist < self.freeze_dist:
            return "Emergency landing distance must be above zero and below the repulsion distance."
        if self.release_dist < self.freeze_dist:
            return "Repulsion release distance must be at least the repulsion distance."
        if not self.release_dist < self.cohesion_release_dist < self.max_sep_dist:
            return "Attraction must stop above the repulsion release distance and below its start distance."
        return None


def state_fresh(snap: dict, now: float) -> bool:
    return "state_rx" in snap and now - snap["state_rx"] < STATE_STALE_S


def effective_state(snap: dict, now: float) -> str:
    """Manager state, or OFFLINE when no recent DroneState was received."""
    return str(snap.get("state", "OFFLINE")) if state_fresh(snap, now) else "OFFLINE"


def link_health(snap: dict, now: float) -> Tuple[str, str]:
    """(level, text) for the MSP link column."""
    if not state_fresh(snap, now):
        return BAD, "NO STATE"
    if not snap.get("link_ok"):
        return BAD, "DOWN"
    age = snap.get("msp_status_age_s", math.nan)
    rtt = snap.get("msp_rtt_ms", math.nan)
    parts = []
    if math.isfinite(rtt):
        parts.append(f"{rtt:.0f} ms")
    if math.isfinite(age):
        parts.append(f"st {age:.2f}s")
    lost = int(snap.get("msp_lost_delta", 0))
    skipped = int(snap.get("msp_skipped_delta", 0))
    if lost or skipped:
        parts.append(f"-{lost}/{skipped}")
    level = OK
    if math.isfinite(age) and age >= STATUS_AGE_BAD_S:
        level = BAD
    elif (math.isfinite(age) and age >= STATUS_AGE_WARN_S) or lost or skipped:
        level = WARN
    return level, " ".join(parts) or "OK"


def pairwise_separations(snapshots: Dict[int, dict], ids: Iterable[int]) -> List[Tuple[int, int, float]]:
    """3D distances between every pair of drones with a pose, closest first."""
    poses = {}
    for i in ids:
        snap = snapshots.get(i) or {}
        if all(k in snap for k in ("x", "y", "z")):
            poses[i] = (snap["x"], snap["y"], snap["z"])
    pairs = [(a, b, math.dist(poses[a], poses[b])) for a, b in combinations(sorted(poses), 2)]
    return sorted(pairs, key=lambda p: p[2])


def separation_level(distance: float, t: SafetyThresholds) -> str:
    if distance <= t.critical_land_dist:
        return BAD
    if distance < t.freeze_dist:
        return WARN
    return OK


def safety_summary(safety: dict, phase: str, thresholds: SafetyThresholds,
                   safety_age_s: float = 0.0) -> Tuple[str, str]:
    """(level, text) for the swarm safety banner."""
    phase = (phase or "").lower()
    if not safety:
        return WARN, "Separation monitor: no data"
    if safety_age_s > 1.0:
        return BAD, f"Separation monitor silent for {safety_age_s:.1f} s"
    cur, pred = safety.get("min_sep_m", -1.0), safety.get("min_sep_pred_m", -1.0)
    dist = " / ".join(f"{label} {v:.2f} m" for label, v in (("now", cur), ("pred", pred)) if v >= 0.0)
    pair = ""
    a, b = safety.get("drone_a", 0), safety.get("drone_b", 0)
    if a != b:
        pair = f"pluto_{a}-pluto_{b} "
    reason = safety.get("reason") or ""
    if safety.get("emergency_land"):
        return BAD, f"EMERGENCY LAND: {pair}{dist}. {reason}".strip()
    if phase == "recovery":
        return WARN, (f"SEPARATION RECOVERY: {pair}{dist}; mission resumes at "
                      f"{thresholds.release_dist:.2f} m. {reason}").strip()
    if safety.get("freeze"):
        return WARN, (f"REPULSION: {pair}{dist} (below {thresholds.freeze_dist:.2f} m). {reason}").strip()
    if safety.get("bring_closer"):
        far = f"pluto_{safety.get('far_drone_a', 0)}-pluto_{safety.get('far_drone_b', 0)} "
        return WARN, f"COHESION: {far}max {safety.get('max_sep_m', 0.0):.2f} m".strip()
    return OK, f"Separation OK: {pair}{dist}".strip()


def stop_stack_blocker(snapshots: Dict[int, dict], ids: Sequence[int], mission_running: bool,
                       now: float) -> Optional[str]:
    """Why stopping the stack (the drone managers) is unsafe right now, or None."""
    if mission_running:
        return "the mission is still running"
    airborne = [i for i in ids
                if effective_state(snapshots.get(i) or {}, now) in AIRBORNE
                or (snapshots.get(i) or {}).get("armed")]
    if airborne:
        return "drones " + ", ".join(f"pluto_{i}" for i in airborne) + " are armed or airborne"
    return None


@dataclass
class LandSupervisor:
    """Re-sends land to every drone that has not reached the ground, until all are down or it gives up.

    A drone counts as down when its manager reports IDLE (or DISCONNECTED) and it is not armed.
    """
    ids: List[int]
    started_at: float
    resend_s: float = 3.0
    max_attempts: int = 5
    timeout_s: float = 60.0
    attempts: Dict[int, int] = field(default_factory=dict)
    last_sent: Dict[int, float] = field(default_factory=dict)

    def pending(self, snapshots: Dict[int, dict], now: float) -> List[int]:
        out = []
        for i in self.ids:
            snap = snapshots.get(i) or {}
            state = effective_state(snap, now)
            if state in GROUNDED and not snap.get("armed"):
                continue
            out.append(i)
        return out

    def due(self, snapshots: Dict[int, dict], now: float) -> List[int]:
        """Drones to (re-)send land to now. LANDING drones are only re-sent if they stay stuck."""
        due = []
        for i in self.pending(snapshots, now):
            if self.attempts.get(i, 0) >= self.max_attempts:
                continue
            last = self.last_sent.get(i)
            state = effective_state(snapshots.get(i) or {}, now)
            interval = self.resend_s * (3.0 if state == "LANDING" else 1.0)
            if last is None or now - last >= interval:
                due.append(i)
        return due

    def mark_sent(self, ids: Iterable[int], now: float) -> None:
        for i in ids:
            self.attempts[i] = self.attempts.get(i, 0) + 1
            self.last_sent[i] = now

    def done(self, snapshots: Dict[int, dict], now: float) -> bool:
        return not self.pending(snapshots, now)

    def gave_up(self, snapshots: Dict[int, dict], now: float) -> List[int]:
        """Drones still not down after the timeout or the attempt limit."""
        pending = self.pending(snapshots, now)
        if now - self.started_at >= self.timeout_s:
            return pending
        return [i for i in pending if self.attempts.get(i, 0) >= self.max_attempts
                and now - self.last_sent.get(i, now) >= self.resend_s * 3.0]
