"""Tests for the GCS flight-operation logic (landing supervision, link health, safety summary)."""

import math

from pluto_rc_interface.gcs_ops import (
    BAD,
    OK,
    WARN,
    LandSupervisor,
    SafetyThresholds,
    link_health,
    pairwise_separations,
    safety_summary,
    stop_stack_blocker,
)

NOW = 100.0


def snap(state, armed=False, rx=NOW - 0.1, **extra):
    return {"state": state, "armed": armed, "state_rx": rx, **extra}


def test_land_supervisor_resends_until_grounded():
    sup = LandSupervisor(ids=[0, 1], started_at=NOW, resend_s=3.0, max_attempts=3, timeout_s=60.0)
    states = {0: ("FLYING", True), 1: ("IDLE", False)}

    def at(t):   # managers publish continuously: fresh DroneState at time t
        return {i: snap(state, armed=armed, rx=t - 0.05) for i, (state, armed) in states.items()}

    assert sup.due(at(NOW), NOW) == [0]                 # pluto_1 is already down
    sup.mark_sent([0], NOW)
    assert sup.due(at(NOW + 1.0), NOW + 1.0) == []      # not yet time to re-send
    assert sup.due(at(NOW + 3.1), NOW + 3.1) == [0]     # still FLYING: re-send
    sup.mark_sent([0], NOW + 3.1)
    states[0] = ("LANDING", True)
    assert sup.due(at(NOW + 6.5), NOW + 6.5) == []      # LANDING gets a longer interval
    assert not sup.done(at(NOW + 6.5), NOW + 6.5)
    states[0] = ("IDLE", False)
    assert sup.done(at(NOW + 10.0), NOW + 10.0)


def test_land_supervisor_gives_up_and_counts_stale_state_as_not_down():
    sup = LandSupervisor(ids=[0], started_at=NOW, resend_s=1.0, max_attempts=2, timeout_s=60.0)
    stale = {0: snap("IDLE", rx=NOW - 5.0)}    # no recent DroneState: not confirmed down
    assert not sup.done(stale, NOW)
    for t in (NOW, NOW + 1.0):
        sup.mark_sent(sup.due(stale, t), t)
    assert sup.due(stale, NOW + 2.0) == []     # attempt limit reached
    assert sup.gave_up(stale, NOW + 4.5) == [0]
    assert LandSupervisor(ids=[0], started_at=NOW, timeout_s=10.0).gave_up(stale, NOW + 10.0) == [0]


def test_link_health_levels():
    assert link_health({}, NOW)[0] == BAD
    assert link_health(snap("IDLE", link_ok=False), NOW) == (BAD, "DOWN")
    good = snap("IDLE", link_ok=True, msp_status_age_s=0.08, msp_rtt_ms=21.0)
    level, text = link_health(good, NOW)
    assert level == OK and "21 ms" in text
    assert link_health({**good, "msp_status_age_s": 0.3}, NOW)[0] == WARN
    assert link_health({**good, "msp_status_age_s": 0.7}, NOW)[0] == BAD
    level, text = link_health({**good, "msp_lost_delta": 2, "msp_skipped_delta": 1}, NOW)
    assert level == WARN and "-2/1" in text
    assert link_health({**good, "msp_status_age_s": math.nan, "msp_rtt_ms": math.nan}, NOW) == (OK, "OK")


def test_safety_summary_states():
    t = SafetyThresholds.from_config({"freeze_dist": 0.55, "critical_land_dist": 0.40, "release_dist": "0.6"})
    assert (t.freeze_dist, t.critical_land_dist, t.release_dist) == (0.55, 0.40, 0.60)
    base = {"min_sep_m": 0.9, "min_sep_pred_m": 0.85, "drone_a": 0, "drone_b": 2, "reason": ""}
    assert safety_summary({}, "", t)[0] == WARN
    assert safety_summary(base, "transit", t)[0] == OK
    assert safety_summary(base, "transit", t, safety_age_s=2.0)[0] == BAD
    level, text = safety_summary({**base, "freeze": True, "min_sep_m": 0.5}, "transit", t)
    assert level == WARN and "REPULSION" in text and "pluto_0-pluto_2" in text
    assert "RECOVERY" in safety_summary({**base, "freeze": True}, "recovery", t)[1]
    assert safety_summary({**base, "emergency_land": True}, "transit", t)[0] == BAD
    assert "COHESION" in safety_summary({**base, "bring_closer": True, "max_sep_m": 1.6}, "wave", t)[1]


def test_pairwise_separations_and_stop_blocker():
    snaps = {0: {"x": 0.0, "y": 0.0, "z": 0.5}, 1: {"x": 0.3, "y": 0.4, "z": 0.5}, 2: {"x": 3.0, "y": 0.0, "z": 0.5}}
    pairs = pairwise_separations(snaps, [0, 1, 2, 3])
    assert pairs[0][:2] == (0, 1) and math.isclose(pairs[0][2], 0.5)
    assert len(pairs) == 3

    grounded = {0: snap("IDLE"), 1: snap("DISCONNECTED")}
    assert stop_stack_blocker(grounded, [0, 1], False, NOW) is None
    assert "mission" in stop_stack_blocker(grounded, [0, 1], True, NOW)
    assert "pluto_1" in stop_stack_blocker({**grounded, 1: snap("LANDING", armed=True)}, [0, 1], False, NOW)
