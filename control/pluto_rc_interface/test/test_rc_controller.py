"""Unit tests (no ROS, no simulator): firmware stick mapping and controller sign conventions.

    colcon test --packages-select pluto_rc_interface && colcon test-result --verbose
"""
import math

from pluto_rc_interface import rc
from pluto_rc_interface.controller import Gains, PositionController, Setpoint


def test_pitch_roll_lookup_matches_firmware_formula():
    # io/rc_curves.cpp: (2500 + expo8 * (i*i - 25)) * i * rate8 / 2500 with rate8 90, expo8 65 (C int division)
    assert rc._LOOKUP == [0, 33, 81, 157, 275, 450]


def test_angle_stick_round_trip():
    for a in (0.5, 1, 2, 5, 8, 12, 19.9):
        for sgn in (1, -1):
            s = rc.angle_to_stick(sgn * a, 20)
            assert abs(rc.stick_to_angle_deg(s) - sgn * a) < 0.15


def test_full_tilt_reached_at_225_us():
    assert rc.angle_to_stick(20, 20) == 225
    assert rc.stick_to_angle_deg(500) == 20.0


def test_climb_rate_throttle():
    assert rc.climb_rate_to_throttle(0.0) == 1500
    for direction, cap in ((1, 40), (-1, 30)):
        for rate in range(1, cap + 1):
            throttle = rc.climb_rate_to_throttle(direction * rate / 100)
            assert direction * (throttle - 1500) > 0
            assert (abs(throttle - 1500) - 40) * cap // 460 == rate
    assert rc.climb_rate_to_throttle(0.20) == 1770
    assert rc.climb_rate_to_throttle(-0.22) == 1122
    assert rc.climb_rate_to_throttle(5.0) == 2000
    assert rc.climb_rate_to_throttle(-5.0) == 1000
    legacy = rc.RcProfile(legacy_alt_hold=True)
    assert rc.climb_rate_to_throttle(0.5, legacy) == 1700
    assert rc.climb_rate_to_throttle(-0.3, legacy) == 1380


def test_rc_command_modes():
    c = rc.RcCommand()
    assert c.wire() == [1500, 1500, 1000, 1500, 1100, 1000, 1500, 1200]
    assert not c.armed_request and c.flight_mode == "alt_hold+mag"
    assert rc.RcCommand(aux4=1500, aux1=1500, aux3=1000).flight_mode == "raw+headfree"


def _sticks(sp, pos, yaw=0.0, vel=(0, 0, 0)):
    return PositionController().update(sp, pos, vel, yaw, 0.02)


def test_target_ahead_pitches_forward():
    roll, pitch, _, _ = _sticks(Setpoint(x=1.0, z=1.0), (0, 0, 1.0))
    assert pitch > 1500 and abs(roll - 1500) <= 1          # pitch > 1500 = forward (+X body)


def test_target_left_rolls_left():
    roll, pitch, _, _ = _sticks(Setpoint(y=1.0, z=1.0), (0, 0, 1.0))
    assert roll < 1500 and abs(pitch - 1500) <= 1          # roll > 1500 = right (-Y body) -> left is < 1500


def test_world_to_body_rotation():
    # vehicle facing +Y (yaw 90 deg); target at +Y world = straight ahead in body frame
    roll, pitch, _, _ = _sticks(Setpoint(y=1.0, z=1.0, yaw=math.pi / 2), (0, 0, 1.0), yaw=math.pi / 2)
    assert pitch > 1500 and abs(roll - 1500) <= 1


def test_altitude_and_deadband_edge():
    _, _, thr_up, _ = _sticks(Setpoint(z=1.5), (0, 0, 1.0))
    _, _, thr_dn, _ = _sticks(Setpoint(z=0.5), (0, 0, 1.0))
    assert thr_up > 1540 and thr_dn < 1460
    _, _, thr_small, _ = _sticks(Setpoint(z=1.06), (0, 0, 1.0))   # small error beyond z_min_err
    assert thr_small > 1500 + rc.ALT_HOLD_DEADBAND               # pushed out of the firmware deadband
    _, _, thr_tiny, _ = _sticks(Setpoint(z=1.01), (0, 0, 1.0))
    assert abs(thr_tiny - 1500) <= rc.ALT_HOLD_DEADBAND          # firmware holds


def test_yaw_left_target_uses_left_stick_beyond_deadzone():
    _, _, _, ys = _sticks(Setpoint(z=1.0, yaw=math.radians(45)), (0, 0, 1.0))
    assert ys < 1500 - rc.YAW_HOLD_DEADZONE                      # CCW (positive ENU yaw) = yaw stick < 1500
    _, _, _, ys = _sticks(Setpoint(z=1.0, yaw=math.radians(3)), (0, 0, 1.0))
    assert ys == 1500                                            # within tolerance: firmware heading hold


def test_diagonal_acceleration_respects_total_tilt_and_does_not_wind_up():
    ctrl = PositionController(Gains(tilt_max_deg=8.0))
    target = Setpoint(x=3.0, y=3.0)
    for _ in range(100):
        ctrl.update(target, (0, 0, 0), (0, 0, 0), 0.0, 0.02)
    pitch = math.radians(ctrl.last["pitch_deg"])
    roll = math.radians(ctrl.last["roll_deg"])
    assert math.isclose(math.acos(math.cos(pitch) * math.cos(roll)), math.radians(8.0))
    assert (ctrl.ix, ctrl.iy) == (0.0, 0.0)


def test_profile_accounts_for_stick_center_and_deadband():
    profile = rc.RcProfile(midrc=1520, roll_pitch_deadband=15, alt_hold_deadband=60)
    ctrl = PositionController(profile=profile)
    assert ctrl.update(Setpoint(), (0, 0, 0), (0, 0, 0), 0, 0.02) == (1520, 1520, 1500, 1520)
    assert rc.angle_to_stick(8.0, 20.0, profile) == rc.angle_to_stick(8.0, 20.0) + 15
    assert rc.climb_rate_to_throttle(0.20, profile) == 1780
