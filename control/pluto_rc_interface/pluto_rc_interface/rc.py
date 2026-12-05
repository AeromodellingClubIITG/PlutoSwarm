"""
Internal RC representation for Pluto 1.2 / Magis V2 (Receiver_Mode Rx_ESP).

All channel semantics are taken from the firmware at the pinned commit (see docs/rc_interface.md).
Pure Python, no ROS / Gazebo.
"""
from dataclasses import dataclass, field
from functools import lru_cache
import time

# --- firmware constants (Magis V2, verified in source and SITL)
RC_MID = 1500
THROTTLE_LOW = 1000
ARM_ON = 1500            # AUX4 1300-2100 = ARM (and ANGLE for 900-2100)
ARM_OFF = 1200           # AUX4 < 1300 = disarm (value used by plutocontrol)
AUX1_MAG = 1100          # AUX1 900-1300  = MAG mode (heading hold, sticks NOT rotated)
AUX1_HEADFREE = 1500     # AUX1 1300-1700 = HEADFREE (heading hold, sticks rotated to arming heading)
AUX2_DEV_OFF = 1000      # AUX2 1450-1550 = developer mode (user plutoLoop()); keep off
AUX3_ALT_HOLD = 1500     # AUX3 1300-2100 = BARO (altitude hold)
AUX3_RAW = 1000          # AUX3 < 1300    = raw throttle

ALT_HOLD_DEADBAND = 40               # |throttle - 1500| <= 40 holds altitude
ALT_HOLD_MAX_UP_CMS = 40
ALT_HOLD_MAX_DOWN_CMS = 30
MAX_ANGLE_DEG = 20.0                 # max_angle_inclination 200 (0.1 deg units)
RC_RATE8 = 90                        # controlRateConfig defaults (config.cpp resetControlRateConfig)
RC_EXPO8 = 65
YAW_HOLD_DEADZONE = 300              # MAG/HEADFREE heading hold ignores |yaw - 1500| < 300


def clamp(v, lo, hi):
    return lo if v < lo else hi if v > hi else v


@dataclass
class RcCommand:
    """One RC frame. Wire order of MSP_SET_RAW_RC: roll, pitch, throttle, yaw, aux1..aux4."""
    roll: int = RC_MID
    pitch: int = RC_MID
    throttle: int = THROTTLE_LOW
    yaw: int = RC_MID
    aux1: int = AUX1_MAG
    aux2: int = AUX2_DEV_OFF
    aux3: int = AUX3_ALT_HOLD
    aux4: int = ARM_OFF
    stamp: float = field(default_factory=time.time)

    @classmethod
    def neutral(cls, profile, **channels):
        return cls(roll=profile.midrc, pitch=profile.midrc, yaw=profile.midrc, **channels)

    @property
    def armed_request(self) -> bool:
        return 1300 <= self.aux4 <= 2100

    @property
    def flight_mode(self) -> str:
        alt = "alt_hold" if 1300 <= self.aux3 <= 2100 else "raw"
        if 900 <= self.aux1 < 1300:
            head = "mag"
        elif 1300 <= self.aux1 < 1700:
            head = "headfree"
        else:
            head = "none"
        return f"{alt}+{head}"

    def wire(self):
        return [int(clamp(v, 900, 2100)) for v in
                (self.roll, self.pitch, self.throttle, self.yaw, self.aux1, self.aux2, self.aux3, self.aux4)]


@dataclass(frozen=True)
class RcProfile:
    legacy_alt_hold: bool = False
    alt_hold_deadband: int = ALT_HOLD_DEADBAND
    midrc: int = RC_MID
    roll_pitch_deadband: int = 0
    rate8: int = RC_RATE8
    expo8: int = RC_EXPO8
    max_angle_deg: float = MAX_ANGLE_DEG

    def __post_init__(self):
        if not (0 <= self.alt_hold_deadband <= 250 and 0 <= self.roll_pitch_deadband <= 250
                and 1400 <= self.midrc <= 1600 and 0 < self.rate8 <= 255 and 0 <= self.expo8 <= 100
                and 0 < self.max_angle_deg < 90):
            raise ValueError("invalid firmware RC profile")

    @property
    def minimum_climb_rate(self):
        return (self.alt_hold_deadband + 1) / 400.0 if self.legacy_alt_hold else 0.01


DEFAULT_PROFILE = RcProfile()


def climb_rate_to_throttle(vz_m_s: float, profile: RcProfile = DEFAULT_PROFILE) -> int:
    """Convert a climb rate to a throttle channel accepted by the active firmware."""
    if profile.legacy_alt_hold:
        vz = clamp(vz_m_s, -1.0, 1.2)
        return round(RC_MID + 400.0 * vz)

    cap = ALT_HOLD_MAX_UP_CMS if vz_m_s > 0 else ALT_HOLD_MAX_DOWN_CMS
    rate = round(min(abs(vz_m_s) * 100, cap))
    if not rate:
        return RC_MID
    deadband = profile.alt_hold_deadband
    offset = deadband + (rate * (500 - deadband) + cap - 1) // cap
    return RC_MID + (offset if vz_m_s > 0 else -offset)


@lru_cache(maxsize=8)
def _pitch_roll_lookup(rate8=RC_RATE8, expo8=RC_EXPO8):
    # io/rc_curves.cpp generatePitchRollCurve
    return [(2500 + expo8 * (i * i - 25)) * i * rate8 // 2500 for i in range(6)]


_LOOKUP = _pitch_roll_lookup()


def stick_to_angle_deg(stick_offset: float) -> float:
    """Firmware path: |rcData-1500| -> lookupPitchRollRC (interpolated, mw.cpp) -> rcCommand;
    pidRewrite angle mode: desired angle (0.1 deg) = constrain(2 * rcCommand, +-max_angle_inclination)."""
    tmp = min(abs(stick_offset), 500.0)
    i = min(int(tmp // 100), 4)
    cmd = _LOOKUP[i] + (tmp - i * 100) * (_LOOKUP[i + 1] - _LOOKUP[i]) / 100.0
    ang = min(2 * cmd, MAX_ANGLE_DEG * 10) / 10.0
    return ang if stick_offset >= 0 else -ang


def angle_to_stick(angle_deg: float, limit_deg: float, profile: RcProfile = DEFAULT_PROFILE) -> int:
    """Inverse of stick_to_angle_deg: stick offset (us from 1500) that makes Magis V2 target this tilt."""
    a = min(abs(clamp(angle_deg, -limit_deg, limit_deg)), profile.max_angle_deg)
    if not a:
        return 0
    lookup = _pitch_roll_lookup(profile.rate8, profile.expo8)
    cmd = a * 10 / 2.0                       # rcCommand
    for i in range(5):
        if cmd <= lookup[i + 1]:
            span = lookup[i + 1] - lookup[i]
            off = i * 100 + (100.0 * (cmd - lookup[i]) / span if span else 0.0)
            break
    else:
        off = 500.0
    offset = min(round(off) + profile.roll_pitch_deadband, 500)
    return offset if angle_deg > 0 else -offset


def manual_alt_hold_command(roll, pitch, throttle, yaw, gains, profile: RcProfile = DEFAULT_PROFILE):
    """Limit manual sticks while preserving the firmware's stabilization modes."""
    tilt = angle_to_stick(gains.tilt_max_deg, profile.max_angle_deg, profile)
    return RcCommand(
        roll=clamp(roll, profile.midrc - tilt, profile.midrc + tilt),
        pitch=clamp(pitch, profile.midrc - tilt, profile.midrc + tilt),
        throttle=clamp(throttle, climb_rate_to_throttle(-gains.v_max_down, profile),
                      climb_rate_to_throttle(gains.v_max_up, profile)),
        yaw=yaw,
        aux4=ARM_ON,
    )
