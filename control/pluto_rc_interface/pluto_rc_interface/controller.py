"""
Position / velocity controller for one Pluto 1.2, producing Magis V2 RC sticks.

    pose source (x, y, z, yaw) --> PositionController.update() --> roll, pitch, throttle, yaw sticks

The firmware does the inner loops (angle-mode attitude, alt-hold vertical velocity, heading hold);
this controller only closes the outer position/velocity loops:

  * horizontal: position error -> desired velocity -> PI on velocity -> desired acceleration ->
    tilt angle (atan(a/g)) -> inverse of the firmware stick curve (rc.angle_to_stick).
    World (ENU) -> body conversion uses the pose-source yaw; MAG mode (AUX1 1100) is used so the
    firmware does NOT rotate the sticks (HEADFREE would).
  * vertical: altitude error -> desired climb rate -> alt-hold throttle 1500 + 400 * vz
    (the firmware's own vertical velocity loop tracks it). Inside the firmware's +-40 deadband the
    firmware holds its own baro altitude; a minimum correction is applied once the error exceeds
    z_min_err so the pose source, not the baro, sets the final altitude.
  * yaw: firmware heading hold keeps the heading while the yaw stick is within +-300; to turn,
    the controller deflects beyond the dead zone and releases near the target.

Pure Python (no ROS, no Gazebo): usable unchanged on hardware.
"""
import math
from dataclasses import dataclass

from . import rc

G = 9.80665


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


@dataclass
class Gains:
    kp_xy: float = 2.2          # 1/s   position error -> velocity (crisp horizontal response)
    kv_xy: float = 2.4          # 1/s   velocity error -> acceleration
    ki_xy: float = 0.35         # 1/s^2 velocity error integral -> acceleration (wind / trim)
    i_max_xy: float = 0.8       # m/s^2 integral clamp
    v_max_xy: float = 0.85      # m/s   max horizontal velocity (allows tracking fast slides)
    tilt_max_deg: float = 15.0  # max tilt angle for acceleration authority
    kp_z: float = 2.2           # 1/s   altitude error -> climb rate (crisp wave tracking)
    ki_z: float = 0.6           # 1/s^2 altitude error integral -> climb rate
    i_max_z: float = 0.30       # m/s   integral clamp
    v_max_up: float = 0.9       # m/s   allows tracking vertical waves and slice climbs
    v_max_down: float = 0.7     # m/s   allows tracking descending wave half-cycles
    z_min_err: float = 0.03     # m: beyond this error, always command at least the deadband edge
    yaw_tol_deg: float = 8.0    # release the yaw stick within this error
    yaw_turn_stick: int = 360   # |yaw stick - 1500| used to turn (must exceed the 300 dead zone)
    ff_xy: float = 1.0          # planner velocity feedforward scale
    ff_z: float = 1.0


@dataclass
class Setpoint:
    x: float = 0.0
    y: float = 0.0
    z: float = 0.0
    yaw: float = 0.0
    vx: float = 0.0             # velocity feed-forward / velocity command (world frame)
    vy: float = 0.0
    vz: float = 0.0
    velocity_mode: bool = False  # True: track (vx, vy, vz) and move the position setpoint along


class PositionController:
    def __init__(self, gains: Gains = None, profile: rc.RcProfile = rc.DEFAULT_PROFILE):
        self.g = gains or Gains()
        self.profile = profile
        self.ix = self.iy = self.iz = 0.0
        self.last = {}

    def reset(self):
        self.reset_xy()
        self.iz = 0.0

    def reset_xy(self):
        self.ix = self.iy = 0.0

    def update(self, sp: Setpoint, pos, vel, yaw, dt, integrate_z=True):
        """pos, vel: (x, y, z) world ENU from the pose source; yaw rad. Returns (roll, pitch, throttle, yaw)
        stick values in us. In velocity mode the caller's setpoint position is advanced in place."""
        g = self.g
        dt = max(1e-3, min(dt, 0.1))
        if sp.velocity_mode:
            # integrate the commanded velocity into the position setpoint, kept close to the vehicle
            sp.x += sp.vx * dt
            sp.y += sp.vy * dt
            sp.z += sp.vz * dt
            for k, p in (("x", pos[0]), ("y", pos[1])):
                setattr(sp, k, p + rc.clamp(getattr(sp, k) - p, -0.3, 0.3))

        # ---- horizontal
        ff_xy = 1.0 if sp.velocity_mode else g.ff_xy
        vdx = ff_xy * sp.vx + g.kp_xy * (sp.x - pos[0])
        vdy = ff_xy * sp.vy + g.kp_xy * (sp.y - pos[1])
        n = math.hypot(vdx, vdy)
        if n > g.v_max_xy:
            vdx, vdy = vdx * g.v_max_xy / n, vdy * g.v_max_xy / n
        ex, ey = vdx - vel[0], vdy - vel[1]
        tilt_limit = min(g.tilt_max_deg, self.profile.max_angle_deg)
        accel_limit = G * math.tan(math.radians(tilt_limit))
        ix = rc.clamp(self.ix + g.ki_xy * ex * dt, -g.i_max_xy, g.i_max_xy)
        iy = rc.clamp(self.iy + g.ki_xy * ey * dt, -g.i_max_xy, g.i_max_xy)
        ax, ay = g.kv_xy * ex + self.ix, g.kv_xy * ey + self.iy
        next_ax, next_ay = g.kv_xy * ex + ix, g.kv_xy * ey + iy
        next_accel = math.hypot(next_ax, next_ay)
        if next_accel <= accel_limit or next_accel < math.hypot(ax, ay):
            self.ix, self.iy = ix, iy
            ax, ay = next_ax, next_ay
        accel = math.hypot(ax, ay)
        if accel > accel_limit:
            ax, ay = ax * accel_limit / accel, ay * accel_limit / accel
        # World -> body (x forward, y left).
        c, s = math.cos(yaw), math.sin(yaw)
        abx, aby = c * ax + s * ay, -s * ax + c * ay
        pitch_deg = math.degrees(math.atan2(abx, G))
        roll_deg = math.degrees(math.atan2(-aby, math.hypot(G, abx)))
        pitch = self.profile.midrc + rc.angle_to_stick(pitch_deg, tilt_limit, self.profile)
        roll = self.profile.midrc + rc.angle_to_stick(roll_deg, tilt_limit, self.profile)

        # ---- vertical (alt hold)
        ez = sp.z - pos[2]
        if integrate_z and not sp.vz and abs(ez) > g.z_min_err:
            self.iz = rc.clamp(self.iz + g.ki_z * ez * dt, -g.i_max_z, g.i_max_z)
        ff_z = 1.0 if sp.velocity_mode else g.ff_z
        vz = rc.clamp(ff_z * sp.vz + g.kp_z * ez + self.iz, -g.v_max_down, g.v_max_up)
        min_rate = self.profile.minimum_climb_rate
        if not sp.vz and abs(ez) <= g.z_min_err:
            vz = 0.0
        elif not sp.vz and abs(vz) < min_rate:
            vz = math.copysign(min_rate, ez)
        thr = rc.climb_rate_to_throttle(vz, self.profile)

        # ---- yaw (firmware heading hold inside the dead zone)
        eyaw = wrap(sp.yaw - yaw)
        if abs(math.degrees(eyaw)) > g.yaw_tol_deg:
            # yaw stick > 1500 = clockwise = negative ENU yaw rate
            ys = self.profile.midrc - g.yaw_turn_stick * (1 if eyaw > 0 else -1)
        else:
            ys = self.profile.midrc

        self.last = dict(vdx=vdx, vdy=vdy, ax=ax, ay=ay, pitch_deg=pitch_deg, roll_deg=roll_deg, vz=vz, ez=ez, iz=self.iz,
                         eyaw_deg=math.degrees(eyaw))
        return int(roll), int(pitch), int(thr), int(ys)
