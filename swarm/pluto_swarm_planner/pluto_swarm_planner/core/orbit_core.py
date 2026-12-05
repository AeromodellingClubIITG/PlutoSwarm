"""Pure math for the two-drone diametric orbit (no ROS imports, so it is unit-testable).

Picture: a circle of radius R around centre C. Drone A sits at angle theta, drone B at
theta + pi, so they always face each other across the diameter and are exactly 2R apart.
Everything below answers one of three questions:

1. Where on the circle should each drone enter?          -> choose_entry_angle
2. Can both fly there at the same time without meeting?  -> min_pair_separation / plan_transit
3. While orbiting, how big must R be and how fast can we spin?
                                                          -> required_radius, omega_limit, ...
"""

import math

import numpy as np


def wrap_pi(a):
    """Wrap an angle to (-pi, pi]."""
    return math.atan2(math.sin(a), math.cos(a))


def circle_point(center, radius, theta):
    """Point on the circle at angle theta (rad, world ENU, 0 = +x, counter-clockwise positive)."""
    return np.array([center[0] + radius * math.cos(theta), center[1] + radius * math.sin(theta)])


# --------------------------------------------------------------------------- 1. entry points
def choose_entry_angle(pos_a, pos_b, center, radius, step_deg=1.0):
    """Angle theta0 for drone A (B gets theta0 + pi) that minimises the total XY travel.

    Sweeping the full circle also covers the "swapped" assignment (A on B's side), so the
    closest drone always takes the closest slot.
    """
    pa, pb = np.asarray(pos_a[:2], float), np.asarray(pos_b[:2], float)
    best, best_cost = 0.0, math.inf
    for k in range(int(round(360.0 / step_deg))):
        th = math.radians(k * step_deg)
        cost = (np.linalg.norm(pa - circle_point(center, radius, th))
                + np.linalg.norm(pb - circle_point(center, radius, th + math.pi)))
        if cost < best_cost:
            best, best_cost = th, cost
    return best, best_cost


# --------------------------------------------------------------------------- 2. transit check
def min_jerk_s(u):
    """Minimum-jerk progress 0 -> 1 (zero velocity and acceleration at both ends)."""
    u = min(max(u, 0.0), 1.0)
    return 10 * u ** 3 - 15 * u ** 4 + 6 * u ** 5


def min_jerk_sdot(u, duration):
    u = min(max(u, 0.0), 1.0)
    return 30 * u ** 2 * (1 - u) ** 2 / max(duration, 1e-6)


def min_pair_separation(a0, a1, b0, b1, samples=200):
    """Smallest 3D distance between A and B when both move a0->a1 and b0->b1 on the same
    minimum-jerk clock (they start and arrive together)."""
    a0, a1, b0, b1 = (np.asarray(v, float) for v in (a0, a1, b0, b1))
    best = math.inf
    for k in range(samples + 1):
        s = min_jerk_s(k / samples)
        best = min(best, float(np.linalg.norm((a0 + s * (a1 - a0)) - (b0 + s * (b1 - b0)))))
    return best


def plan_transit(pos_a, pos_b, goal_a, goal_b, clearance, dz):
    """Decide how to fly both drones to their entry points.

    Returns (plan, min_sep):
      plan = "direct"  - fly together at the same height, clearance is kept
      plan = "z_slice" - B flies `dz` higher during the XY move (climb, move, descend)
      plan = None      - not even the height split keeps `clearance`; caller must abort
    """
    direct = min_pair_separation(pos_a, goal_a, pos_b, goal_b)
    if direct >= clearance:
        return "direct", direct
    up = np.array([0.0, 0.0, dz])
    sliced = min_pair_separation(pos_a, goal_a, np.asarray(pos_b, float) + up, np.asarray(goal_b, float) + up)
    if sliced >= clearance:
        return "z_slice", sliced
    return None, max(direct, sliced)


# --------------------------------------------------------------------------- 3. orbit limits
def required_radius(d_safe, sep_margin, err_a, err_b):
    """Smallest R that still keeps the drones `d_safe + sep_margin` apart in the worst case.

    Setpoints are 2R apart. If each drone can be off its setpoint by err_a / err_b (filtered
    tracking error), the true separation can shrink to 2R - err_a - err_b. Solve for R.
    """
    return 0.5 * (d_safe + sep_margin + err_a + err_b)


def fence_radius(center, room_center=None, room_half=None, cam_center=None, cam_half=None):
    """Largest R whose whole circle stays inside the room-wall box and the camera-view box."""
    r = math.inf
    for c, half in ((room_center, room_half), (cam_center, cam_half)):
        if c is None or half is None:
            continue
        r = min(r, half[0] - abs(center[0] - c[0]), half[1] - abs(center[1] - c[1]))
    return r


def radius_target(r_request, r_need, r_min, r_max):
    """Radius we steer towards: the requested one, grown when safety needs it, clipped to limits.

    Returns (target, feasible). feasible = False when safety needs more than r_max allows.
    """
    target = min(max(r_request, r_need, r_min), r_max)
    return target, r_need <= r_max + 1e-9


def rate_limit(current, target, max_rate, dt):
    step = max_rate * dt
    return current + min(max(target - current, -step), step)


def omega_limit(radius, v_tan_max, a_cen_max):
    """Fastest spin allowed at this radius: tangential speed v = R*w and centripetal
    acceleration a = R*w^2 must both stay inside what the position controller can track."""
    r = max(radius, 1e-3)
    return min(v_tan_max / r, math.sqrt(a_cen_max / r))


def speed_governor(err, err_slow, err_stop, floor=0.0):
    """Scale 1 -> floor as the worst tracking error grows from err_slow to err_stop.

    If a drone lags its setpoint, spinning slower lets it catch up, which also keeps the pair
    diametrically opposite (the setpoints are opposite by construction; the drones are only
    opposite if they track them).
    """
    if err <= err_slow:
        return 1.0
    if err >= err_stop:
        return floor
    return max(floor, 1.0 - (err - err_slow) / max(err_stop - err_slow, 1e-6))


def opposition_error(pos_a, pos_b, center):
    """How far (rad) the measured pair is from being exactly opposite: wrap(phiA - phiB - pi)."""
    phi_a = math.atan2(pos_a[1] - center[1], pos_a[0] - center[0])
    phi_b = math.atan2(pos_b[1] - center[1], pos_b[0] - center[0])
    return wrap_pi(phi_a - phi_b - math.pi)


def orbit_setpoints(center, radius, radius_rate, theta, omega, z):
    """Position + velocity feed-forward for A (theta) and B (theta + pi).

    velocity = d/dt [C + R(cos th, sin th)] = R*w*(-sin th, cos th) + Rdot*(cos th, sin th)
    """
    out = []
    for th in (theta, theta + math.pi):
        c, s = math.cos(th), math.sin(th)
        pos = (center[0] + radius * c, center[1] + radius * s, z)
        vel = (-radius * omega * s + radius_rate * c, radius * omega * c + radius_rate * s, 0.0)
        out.append((pos, vel, th))
    return out
