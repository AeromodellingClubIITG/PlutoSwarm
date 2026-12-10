"""
Mathematical utilities, formation slot generators, minimum-jerk polynomials,
and collision verification functions for the Pluto 1.2 Swarm Architecture.
Based on Inter IIT Tech Meet 15.0 - Drona Aviation Swarm Challenge Specification.
"""

import numpy as np


def min_jerk(u):
    """
    Minimum-jerk 5th-order polynomial time-scaling:
    s(u) = 10*u^3 - 15*u^4 + 6*u^5 for u in [0, 1].
    Ensures zero velocity and zero acceleration at both boundary endpoints.
    """
    u = np.clip(u, 0.0, 1.0)
    return 10.0 * (u**3) - 15.0 * (u**4) + 6.0 * (u**5)


def min_jerk_vel(u, T):
    """First time derivative ds/dt = s_dot(u)"""
    u = np.clip(u, 0.0, 1.0)
    return 30.0 * (u**2) * ((1.0 - u)**2) / max(1e-6, T)


def min_jerk_acc(u, T):
    """Second time derivative d2s/dt2 = s_ddot(u)"""
    u = np.clip(u, 0.0, 1.0)
    return 60.0 * u * (1.0 - u) * (1.0 - 2.0 * u) / max(1e-6, T**2)


def circle_radius(num_drones, arena_L=3.6, arena_W=3.6, d_safe=0.40):
    """
    Circle formation radius: keeps neighbouring slots >= 1.2 * d_safe apart,
    with nominal radius chosen to keep drones well within camera frustum and walls.
    """
    min_r = (d_safe * 1.20) / (2.0 * np.sin(np.pi / max(2, num_drones)))
    target_r = max(min_r, (d_safe * 1.50) / (2.0 * np.sin(np.pi / max(2, num_drones))))
    nominal = min(max(target_r, 0.42), min(arena_L, arena_W) * 0.25)
    return max(nominal, min_r)


def line_spacing(num_drones, arena_L=3.6, d_safe=0.40, usable_margin=0.60):
    """Line slot spacing: fit arena comfortably, >= 1.20 * d_safe, capped at 0.38 m."""
    return max(d_safe * 1.20, min(0.38, (arena_L - usable_margin) / max(1, num_drones - 1)))


def formation_circle_radius(num_drones, arena_L, arena_W, d_safe, formation=None):
    """Circle radius; formation['radius_max'] (e.g. camera field of view) caps it with an extra safety factor,
    but never below the radius that keeps neighbours >= 1.2 * d_safe apart."""
    if formation and "circle_radius" in formation:
        return formation["circle_radius"]
    r = circle_radius(num_drones, arena_L, arena_W, d_safe) + 0.10
    if formation and formation.get("radius_max") is not None:
        min_r = (d_safe * 1.20) / (2.0 * np.sin(np.pi / max(2, num_drones)))
        safe_rmax = float(formation["radius_max"]) * 0.82
        r = max(min(r, safe_rmax), min_r)
    return r


def formation_line_spacing(num_drones, arena_L, d_safe, formation=None):
    """Line spacing; formation['line_len_max'] caps the total length (never below 1.20 * d_safe spacing)."""
    if formation and "line_spacing" in formation:
        return formation["line_spacing"]
    sp = line_spacing(num_drones, arena_L, d_safe)
    if formation and formation.get("line_len_max") is not None and num_drones > 1:
        safe_len_max = float(formation["line_len_max"]) * 0.82
        sp = max(min(sp, safe_len_max / (num_drones - 1)), d_safe * 1.20)
    return sp


ORBIT_CENTER_RADIUS = 0.65    # nominal ring radius of the orbit_center formation (m)


def orbit_center_span_factor(num_drones):
    """Largest horizontal pair distance of the orbit_center formation divided by the ring radius R:
    the widest chord of the N - 1 ring slots (2 for an even ring), at least 1 (centre to ring)."""
    n_out = num_drones - 1
    if n_out < 2:
        return 1.0
    return max(1.0, 2.0 * np.sin(np.pi * (n_out // 2) / n_out))


def orbit_center_radius(num_drones, d_safe=0.40, r_cap=None):
    """
    Ring radius R of the orbit_center formation: nominal ORBIT_CENTER_RADIUS, capped at r_cap
    (camera view / pair span / room limits), but never below max(0.60, d_safe) (centre drone to ring)
    nor below the radius that keeps neighbouring ring slots >= 1.2 * d_safe apart.
    """
    if num_drones < 2:
        raise ValueError("orbit_center needs at least 2 drones (1 centre + ring)")
    n_out = num_drones - 1
    r_min = max(0.60, d_safe)
    if n_out >= 2:
        r_min = max(r_min, (d_safe * 1.20) / (2.0 * np.sin(np.pi / n_out)))
    r = max(ORBIT_CENTER_RADIUS, r_min)
    if r_cap is not None:
        r = min(r, float(r_cap))
    return max(r, r_min)


def orbit_center_params(num_drones, d_safe, formation=None, arena_L=3.6, arena_W=3.6):
    """(ring radius, ring phase): formation['orbit_radius'] / ['orbit_phase'] (set by UnifiedSwarmPlanner),
    else phase 0 and a radius sized to fit the arena minus 0.25 m and formation['radius_max'] * 0.82
    (the circle's camera safety factor)."""
    formation = formation or {}
    phase = float(formation.get("orbit_phase", 0.0))
    if "orbit_radius" in formation:
        return float(formation["orbit_radius"]), phase
    r_cap = min(arena_L, arena_W) / 2.0 - 0.25
    if formation.get("radius_max") is not None:
        r_cap = min(r_cap, float(formation["radius_max"]) * 0.82)
    return orbit_center_radius(num_drones, d_safe, r_cap), phase


def orbit_center_point(center, radius, slot, num_drones, d_theta=0.0, z_base=1.0, z_amp=0.0, wave_phase=0.0,
                       ring_phase=0.0):
    """
    Position of orbit_center slot `slot`: 0 = centre drone at (cx, cy), bouncing
    z = z_base + z_amp * sin(wave_phase); 1 .. N-1 = ring slot m = slot - 1 at angle 2 pi m / (N - 1) + d_theta
    (+ ring_phase, the ring's rotation) with the travelling wave z = z_base + z_amp * sin(wave_phase - m * 2 pi / (N - 1)).
    z_amp includes the wave envelope; wave_phase = wave_omega * t.
    """
    if slot == 0:
        return np.array([center[0], center[1], z_base + z_amp * np.sin(wave_phase)])
    n_out = num_drones - 1
    m = slot - 1
    theta = 2.0 * np.pi * m / n_out + ring_phase + d_theta
    return np.array([center[0] + radius * np.cos(theta), center[1] + radius * np.sin(theta),
                     z_base + z_amp * np.sin(wave_phase - m * 2.0 * np.pi / n_out)])


def wave_envelope(t, T_wave, t_ramp=2.0):
    """
    Smooth C2 bell envelope [0, 1] over duration T_wave:
    ramps smoothly from 0 to 1 over t_ramp, stays at 1, then ramps down to 0 over t_ramp.
    Ensures zero velocity and zero acceleration at wave boundaries (t=0 and t=T_wave).
    """
    t_ramp = min(t_ramp, T_wave / 3.0)
    if t <= 0.0 or t >= T_wave:
        return 0.0
    if t < t_ramp:
        return min_jerk(t / t_ramp)
    if t > T_wave - t_ramp:
        return min_jerk((T_wave - t) / t_ramp)
    return 1.0


def smooth_wave_angle(t, T_wave, t_ramp, omega):
    """
    Computes angle increment delta_theta(t) = integral_0^t omega(tau) dtau
    where omega(tau) ramps up with min_jerk from 0 to omega over t_ramp,
    stays constant at omega, and ramps down to 0 over t_ramp.
    At t=0: omega=0, domega/dt=0. At t=T_wave: omega=0, domega/dt=0.
    Eliminates angular velocity step jumps at start of orbit and transition to landing.
    """
    def G(u):
        u = np.clip(u, 0.0, 1.0)
        return 2.5 * (u**4) - 3.0 * (u**5) + (u**6)

    t_ramp = min(t_ramp, T_wave / 3.0)
    if t <= 0.0:
        return 0.0
    t_flat = T_wave - 2.0 * t_ramp
    ramp_area = 0.5 * omega * t_ramp

    if t < t_ramp:
        return omega * t_ramp * G(t / t_ramp)
    elif t <= t_ramp + t_flat:
        return ramp_area + omega * (t - t_ramp)
    elif t < T_wave:
        t_rem = T_wave - t
        total_area = 2.0 * ramp_area + omega * t_flat
        return total_area - omega * t_ramp * G(t_rem / t_ramp)
    else:
        return 2.0 * ramp_area + omega * t_flat


def get_formation_slots(num_drones=4, task="circle", center=(0.5, 0.5), z_base=1.0, arena_L=3.6, arena_W=3.6, d_safe=0.40,
                        formation=None):
    """
    Computes target formation slot coordinates Sk for k in {0, ..., N-1}.
    Automatically centers slots around the specified center (default: (0.5, 0.5)).
    Ensures inter-slot distance >= d_safe * 1.20.
    """
    slots = np.zeros((num_drones, 3))
    cx, cy = center[0], center[1]
    formation = formation or {}

    if task == "line":
        direction = np.asarray(formation.get("line_direction", (arena_L, arena_W)), dtype=float)
        direction = direction / np.linalg.norm(direction)
        spacing = formation_line_spacing(num_drones, max(arena_L, arena_W), d_safe, formation)
        for k in range(num_drones):
            off = (k - (num_drones - 1) / 2.0) * spacing
            slots[k] = [cx + off * direction[0], cy + off * direction[1], z_base]
    elif task == "orbit_center":
        # Slot 0 = centre drone; slots 1 .. N-1 on the ring around it.
        radius, ring_phase = orbit_center_params(num_drones, d_safe, formation, arena_L, arena_W)
        for k in range(num_drones):
            slots[k] = orbit_center_point((cx, cy), radius, k, num_drones, z_base=z_base, ring_phase=ring_phase)
    else:  # circle
        radius = formation_circle_radius(num_drones, arena_L, arena_W, d_safe, formation)
        for k in range(num_drones):
            theta = (2.0 * np.pi * k) / num_drones
            slots[k] = [cx + radius * np.cos(theta), cy + radius * np.sin(theta), z_base]

    return slots


def generate_random_floor_starts(num_drones=4, arena_L=3.6, arena_W=3.6, d_safe=0.40, margin=0.35, seed=None):
    """
    Generates stationary initial coordinates on the arena floor separated by >= d_safe * 1.15.
    """
    if seed is not None:
        np.random.seed(seed)

    positions = []
    attempts = 0
    while len(positions) < num_drones and attempts < 10000:
        attempts += 1
        cand = np.array([
            np.random.uniform(-arena_L / 2.0 + margin, arena_L / 2.0 - margin),
            np.random.uniform(-arena_W / 2.0 + margin, arena_W / 2.0 - margin),
            0.0
        ])
        if all(np.linalg.norm(cand[:2] - p[:2]) >= d_safe * 1.15 for p in positions):
            positions.append(cand)

    if len(positions) < num_drones:
        spacing = d_safe * 1.25
        cols = int(np.ceil(np.sqrt(num_drones)))
        positions = []
        for i in range(num_drones):
            r, c = divmod(i, cols)
            positions.append(np.array([(c - cols / 2.0 + 0.5) * spacing, (r - cols / 2.0 + 0.5) * spacing, 0.0]))

    return np.array(positions)


def audit_trajectory_safety(traj, d_safe=0.40):
    """
    Performs rigorous 3D spatial safety audit across all time steps and all drone pairs.
    Returns:
        min_dist: Minimum observed Euclidean distance between any two drones.
        is_safe: True if min_dist >= d_safe.
        worst_pair: (drone_i, drone_j, step_index).
    Vectorised over time (O(N^2) pairs), so it stays fast for 10+ drones.
    """
    num_drones = traj.shape[0]
    if num_drones < 2:
        return float("inf"), True, None
    ii, jj = np.triu_indices(num_drones, k=1)
    d = np.linalg.norm(traj[ii] - traj[jj], axis=2)        # (pairs, steps)
    p, t = np.unravel_index(int(np.argmin(d)), d.shape)
    min_dist = float(d[p, t])
    return min_dist, bool(min_dist >= d_safe), (int(ii[p]), int(jj[p]), int(t))


def separation_recovery_targets(positions, pair, nominal, floor, restart_distance, fence):
    """Find a horizontal retreat for a close pair, checking all simultaneous paths."""
    i, j = pair
    axis = positions[i, :2] - positions[j, :2]
    length = np.linalg.norm(axis)
    if length < 1e-6 or any(not fence.contains(*p) for p in positions):
        return None
    axis /= length
    pairs = np.triu_indices(len(positions), k=1)
    start_delta = positions[pairs[0]] - positions[pairs[1]]
    start_dist = np.linalg.norm(start_delta, axis=1)
    required = np.maximum(floor, np.minimum(start_dist, nominal))
    # Candidates: move only the pair, then (for rows/lines, where the neighbours would be squeezed)
    # spread the whole formation along the pair axis, each drone away from the pair's midpoint.
    mid = 0.5 * (positions[i, :2] + positions[j, :2])
    side = np.sign(np.round((positions[:, :2] - mid) @ axis, 6))
    side[i], side[j] = 1.0, -1.0
    candidates = [("pair", a, b) for a, b in ((0.12, 0.12), (0.24, 0.0), (0.0, 0.24))]
    candidates += [("spread", s_, s_) for s_ in (0.10, 0.15, 0.20)]
    for kind, a, b in candidates:
        targets = positions.copy()
        if kind == "pair":
            targets[i, :2] += a * axis
            targets[j, :2] -= b * axis
        else:
            targets[:, :2] += a * side[:, None] * axis
        for k, point in enumerate(targets):
            if fence.room is not None:
                point[:2], _, _ = fence.room.guard_horizontal(point[:2], (0.0, 0.0),
                                                               point[:2], (0.0, 0.0), 0.0)
            targets[k] = fence.clamp(*point, inset=0.03)
        end_delta = targets[pairs[0]] - targets[pairs[1]]
        delta = end_delta - start_delta
        s = np.clip(-np.sum(start_delta * delta, axis=1) / np.maximum(np.sum(delta * delta, axis=1), 1e-12), 0, 1)
        nearest = np.linalg.norm(start_delta + s[:, None] * delta, axis=1)
        # Only the conflicting pair must reach the restart distance; the others must not get closer.
        conflict = (pairs[0] == min(i, j)) & (pairs[1] == max(i, j))
        if np.all(nearest >= required - 1e-6) and np.all(np.linalg.norm(end_delta[conflict], axis=1) >= restart_distance + 0.02):
            return targets
    return None


def formation_extent_warnings(traj, arena_L=3.6, arena_W=3.6, max_pair_span=None):
    """
    Returns human-readable warnings if the planned XY footprint is larger than the arena, or (when
    max_pair_span is given) any two drones are planned further apart horizontally than that.
    The planner does not know where the arena is in world coordinates, so only the size is checked.
    """
    warnings = []
    if max_pair_span is not None and traj.shape[0] > 1:
        ii, jj = np.triu_indices(traj.shape[0], k=1)
        span = float(np.max(np.linalg.norm(traj[ii, :, :2] - traj[jj, :, :2], axis=2)))
        if span > max_pair_span + 1e-6:
            warnings.append(f"planned pair span {span:.2f} m exceeds {max_pair_span:.2f} m")
    span_x = float(np.ptp(traj[:, :, 0]))
    span_y = float(np.ptp(traj[:, :, 1]))
    if span_x > arena_L or span_y > arena_W:
        warnings.append(
            f"planned footprint {span_x:.2f} x {span_y:.2f} m exceeds arena {arena_L:.1f} x {arena_W:.1f} m"
        )
    return warnings
