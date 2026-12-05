"""
Method 1: One-by-One Sequential Priority Obstacle-Avoiding Splines + Wave + Landing
Based on Section 3.2 of the Inter IIT Tech Meet 15.0 Swarm Specification.
"""

import numpy as np
from scipy.optimize import linear_sum_assignment

try:
    from ..core.math_utils import (min_jerk, get_formation_slots, generate_random_floor_starts,
                                   wave_envelope, smooth_wave_angle,
                                   orbit_center_params, orbit_center_point)
except ImportError:
    from pluto_swarm_planner.core.math_utils import (min_jerk, get_formation_slots, generate_random_floor_starts,
                                                     wave_envelope, smooth_wave_angle,
                                   orbit_center_params, orbit_center_point)


class Method1SequentialSwarmPlanner:
    def __init__(self, num_drones=4, arena_L=3.6, arena_W=3.6, d_safe=0.40, dt=0.05):
        self.N = num_drones
        self.L = arena_L
        self.W = arena_W
        self.d_safe = d_safe
        self.dt = dt
        self.formation = None      # optional formation size overrides (set by UnifiedSwarmPlanner)
        self.region = None         # optional callable(points (M,3)) -> bool array "inside allowed region"

    def generate_random_floor_starts(self, margin=0.35, seed=None):
        return generate_random_floor_starts(self.N, self.L, self.W, self.d_safe, margin, seed)

    def get_formation_slots(self, task="circle", center=(0.5, 0.5), z_base=1.0):
        return get_formation_slots(self.N, task, center, z_base, self.L, self.W, self.d_safe, self.formation)

    def plan_full_mission(self, init_pos, task="circle", center=None, z_hover=0.55, z_base=1.0,
                          T_hover=1.8, T_single_move=1.2, T_settle=1.5, T_wave=10.0, T_land=2.5,
                          wave_amp=0.25, wave_omega=2.5, circle_omega=0.5, sync_same_z=False):
        """
        Executes complete 3-stage mission:
        Stage 1: Sequential priority obstacle-avoiding splines into slots + stabilization hold.
        Stage 2: Synchronized Line Wave or Orbiting Circle Wave (with smooth acceleration and despinning).
        Stage 3: Precision minimum-jerk vertical touchdown from stationary hover.
        """
        if center is None:
            center = (float(np.mean(init_pos[:, 0])), float(np.mean(init_pos[:, 1])))

        slots = self.get_formation_slots(task=task, center=center, z_base=z_base)

        # Part 1 Step 1: Hungarian slot matching & descending distance priority move order
        cost = np.linalg.norm(init_pos[:, None, :2] - slots[None, :, :2], axis=2) ** 2
        _, slot_idx = linear_sum_assignment(cost)
        assigned_slots = slots[slot_idx]

        dists = np.linalg.norm(init_pos[:, :2] - assigned_slots[:, :2], axis=1)
        move_order = np.argsort(-dists)

        s_hover = int(T_hover / self.dt)
        s_move = int(T_single_move / self.dt)
        s_seq = self.N * s_move
        s_settle = int(T_settle / self.dt)
        s_wave = int(T_wave / self.dt)
        s_land = int(T_land / self.dt)
        total_steps = s_hover + s_seq + s_settle + s_wave + s_land

        traj = np.zeros((self.N, total_steps, 3))
        labels = [""] * total_steps

        # PART 1A: Synchronized Vertical Lift to Hover Altitude
        for step in range(s_hover):
            s = min_jerk(step / max(1, s_hover - 1))
            for i in range(self.N):
                traj[i, step] = [init_pos[i, 0], init_pos[i, 1], (1.0 - s) * init_pos[i, 2] + s * z_hover]  # from actual start z
            labels[step] = "PART 1A: Synchronized Vertical Lift to Hover Altitude"

        # Initialize slots for sequential transitions
        current_pos = np.copy(traj[:, s_hover - 1, :])

        # PART 1B: Sequential Obstacle-Avoiding Transit
        # One drone moves at a time; all others are static obstacles. For each move we search
        # bell-shaped detours (lateral both sides + climb) against ALL static drones and take the
        # smallest detour that keeps >= clear_req clearance. If the next drone in priority order has
        # no clear detour (e.g. its slot is boxed in by drones still at their pads), a later drone
        # moves first. This replaces the old single-obstacle nudge that only scaled to ~4-5 drones.
        u_samples = np.arange(s_move) / max(1, s_move - 1)
        s_samples = min_jerk(u_samples)
        bell_samples = 4.0 * u_samples * (1.0 - u_samples)
        clear_req = self.d_safe * 1.10
        lateral_mags = np.array([0.0, 0.5, 0.75, 1.0, 1.25, 1.5]) * self.d_safe
        climbs = np.array([0.0, 0.20, 0.40, 0.60])

        def path_for(p_start, p_goal, nudge):
            return ((1.0 - s_samples)[:, None] * p_start + s_samples[:, None] * p_goal
                    + bell_samples[:, None] * nudge)

        def best_detour(drone, cur):
            p_start, p_goal = cur[drone], assigned_slots[drone]
            others = np.array([cur[o] for o in range(self.N) if o != drone])
            d2 = p_goal[:2] - p_start[:2]
            n2 = np.array([-d2[1], d2[0]]) / max(1e-4, np.linalg.norm(d2))
            best = None   # (meets_req, -cost, clearance, nudge)
            for dz in climbs:
                for mag in lateral_mags:
                    for sign in ((1.0,) if mag == 0.0 else (1.0, -1.0)):
                        nudge = np.array([sign * mag * n2[0], sign * mag * n2[1], dz])
                        path = path_for(p_start, p_goal, nudge)
                        clr = (float(np.min(np.linalg.norm(path[:, None, :] - others[None], axis=2)))
                               if len(others) else float("inf"))
                        if self.region is not None and not np.all(self.region(path)):
                            clr = min(clr, 0.0)       # leaves the allowed region (camera view): never preferred
                        key = (clr >= clear_req, -(mag + dz), clr)
                        if best is None or key > best[:3]:
                            best = key + (nudge,)
            return best

        remaining = list(move_order)
        m_idx = 0
        while remaining:
            pick, pick_res = None, None
            for cand in remaining:
                res = best_detour(cand, current_pos)
                if res[0]:
                    pick, pick_res = cand, res
                    break
                if pick_res is None or res[2] > pick_res[2]:
                    pick, pick_res = cand, res   # fallback: best clearance found (audit will flag it)
            drone = pick
            remaining.remove(drone)
            nudge_vec = pick_res[3]
            path = path_for(current_pos[drone], assigned_slots[drone], nudge_vec)

            start_step = s_hover + m_idx * s_move
            for step in range(s_move):
                g_idx = start_step + step
                traj[:, g_idx] = current_pos          # others hold position
                traj[drone, g_idx] = path[step]
                labels[g_idx] = f"PART 1B: Sequential Transit - Drone {drone+1} to Slot {slot_idx[drone]+1}"

            current_pos[drone] = np.copy(assigned_slots[drone])
            m_idx += 1

        # PART 1C: Brief Settle Hold at Nominal Slot Coordinates
        for step in range(s_settle):
            g_idx = s_hover + s_seq + step
            for i in range(self.N):
                traj[i, g_idx] = [assigned_slots[i, 0], assigned_slots[i, 1], z_base]
            labels[g_idx] = "PART 1C: Stabilizing Formation at Nominal Height"

        # PART 2: Synchronized Wave Showcase with Smooth Deceleration / Despin
        wave_start = s_hover + s_seq + s_settle
        t_ramp = min(2.0, T_wave / 4.0)
        if task == "orbit_center":
            orbit_r, orbit_ph = orbit_center_params(self.N, self.d_safe, self.formation, self.L, self.W)
        for step in range(s_wave):
            g_idx = wave_start + step
            t = step * self.dt
            env = wave_envelope(t, T_wave, t_ramp)

            if task == "line":
                for i in range(self.N):
                    k = slot_idx[i]
                    z_w = z_base + env * wave_amp * np.sin(wave_omega * t - k * (2.0 * np.pi / self.N))
                    traj[i, g_idx] = [assigned_slots[i, 0], assigned_slots[i, 1], z_w]
                labels[g_idx] = "PART 2: Static Line Spatial Wave"
            elif task == "orbit_center":
                # Slot 0 bounces at the centre; slots 1 .. N-1 orbit it with a travelling wave.
                d_theta = smooth_wave_angle(t, T_wave, t_ramp, circle_omega)
                z_amp = 0.0 if sync_same_z else env * wave_amp
                for i in range(self.N):
                    traj[i, g_idx] = orbit_center_point(center, orbit_r, slot_idx[i], self.N, d_theta,
                                                        z_base, z_amp, wave_omega * t, orbit_ph)
                labels[g_idx] = "PART 2: Orbit-Center Wave Formation"
            else:
                d_theta = smooth_wave_angle(t, T_wave, t_ramp, circle_omega)
                for i in range(self.N):
                    k = slot_idx[i]
                    theta = (2.0 * np.pi * k) / self.N + d_theta
                    cx, cy = center[0], center[1]
                    r = np.linalg.norm(assigned_slots[i, :2] - np.array([cx, cy]))
                    z_w = z_base if sync_same_z else z_base + env * wave_amp * np.sin(wave_omega * t - k * (2.0 * np.pi / self.N))
                    traj[i, g_idx] = [cx + r * np.cos(theta), cy + r * np.sin(theta), z_w]
                labels[g_idx] = "PART 2: Orbiting Circle Wave Formation"

        # PART 3: Precision Minimum-Jerk Vertical Landing from Stationary Hover
        land_start = wave_start + s_wave
        p_land_starts = np.copy(traj[:, land_start - 1, :])

        for step in range(s_land):
            g_idx = land_start + step
            u = step / max(1, s_land - 1)
            s = min_jerk(u)

            for i in range(self.N):
                # Smoothly descend to ground from stationary hover coordinates
                traj[i, g_idx, 0] = p_land_starts[i, 0]
                traj[i, g_idx, 1] = p_land_starts[i, 1]
                traj[i, g_idx, 2] = (1.0 - s) * z_base
            labels[g_idx] = "PART 3: Precision Minimum-Jerk Vertical Landing"

        return traj, slot_idx, labels, wave_start
