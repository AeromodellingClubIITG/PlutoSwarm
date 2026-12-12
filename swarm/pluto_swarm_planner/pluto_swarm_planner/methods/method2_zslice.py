"""
Method 2: Altitude-Stratified Z-Slice Simultaneous Linear Routing + Wave + Landing
Based on Section 3.3 of the Inter IIT Tech Meet 15.0 Swarm Specification.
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


PREFERRED_CAMERA_SLICE_SPAN_M = 0.45


class Method2AltitudeSlicePlanner:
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

    def _slide_in_region(self, init_xy, slot_xy, z):
        """Return True if both endpoints of a drone's slide at height z are inside self.region."""
        if self.region is None:
            return True
        pts = np.array([[init_xy[0], init_xy[1], z], [slot_xy[0], slot_xy[1], z]], dtype=float)
        return bool(np.all(self.region(pts)))

    def _clamp_z_to_region(self, init_xy, slot_xy, z, z_low):
        """Lower z toward z_low via binary search when (init_xy, z) or (slot_xy, z) is outside self.region."""
        if self._slide_in_region(init_xy, slot_xy, z):
            return z
        if not self._slide_in_region(init_xy, slot_xy, z_low):
            return z
        if z <= z_low:
            return z_low
        lo, hi = float(z_low), float(z)
        for _ in range(20):
            mid = 0.5 * (lo + hi)
            if self._slide_in_region(init_xy, slot_xy, mid):
                lo = mid
            else:
                hi = mid
        return lo

    def assign_z_slices(self, init_pos, assigned_slots, slot_idx, z_min, z_max):
        """
        Allocates slide altitudes.
        - If every drone can get its own layer with >= d_safe vertical gap (N <= max_layers, e.g. 4 drones
          in 0.55..1.85 m), each drone keeps a dedicated slice, assigning lower slices to edge drones when
          self.region shrinks with height.
        - Otherwise build layers by colouring the slide-conflict graph. Drones whose simultaneous slides
          come within 1.15 * d_safe in XY get different layers.
        - Camera-based plans prefer at least two visible levels when the altitude band permits it.
          The 3D trajectory audit checks the result, including any layer spacing below d_safe.
        """
        max_layers = max(1, int(np.floor((z_max - z_min) / self.d_safe + 1e-9)) + 1)
        if self.N <= max_layers:
            levels = np.linspace(z_min, z_max, self.N) if self.N > 1 else np.array([z_min])
            if self.region is None:
                return np.array([levels[slot_idx[i]] for i in range(self.N)])
            cost = np.zeros((self.N, self.N), dtype=float)
            for i in range(self.N):
                for k in range(self.N):
                    feasible = self._slide_in_region(init_pos[i, :2], assigned_slots[i, :2], levels[k])
                    cost[i, k] = abs(k - slot_idx[i]) * 1e-3 + (0.0 if feasible else 1e6)
            _, level_idx = linear_sum_assignment(cost)
            z_slices = np.array([levels[level_idx[i]] for i in range(self.N)], dtype=float)
            for i in range(self.N):
                z_slices[i] = self._clamp_z_to_region(
                    init_pos[i, :2], assigned_slots[i, :2], z_slices[i], min(z_min, float(init_pos[i, 2]))
                )
            return z_slices

        # Pairwise minimum XY distance during the synchronised slide: p_i(s) - p_j(s) is linear in s.
        a = init_pos[:, :2]
        b = assigned_slots[:, :2]
        conflict = np.zeros((self.N, self.N), dtype=bool)
        for i in range(self.N):
            for j in range(i + 1, self.N):
                d0 = a[i] - a[j]
                dd = (b[i] - b[j]) - d0
                s_star = np.clip(-np.dot(d0, dd) / max(1e-9, np.dot(dd, dd)), 0.0, 1.0)
                if np.linalg.norm(d0 + s_star * dd) < self.d_safe * 1.15:
                    conflict[i, j] = conflict[j, i] = True

        colour = -np.ones(self.N, dtype=int)
        for i in np.argsort(-conflict.sum(axis=1), kind="stable"):
            used = {colour[j] for j in range(self.N) if conflict[i, j] and colour[j] >= 0}
            c = 0
            while c in used:
                c += 1
            colour[i] = c
        n_colours = int(colour.max()) + 1
        # Show two levels when the camera band allows it, even if the XY routes can all share one.
        # The full 3D audit checks layouts whose vertical gap alone is below d_safe.
        visible_layers = 2 if (self.region is not None
                               and z_max - z_min >= PREFERRED_CAMERA_SLICE_SPAN_M - 1e-9) else 1
        n_layers = max(n_colours, max_layers, visible_layers)
        levels = np.linspace(z_min, z_max, n_layers)
        # Colour c owns the disjoint layer set {c, c + n_colours, c + 2*n_colours, ...}; its drones are
        # spread over that set so spare layers are used. Different colours never share a layer.
        layer_of = np.zeros(self.N, dtype=int)
        counters = {}
        for i in np.argsort(slot_idx, kind="stable"):
            c = colour[i]
            own = list(range(c, n_layers, n_colours))
            k = counters.get(c, 0)
            counters[c] = k + 1
            layer_of[i] = own[k % len(own)]
        z_slices = levels[layer_of]
        if self.region is not None:
            z_slices = np.array([
                self._clamp_z_to_region(
                    init_pos[i, :2], assigned_slots[i, :2], z_slices[i], min(z_min, float(init_pos[i, 2]))
                )
                for i in range(self.N)
            ], dtype=float)
        return z_slices

    def plan_full_mission(self, init_pos, task="circle", center=None, z_base=1.0, z_min=0.55, z_max=1.85,
                          T_climb=2.0, T_slide=3.0, T_settle=2.0, T_wave=10.0, T_land=2.5,
                          wave_amp=0.25, wave_omega=2.5, circle_omega=0.5, sync_same_z=False):
        """
        Executes complete 3-stage mission:
        Stage 1: Dedicated Z-Slice simultaneous linear routing.
        Stage 2: Synchronized Line Wave or Orbiting Circle Wave.
        Stage 3: Precision minimum-jerk vertical touchdown.
        """
        if center is None:
            center = (float(np.mean(init_pos[:, 0])), float(np.mean(init_pos[:, 1])))

        slots = self.get_formation_slots(task=task, center=center, z_base=z_base)

        # Hungarian 2D non-crossing assignment + dedicated Z-slice allocation
        cost = np.linalg.norm(init_pos[:, None, :2] - slots[None, :, :2], axis=2) ** 2
        _, slot_idx = linear_sum_assignment(cost)
        assigned_slots = slots[slot_idx]

        z_slices = self.assign_z_slices(init_pos, assigned_slots, slot_idx, z_min, z_max)

        s1 = int(T_climb / self.dt)
        s2 = int(T_slide / self.dt)
        s3 = int(T_settle / self.dt)
        s4 = int(T_wave / self.dt)
        s5 = int(T_land / self.dt)
        total_steps = s1 + s2 + s3 + s4 + s5

        traj = np.zeros((self.N, total_steps, 3))
        labels = [""] * total_steps

        # PART 1A: Vertical Climb to Dedicated Z-Slice
        for step in range(s1):
            s = min_jerk(step / max(1, s1 - 1))
            for i in range(self.N):
                traj[i, step] = [init_pos[i, 0], init_pos[i, 1], (1.0 - s) * init_pos[i, 2] + s * z_slices[i]]  # from actual start z
            labels[step] = "PART 1A: Climbing Vertically into Dedicated Z-Slices"

        # PART 1B: Simultaneous Straight-Line Horizontal Slide in Z-Slice
        for step in range(s2):
            g_idx = s1 + step
            s = min_jerk(step / max(1, s2 - 1))
            for i in range(self.N):
                traj[i, g_idx, 0] = (1.0 - s) * init_pos[i, 0] + s * assigned_slots[i, 0]
                traj[i, g_idx, 1] = (1.0 - s) * init_pos[i, 1] + s * assigned_slots[i, 1]
                traj[i, g_idx, 2] = z_slices[i]
            labels[g_idx] = "PART 1B: Simultaneous Linear Slide to Slots Inside Dedicated Z-Planes"

        # PART 1C: Vertical Settle into Common Z_base
        for step in range(s3):
            g_idx = s1 + s2 + step
            s = min_jerk(step / max(1, s3 - 1))
            for i in range(self.N):
                traj[i, g_idx, 0] = assigned_slots[i, 0]
                traj[i, g_idx, 1] = assigned_slots[i, 1]
                traj[i, g_idx, 2] = (1.0 - s) * z_slices[i] + s * z_base
            labels[g_idx] = "PART 1C: Simultaneous Vertical Descent to Nominal Formation Height"

        # PART 2: Synchronized Wave Showcase with Smooth Deceleration / Despin
        wave_start = s1 + s2 + s3
        t_ramp = min(2.0, T_wave / 4.0)
        if task == "orbit_center":
            orbit_r, orbit_ph = orbit_center_params(self.N, self.d_safe, self.formation, self.L, self.W)
        for step in range(s4):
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

        # PART 3: Precision Vertical Landing from Stationary Hover
        land_start = wave_start + s4
        p_land_starts = np.copy(traj[:, land_start - 1, :])

        for step in range(s5):
            g_idx = land_start + step
            u = step / max(1, s5 - 1)
            s = min_jerk(u)

            for i in range(self.N):
                traj[i, g_idx, 0] = p_land_starts[i, 0]
                traj[i, g_idx, 1] = p_land_starts[i, 1]
                traj[i, g_idx, 2] = (1.0 - s) * z_base
            labels[g_idx] = "PART 3: Precision Minimum-Jerk Vertical Landing"

        return traj, slot_idx, z_slices, labels, wave_start
