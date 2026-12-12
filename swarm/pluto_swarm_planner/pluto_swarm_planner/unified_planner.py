"""
Unified Swarm Planner Interface for Pluto 1.2 Drones
Allows selecting between Method 1 (Sequential), Method 2 (Z-Slice), or Method 3 (Snake),
Task 1 (Static Line Wave), Task 2 (Orbiting Circle Wave) or orbit_center (centre bouncer + ring), and generates feedforward velocity tensors.
Supports customizable time_scale for smooth, graceful velocity-bounded trajectories.
"""

import numpy as np

try:
    from .core.math_utils import (audit_trajectory_safety, generate_random_floor_starts, formation_extent_warnings,
                                   formation_circle_radius, orbit_center_radius,
                                   orbit_center_span_factor, min_jerk, smooth_wave_angle)
    from .methods.method1_sequential import Method1SequentialSwarmPlanner
    from .methods.method2_zslice import Method2AltitudeSlicePlanner, PREFERRED_CAMERA_SLICE_SPAN_M
    from .methods.method3_snake import Method3SingleFileChainPlanner
except ImportError:
    try:
        from planner.core.math_utils import (audit_trajectory_safety, generate_random_floor_starts,
                                              formation_extent_warnings, formation_circle_radius, orbit_center_radius,
                                              orbit_center_span_factor, min_jerk, smooth_wave_angle)
        from planner.methods.method1_sequential import Method1SequentialSwarmPlanner
        from planner.methods.method2_zslice import Method2AltitudeSlicePlanner, PREFERRED_CAMERA_SLICE_SPAN_M
        from planner.methods.method3_snake import Method3SingleFileChainPlanner
    except ImportError:
        from core.math_utils import (audit_trajectory_safety, generate_random_floor_starts, formation_extent_warnings,
                                     formation_circle_radius, orbit_center_radius,
                                      orbit_center_span_factor, min_jerk, smooth_wave_angle)
        from methods.method1_sequential import Method1SequentialSwarmPlanner
        from methods.method2_zslice import Method2AltitudeSlicePlanner, PREFERRED_CAMERA_SLICE_SPAN_M
        from methods.method3_snake import Method3SingleFileChainPlanner


LINE_WAVE_DURATION = 15.0
ORBIT_PHASE_CANDIDATES = 6     # ring rotations tried by orbit_center (step = slot spacing / 6)


class UnifiedSwarmPlanner:
    def __init__(self, num_drones=4, arena_L=3.6, arena_W=3.6, d_safe=0.40, dt=0.05,
                 arena_center=None, ceiling=None, wall_margin=0.25, ceiling_margin=0.40, camera_fov=None,
                 max_pair_span=None, circle_radius=None, line_spacing=None, cohesion_start=None):
        """
        arena_center: (x, y) of a walled arena/room in world coordinates. When given, formations are
            centred on it (instead of the drones' centroid) and every planned point must stay
            >= wall_margin inside the arena_L x arena_W walls, otherwise the plan fails the safety check.
        ceiling: room ceiling height (m). When given, planned z must stay >= ceiling_margin below it,
            and the Z-slice layers are capped accordingly.
        Both None (default) = open space, previous behaviour.
        camera_fov: dict for a fixed downward camera whose view the drones must never leave:
            xyz (lens), tan_half_x / tan_half_y (tan of the half field of view along world x / y),
            marker_height (marker above base_link), margin (marker centre to view edge, m).
            When given: every planned point must stay inside the view at its height minus margin (checked),
            formations are sized to fit at the highest wave point, lines follow the usable diagonal,
            Z-slice altitudes and Method 1 detours account for the camera view.
        """
        # Largest planned distance between any two drones (m). Keeps a circle's diameter under the
        # safety monitor's cohesion limit (minus tracking error) so cohesion never fights the orbit.
        self.max_pair_span = max_pair_span
        self.circle_radius = circle_radius
        self.line_spacing = line_spacing
        self.cohesion_start = cohesion_start
        self.N = num_drones
        self.L = arena_L
        self.W = arena_W
        self.d_safe = d_safe
        self.dt = dt
        self.arena_center = None if arena_center is None else (float(arena_center[0]), float(arena_center[1]))
        self.ceiling = None if ceiling is None else float(ceiling)
        self.wall_margin = wall_margin
        self.ceiling_margin = ceiling_margin
        self.fov = dict(camera_fov) if camera_fov else None

        self.p1 = Method1SequentialSwarmPlanner(num_drones, arena_L, arena_W, d_safe, dt)
        self.p2 = Method2AltitudeSlicePlanner(num_drones, arena_L, arena_W, d_safe, dt)
        self.p3 = Method3SingleFileChainPlanner(num_drones, arena_L, arena_W, d_safe, dt)

    def fov_half(self, z):
        """Allowed half-widths (x, y) around the camera axis for a drone (base_link) at height z."""
        f = self.fov
        depth = f["xyz"][2] - (np.asarray(z) + f["marker_height"])
        return depth * f["tan_half_x"] - f["margin"], depth * f["tan_half_y"] - f["margin"]

    def in_fov(self, pts):
        """Boolean array: points (M, 3) inside the camera view minus margin (all True without a camera)."""
        pts = np.asarray(pts, dtype=float)
        if self.fov is None:
            return np.ones(len(pts), dtype=bool)
        hx, hy = self.fov_half(pts[:, 2])
        cx, cy = self.fov["xyz"][0], self.fov["xyz"][1]
        return (np.abs(pts[:, 0] - cx) <= hx + 1e-9) & (np.abs(pts[:, 1] - cy) <= hy + 1e-9)

    def check_bounds(self, traj):
        """Room containment: XY inside walls minus wall_margin, z below ceiling minus ceiling_margin,
        and (camera_fov) inside the camera view minus margin."""
        msgs = []
        if self.fov is not None:
            inside = self.in_fov(traj.reshape(-1, 3)).reshape(traj.shape[:2])
            if not inside.all():
                i, k = np.argwhere(~inside)[0]
                p = traj[i, k]
                hx, hy = self.fov_half(p[2])
                msgs.append(f"leaves the camera view (margin {self.fov['margin']:.2f} m): drone index {i} at step {k} "
                            f"({p[0]:+.2f}, {p[1]:+.2f}, {p[2]:.2f}), allowed |x|<={hx:.2f} |y|<={hy:.2f}; "
                            f"{int((~inside).any(axis=1).sum())} drone(s) affected")
        if self.arena_center is not None:
            cx, cy = self.arena_center
            lim_x = self.L / 2.0 - self.wall_margin
            lim_y = self.W / 2.0 - self.wall_margin
            ex = float(np.max(np.abs(traj[:, :, 0] - cx)))
            ey = float(np.max(np.abs(traj[:, :, 1] - cy)))
            if ex > lim_x + 1e-9 or ey > lim_y + 1e-9:
                msgs.append(f"leaves the room: max |dx|={ex:.2f} m, |dy|={ey:.2f} m from centre "
                            f"(limit {lim_x:.2f} / {lim_y:.2f} m = walls - {self.wall_margin:.2f} m)")
        if self.ceiling is not None:
            zmax = float(np.max(traj[:, :, 2]))
            if zmax > self.ceiling - self.ceiling_margin + 1e-9:
                msgs.append(f"too close to the ceiling: z_max={zmax:.2f} m "
                            f"(limit {self.ceiling - self.ceiling_margin:.2f} m)")
        return (len(msgs) == 0), msgs

    def generate_random_floor_starts(self, seed=None):
        return generate_random_floor_starts(self.N, self.L, self.W, self.d_safe, seed=seed)

    def _slice_bounds(self, starts):
        z_min, z_max = 0.55, 1.85
        if self.fov is not None:
            z_mid = float(np.mean(starts[:, 2]))
            z_min = max(0.65, z_mid - 0.30)
            z_max = min(1.35, max(z_mid + 0.30, z_min + PREFERRED_CAMERA_SLICE_SPAN_M))
        elif self.ceiling is not None:
            z_max = min(z_max, self.ceiling - self.ceiling_margin)
        return z_min, z_max

    def _plan_line_after_circle(self, start, center, scale, wave_amp, wave_omega):
        """Reuse the line mission and substitute a level slide when it maintains clearance."""
        altitude = float(start[0, 2])
        z_min, z_max = self._slice_bounds(start)
        slide_duration = 4.0 * scale
        traj, slots, _, labels, wave_start = self.p2.plan_full_mission(
            start, task="line", center=center, z_base=altitude, z_min=z_min, z_max=z_max,
            T_climb=2.5 * scale, T_slide=slide_duration, T_settle=2.5 * scale,
            T_wave=LINE_WAVE_DURATION, T_land=3.5 * scale, wave_amp=wave_amp, wave_omega=wave_omega,
        )
        goal = traj[:, wave_start]
        # Every drone uses the same interpolation fraction. Check closest approach over
        # the whole straight slide, including distances between sampled setpoints.
        i, j = np.triu_indices(self.N, k=1)
        offset = start[i] - start[j]
        delta = goal[i] - goal[j] - offset
        fraction = np.clip(-np.sum(offset * delta, axis=1) /
                           np.maximum(np.sum(delta**2, axis=1), 1e-12), 0.0, 1.0)
        if np.all(np.linalg.norm(offset + fraction[:, None] * delta, axis=1) >= self.d_safe):
            steps = max(2, int(round(slide_duration / self.dt)) + 1)
            blend = min_jerk(np.linspace(0.0, 1.0, steps))[None, :, None]
            # The first wave sample already supplies the slide's endpoint.
            slide = start[:, None] + blend[:, :-1] * (goal - start)[:, None]
            return (np.concatenate((slide, traj[:, wave_start:]), axis=1),
                    slots, ["TRANSIT: Circle to Line"] * slide.shape[1] + labels[wave_start:])
        return traj, slots, ["TRANSIT: Circle to Line"] * wave_start + labels[wave_start:]

    def formation_options(self, task, center, z_base, wave_amp):
        """Size the formation and validate explicit geometry before planning a transit."""
        wave_top = z_base + wave_amp
        formation = {}
        if self.fov is not None:
            hx, hy = self.fov_half(wave_top)
            radius_max = float(min(hx, hy))
            if self.max_pair_span is not None:
                radius_max = min(radius_max, self.max_pair_span / 2.0 / 0.82)   # 0.82 = safety factor applied later
            formation["radius_max"] = radius_max
        if task in ("line", "circle_to_line"):
            # Use the longest centered diagonal that fits the room and camera at the top of the wave.
            half_extents = np.array([self.L, self.W], dtype=float) / 2.0
            if self.arena_center is not None:
                half_extents -= self.wall_margin + np.abs(np.subtract(center, self.arena_center))
            if self.fov is not None:
                camera_half = np.array([hx, hy]) - np.abs(np.subtract(center, self.fov["xyz"][:2]))
                half_extents = np.minimum(half_extents, camera_half)
            if np.all(half_extents > 0.0):
                formation["line_direction"] = tuple(half_extents)
                formation["line_len_max"] = 2.0 * float(np.linalg.norm(half_extents))
        if task in ("circle", "circle_to_line"):
            if self.circle_radius is not None:
                radius = self.circle_radius
                if not np.isfinite(radius) or radius <= 0.0:
                    raise ValueError("Circle radius must be positive and finite.")
                if self.N > 1 and 2.0 * radius * np.sin(np.pi / self.N) < self.d_safe - 1e-9:
                    raise ValueError(f"Circle radius is too small for {self.d_safe:.2f} m of planned separation.")
                offsets = radius * np.array([[1.0, 0.0], [-1.0, 0.0], [0.0, 1.0], [0.0, -1.0]])
                self._check_formation_envelope("Circle radius", center, wave_top, offsets)
                formation["circle_radius"] = radius
            if self.cohesion_start is not None and self.N > 1:
                radius = formation_circle_radius(self.N, self.L, self.W, self.d_safe, formation)
                chord_factor = 2.0 * np.sin(np.pi * (self.N // 2) / self.N)
                widest_3d = chord_factor * np.hypot(radius, wave_amp)
                if widest_3d >= self.cohesion_start:
                    raise ValueError(f"Circle separation can reach {widest_3d:.2f} m and trigger attraction "
                                     f"at {self.cohesion_start:.2f} m. Adjust the radius or attraction distance.")
        if task in ("line", "circle_to_line") and self.line_spacing is not None:
            spacing = self.line_spacing
            if not np.isfinite(spacing) or spacing <= 0.0:
                raise ValueError("Line spacing must be positive and finite.")
            if self.N > 1 and spacing < self.d_safe - 1e-9:
                raise ValueError(f"Line spacing must be at least {self.d_safe:.2f} m for the planned separation.")
            direction = np.asarray(formation.get("line_direction", (self.L, self.W)))
            endpoint = (self.N - 1) * spacing / 2.0 * direction / np.linalg.norm(direction)
            self._check_formation_envelope("Line spacing", center, wave_top, np.array([-endpoint, endpoint]))
            formation["line_spacing"] = spacing
        return formation

    def _check_formation_envelope(self, setting, center, wave_top, offsets):
        points = np.column_stack((np.asarray(center) + offsets, np.full(len(offsets), wave_top)))
        fits, issues = self.check_bounds(points[:, None, :])
        if not fits:
            raise ValueError(f"{setting} exceeds the flight area: {issues[0]}")

    def plan(self, method=2, task="circle", center=None, init_pos=None, sync_same_z=False, z_base=1.0,
             T_wave=15.0, wave_amp=0.20, wave_omega=1.8, circle_omega=0.4,
             time_scale=1.5):
        """
        Plans complete mission:
        method: 1 (Sequential), 2 (Z-Slice), or 3 (Snake)
        task: "circle", "line", "circle_to_line", or "orbit_center"
        center: formation center (x, y); defaults to centroid of init_pos
        time_scale: multiplier for transit and landing duration (>= 1.0; 1.5 = 50% slower and smoother)
        """
        if init_pos is None:
            init_pos = self.generate_random_floor_starts()

        if center is None:
            if self.arena_center is not None:
                center = self.arena_center
            else:
                center = (float(np.mean(init_pos[:, 0])), float(np.mean(init_pos[:, 1])))

        scale = max(0.5, float(time_scale))

        initial_task = "circle" if task == "circle_to_line" else task
        formation = self.formation_options(task, center, z_base, wave_amp)
        span_limit = None
        if task == "orbit_center":
            # Ring radius inside the room (walls - wall_margin) and the camera view at the top of the
            # wave (5 cm inset), with the widest pair (ring chord) <= max_pair_span.
            r_cap = min(self.L, self.W) / 2.0 - 0.05
            if self.arena_center is not None:
                r_cap = min(r_cap, float(np.min(np.array([self.L, self.W]) / 2.0 - self.wall_margin
                                                - np.abs(np.subtract(center, self.arena_center)))))
            if self.fov is not None:
                hx, hy = self.fov_half(z_base + wave_amp)
                r_cap = min(r_cap, float(np.min(np.array([hx, hy]) - 0.05
                                                - np.abs(np.subtract(center, self.fov["xyz"][:2])))))
            if self.max_pair_span is not None:
                span_limit = float(self.max_pair_span)
                r_cap = min(r_cap, span_limit / orbit_center_span_factor(self.N))
            formation["orbit_radius"] = orbit_center_radius(self.N, self.d_safe, r_cap)
        for p in (self.p1, self.p2, self.p3):
            p.formation = formation or None
        self.p1.region = self.in_fov if self.fov is not None else None
        self.p2.region = self.in_fov if self.fov is not None else None

        def run_method():
            if method == 1:
                t_hover = 2.0 * scale
                t_move = 1.8 * scale
                t_settle = 1.5 * scale
                t_land = 3.0 * scale
                traj, slot_idx, labels, wave_start = self.p1.plan_full_mission(
                    init_pos, task=initial_task, center=center, z_base=z_base,
                    T_hover=t_hover, T_single_move=t_move, T_settle=t_settle, T_wave=T_wave, T_land=t_land,
                    wave_amp=wave_amp, wave_omega=wave_omega, circle_omega=circle_omega,
                    sync_same_z=sync_same_z
                )
            elif method == 2:
                t_climb = 2.5 * scale
                t_slide = 4.0 * scale
                t_settle = 2.5 * scale
                t_land = 3.5 * scale
                z_min, z_max = self._slice_bounds(init_pos)
                traj, slot_idx, z_slices, labels, wave_start = self.p2.plan_full_mission(
                    init_pos, task=initial_task, center=center, z_base=z_base, z_max=z_max, z_min=z_min,
                    T_climb=t_climb, T_slide=t_slide, T_settle=t_settle, T_wave=T_wave, T_land=t_land,
                    wave_amp=wave_amp, wave_omega=wave_omega, circle_omega=circle_omega,
                    sync_same_z=sync_same_z
                )
            elif method == 3:
                t_hover = 2.0 * scale
                v_chain = 0.50 / scale
                stagger_dt = 1.8 * scale
                t_land = 3.0 * scale
                traj, chain_order, shared_track, labels, wave_start = self.p3.plan_full_mission(
                    init_pos, task=initial_task, center=center, z_hover=0.55, z_base=max(z_base, 1.05),
                    T_hover=t_hover, v_chain=v_chain, stagger_dt=stagger_dt, T_wave=T_wave, T_land=t_land,
                    wave_amp=wave_amp, wave_omega=wave_omega, circle_omega=circle_omega,
                    sync_same_z=sync_same_z
                )
                slot_idx = np.array([chain_order.index(i) for i in range(self.N)])
            else:
                raise ValueError(f"Unknown method {method}. Choose 1, 2, or 3.")
            return traj, slot_idx, labels, wave_start

        if task == "orbit_center":
            # The ring's starting rotation is free: try a few and keep the first whose whole plan is safe
            # (transit included), else the one with the largest clearance.
            best = None
            for k in range(ORBIT_PHASE_CANDIDATES):
                formation["orbit_phase"] = 2.0 * np.pi * k / (ORBIT_PHASE_CANDIDATES * (self.N - 1))
                result = run_method()
                min_dist, is_safe, _ = audit_trajectory_safety(result[0], self.d_safe)
                if is_safe and self.check_bounds(result[0])[0]:
                    best = (min_dist, formation["orbit_phase"], result)
                    break
                if best is None or min_dist > best[0]:
                    best = (min_dist, formation["orbit_phase"], result)
            _, formation["orbit_phase"], (traj, slot_idx, labels, wave_start) = best
        else:
            traj, slot_idx, labels, wave_start = run_method()

        line_start = 0 if task == "line" else None
        if task == "circle_to_line":
            # Sample the exact end of the circle's deceleration envelope before
            # starting the minimum-jerk slide. Each primitive has zero endpoint
            # velocity and acceleration.
            circle_end = next(i for i, label in enumerate(labels) if label.startswith("PART 3"))
            line_start = circle_end
            start = traj[:, circle_end].copy()
            if circle_end > wave_start:
                t_ramp = min(2.0, T_wave / 4.0)
                t_last = (circle_end - wave_start - 1) * self.dt
                angle = (smooth_wave_angle(T_wave, T_wave, t_ramp, circle_omega)
                         - smooth_wave_angle(t_last, T_wave, t_ramp, circle_omega))
                c, s = np.cos(angle), np.sin(angle)
                start[:, :2] = center + (start[:, :2] - center) @ np.array([[c, s], [-s, c]])
            line_traj, slot_idx, line_labels = self._plan_line_after_circle(
                start, center, scale, wave_amp, wave_omega
            )
            traj = np.concatenate((traj[:, :circle_end], line_traj), axis=1)
            labels = labels[:circle_end] + line_labels

        # Compute feedforward velocities: V = dP/dt
        num_drones, num_steps, _ = traj.shape
        vel = np.zeros_like(traj)
        vel[:, 1:-1, :] = (traj[:, 2:, :] - traj[:, :-2, :]) / (2.0 * self.dt)
        vel[:, 0, :] = (traj[:, 1, :] - traj[:, 0, :]) / self.dt
        vel[:, -1, :] = (traj[:, -1, :] - traj[:, -2, :]) / self.dt

        # Safety Audit
        min_dist, is_safe, worst_pair = audit_trajectory_safety(traj, self.d_safe)

        bounds_ok, bounds_msgs = self.check_bounds(traj)

        safety_report = {
            "min_dist": min_dist,
            "is_safe": bool(is_safe and bounds_ok),
            "separation_ok": bool(is_safe),
            "bounds_ok": bounds_ok,
            "bounds_msgs": bounds_msgs,
            "worst_pair": worst_pair,
            "d_safe": self.d_safe
        }

        times = np.arange(num_steps) * self.dt

        return {
            "method": method,
            "task": task,
            "center": center,
            "num_drones": self.N,
            "traj": traj,
            "vel": vel,
            "times": times,
            "labels": labels,
            "wave_start": wave_start,
            "line_start": line_start,
            "slot_idx": slot_idx,
            "init_pos": init_pos,
            "safety": safety_report,
            "warnings": formation_extent_warnings(traj, self.L, self.W, span_limit),
            "formation": formation or None,
            "time_scale": scale
        }
