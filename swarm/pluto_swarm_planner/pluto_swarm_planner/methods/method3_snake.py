"""
Method 3: Single-File Daisy-Chain ("Snake" / Follow-the-Leader) Routing + Wave + Landing
Based on Section 3.4 of the Inter IIT Tech Meet 15.0 Swarm Specification.
"""

import numpy as np

try:
    from ..core.math_utils import (min_jerk, generate_random_floor_starts, get_formation_slots,
                                   audit_trajectory_safety,
                                   wave_envelope, smooth_wave_angle,
                                   orbit_center_params, orbit_center_point)
except ImportError:
    from pluto_swarm_planner.core.math_utils import (min_jerk, generate_random_floor_starts, get_formation_slots,
                                                     audit_trajectory_safety,
                                                     wave_envelope, smooth_wave_angle,
                                   orbit_center_params, orbit_center_point)


def cruise_arclength(t, path_len, v, t_ramp):
    """
    Arc length along a path at time t (t=0 at departure) for a smooth trapezoidal speed profile:
    min-jerk speed ramp 0 -> v over t_ramp, constant v, symmetric ramp down. All drones in the chain
    share the same cruise speed, so followers cannot catch up with a leader except during its final
    braking ramp (unlike per-drone min-jerk profiles over different path lengths).
    Returns (s, total_duration).
    """
    t_ramp = min(t_ramp, path_len / max(1e-6, v))          # short path: shorter ramps
    if path_len < 1e-6:
        return 0.0, 0.0
    ramp_d = 0.5 * v * t_ramp
    t_total = t_ramp + path_len / v

    def G(w):   # integral of min-jerk 10w^3 - 15w^4 + 6w^5 from 0 to w; G(1) = 0.5
        w = np.clip(w, 0.0, 1.0)
        return 2.5 * w**4 - 3.0 * w**5 + w**6

    if t <= 0.0:
        return 0.0, t_total
    if t >= t_total:
        return path_len, t_total
    if t < t_ramp:
        return v * t_ramp * G(t / t_ramp), t_total
    if t > t_total - t_ramp:
        return path_len - v * t_ramp * G((t_total - t) / t_ramp), t_total
    return ramp_d + v * (t - t_ramp), t_total


class Method3SingleFileChainPlanner:
    def __init__(self, num_drones=4, arena_L=3.6, arena_W=3.6, d_safe=0.40, dt=0.05):
        self.N = num_drones
        self.L = arena_L
        self.W = arena_W
        self.d_safe = d_safe
        self.dt = dt
        self.formation = None      # optional formation size overrides (set by UnifiedSwarmPlanner)

    def generate_random_floor_starts(self, margin=0.35, seed=None):
        return generate_random_floor_starts(self.N, self.L, self.W, self.d_safe, margin, seed)

    def get_ordered_slots(self, task="circle", center=(0.5, 0.5), z_base=1.0):
        slots = get_formation_slots(self.N, task, center, z_base, self.L, self.W, self.d_safe, self.formation)
        return slots[::-1]

    def compute_chain_order(self, init_pos, entry_slot):
        rem = list(range(self.N))
        chain = [rem.pop(int(np.argmin([np.linalg.norm(init_pos[i, :2] - entry_slot[:2]) for i in rem])))]
        while rem:
            last = init_pos[chain[-1], :2]
            chain.append(rem.pop(int(np.argmin([np.linalg.norm(init_pos[i, :2] - last) for i in rem]))))
        return self._two_opt_open(chain, init_pos[:, :2])

    @staticmethod
    def _two_opt_open(chain, xy):
        """
        2-opt on the open feeder polyline (chain[0] fixed, end free). Greedy nearest-neighbour chains
        over larger spawn grids can cross themselves; every drone behind the crossing then meets a
        drone on the other leg (seen at 10 drones). 2-opt removes such crossings since any crossing
        can be shortened. No-op for small grids where the greedy chain is already uncrossed.
        """
        chain = list(chain)
        n = len(chain)

        def d(a, b):
            return float(np.linalg.norm(xy[a] - xy[b]))

        improved = True
        while improved:
            improved = False
            for i in range(0, n - 2):
                for j in range(i + 2, n):
                    a, b = chain[i], chain[i + 1]
                    c = chain[j]
                    nxt = chain[j + 1] if j + 1 < n else None
                    before = d(a, b) + (d(c, nxt) if nxt is not None else 0.0)
                    after = d(a, c) + (d(b, nxt) if nxt is not None else 0.0)
                    if after < before - 1e-9:
                        chain[i + 1:j + 1] = reversed(chain[i + 1:j + 1])
                        improved = True
        return chain

    @staticmethod
    def sample_polyline(waypoints, dist):
        segs = np.linalg.norm(np.diff(waypoints, axis=0), axis=1)
        cum = np.concatenate([[0.0], np.cumsum(segs)])
        if dist <= 0.0 or cum[-1] < 1e-6:
            return waypoints[0].copy()
        if dist >= cum[-1]:
            return waypoints[-1].copy()
        idx = np.clip(np.searchsorted(cum, dist) - 1, 0, len(segs) - 1)
        frac = (dist - cum[idx]) / max(1e-6, segs[idx])
        return (1.0 - frac) * waypoints[idx] + frac * waypoints[idx + 1]

    def plan_full_mission(self, init_pos, task="circle", center=None, z_hover=0.55, z_base=1.05,
                          T_hover=1.8, v_chain=0.75, stagger_dt=1.35, T_wave=10.0, T_land=2.5,
                          wave_amp=0.25, wave_omega=2.5, circle_omega=0.5, sync_same_z=False):
        """
        Executes complete 3-stage mission:
        Stage 1: Single-file daisy chain along shared 1D track.
        Stage 2: Synchronized Line Wave or Orbiting Circle Wave.
        Stage 3: Precision minimum-jerk vertical touchdown.
        """
        if center is None:
            center = (float(np.mean(init_pos[:, 0])), float(np.mean(init_pos[:, 1])))

        slots = self.get_ordered_slots(task=task, center=center, z_base=z_base)
        # orbit_center: the chain enters the ring at ring slot 1 (ordered index N-2); the last drone
        # in the chain takes the centre slot 0.
        chain_order = self.compute_chain_order(init_pos, slots[-2] if task == "orbit_center" else slots[-1])
        hover_pts = np.column_stack([init_pos[:, :2], np.full(self.N, z_hover)])

        wp_dict, path_lens = {}, np.zeros(self.N)
        cx, cy = center[0], center[1]
        radius = np.linalg.norm(slots[0, :2] - np.array([cx, cy]))
        if task == "orbit_center":
            orbit_r, orbit_ph = orbit_center_params(self.N, self.d_safe, self.formation, self.L, self.W)

        for rank_k, d_id in enumerate(chain_order):
            feeder = [hover_pts[idx] for idx in chain_order[rank_k::-1]]
            if task == "line":
                form_track = [slots[m] for m in range(self.N - 1, rank_k - 1, -1)]
            elif task == "orbit_center":
                j = self.N - 1 - rank_k          # formation slot (0 = centre)
                if j == 0:
                    form_track = [[cx, cy, z_base]]
                else:
                    thetas = orbit_ph + np.linspace(0.0, 2.0 * np.pi * (j - 1) / (self.N - 1), max(2, j * 10))
                    form_track = [[cx + orbit_r * np.cos(th), cy + orbit_r * np.sin(th), z_base] for th in thetas]
            else:
                theta_end = (2.0 * np.pi * (self.N - 1 - rank_k)) / self.N
                thetas = np.linspace(0.0, theta_end, max(2, (self.N - rank_k) * 10))
                form_track = [[cx + radius * np.cos(th), cy + radius * np.sin(th), z_base] for th in thetas]
            # Stay at hover altitude until directly below the track entry, then climb vertically.
            # A diagonal climb into the entry cut past drones already parked on the formation
            # (min 0.26 m at 8+ drones); at z_hover the feeder passes >= (z_base - z_hover) below them.
            entry = np.asarray(form_track[0], dtype=float)
            below_entry = np.array([entry[0], entry[1], z_hover])
            full_wp = np.vstack([feeder, [below_entry], form_track])
            wp_dict[d_id] = full_wp
            path_lens[d_id] = np.sum(np.linalg.norm(np.diff(full_wp, axis=0), axis=1))

        # Timing. Each drone departs stagger_dt after its predecessor and cruises at v_chain.
        # The stagger is increased automatically (up to 4x) until the chain phase passes the safety
        # audit, so the required spacing scales with N and the spawn layout instead of being tuned for 4.
        s_hover = int(T_hover / self.dt)
        t_ramp = 1.0
        rank_of = np.array([chain_order.index(i) for i in range(self.N)])

        def build_chain(stagger):
            t_starts = T_hover + rank_of * stagger
            t_durs = np.array([cruise_arclength(0.0, path_lens[i], v_chain, t_ramp)[1] for i in range(self.N)])
            s_end = int((np.max(t_starts + t_durs) + 0.4) / self.dt)
            chain = np.zeros((self.N, s_end, 3))
            for step in range(s_end):
                t_now = step * self.dt
                for i in range(self.N):
                    if step < s_hover:
                        sh = min_jerk(step / max(1, s_hover - 1))
                        chain[i, step] = [init_pos[i, 0], init_pos[i, 1], (1.0 - sh) * init_pos[i, 2] + z_hover * sh]
                    else:
                        arc, _ = cruise_arclength(t_now - t_starts[i], path_lens[i], v_chain, t_ramp)
                        chain[i, step] = self.sample_polyline(wp_dict[i], arc)
            return chain

        req_audit_dist = max(self.d_safe * 1.50, 0.35)
        for factor in np.arange(1.0, 4.01, 0.25):
            chain = build_chain(stagger_dt * factor)
            if audit_trajectory_safety(chain[:, s_hover:], req_audit_dist)[1]:
                break
        self.stagger_used = stagger_dt * factor
        s_chain_end = chain.shape[1]

        s_settle = int(1.5 / self.dt)
        s_wave = int(T_wave / self.dt)
        s_land = int(T_land / self.dt)
        total_steps = s_chain_end + s_settle + s_wave + s_land

        traj = np.zeros((self.N, total_steps, 3))
        labels = [""] * total_steps
        traj[:, :s_chain_end] = chain
        for step in range(s_chain_end):
            labels[step] = ("PART 1A: Vertical Takeoff to Hover Altitude" if step < s_hover else
                            "PART 1B: Single-File Daisy-Chain Routing Along Shared Track into Slots")

        # PART 1C: Brief Settle Hold at Slots
        for step_s in range(s_settle):
            g_idx = s_chain_end + step_s
            traj[:, g_idx] = chain[:, -1]
            labels[g_idx] = "PART 1C: Stabilizing Formation at Nominal Height"

        # PART 2: Synchronized Line or Orbiting Circle Wave with Smooth Despin
        wave_start = s_chain_end + s_settle
        t_ramp = min(2.0, T_wave / 4.0)
        for step_w in range(s_wave):
            g_idx = wave_start + step_w
            tau = step_w * self.dt
            env = wave_envelope(tau, T_wave, t_ramp)
            amp_now = wave_amp * env
            d_theta = smooth_wave_angle(tau, T_wave, t_ramp, circle_omega)
            for rank_k, d_id in enumerate(chain_order):
                phase = 0.0 if sync_same_z else (2.0 * np.pi * rank_k) / self.N
                z_val = z_base + amp_now * np.sin(wave_omega * tau - phase)
                if task == "line":
                    x_val, y_val = slots[rank_k, 0], slots[rank_k, 1]
                elif task == "orbit_center":
                    traj[d_id, g_idx] = orbit_center_point(center, orbit_r, self.N - 1 - rank_k, self.N, d_theta,
                                                           z_base, 0.0 if sync_same_z else amp_now,
                                                           wave_omega * tau, orbit_ph)
                    continue
                else:
                    th = (2.0 * np.pi * (self.N - 1 - rank_k)) / self.N + d_theta
                    x_val, y_val = cx + radius * np.cos(th), cy + radius * np.sin(th)
                traj[d_id, g_idx] = [x_val, y_val, z_val]
            labels[g_idx] = ("PART 2: Orbit-Center Wave Formation" if task == "orbit_center"
                             else f"PART 2: Synchronized {task.upper()} Wave Execution")

        # PART 3: Precision Vertical Landing at Final Positions from Stationary Hover
        land_start = wave_start + s_wave
        final_xy = traj[:, land_start - 1, :2].copy()
        for step_l in range(s_land):
            g_idx = land_start + step_l
            s = min_jerk(step_l / max(1, s_land - 1))
            for i in range(self.N):
                traj[i, g_idx] = [final_xy[i, 0], final_xy[i, 1], z_base * (1.0 - s)]
            labels[g_idx] = "PART 3: Precision Vertical Landing to Floor (Z = 0.0m)"

        return traj, chain_order, wp_dict[chain_order[-1]], labels, wave_start
