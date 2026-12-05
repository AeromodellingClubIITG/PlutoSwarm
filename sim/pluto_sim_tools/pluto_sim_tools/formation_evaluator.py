#!/usr/bin/env python3
"""
Formation evaluator (SIMULATION, doc 04 section 4): how far the formation is from the desired one.

Samples at `rate_hz` on sim time while /swarm/phase is one of `score_phases` (take-off and landing are
excluded) and all drones have a setpoint, an estimate and ground truth:
    p_des   /pluto_N/cmd_target   (extrapolated with its velocity feed-forward to the sample time)
    p_est   /pluto_N/filtered_odom         (EKF)
    p_true  /pluto_N/ground_truth/odom (Gazebo)
Also counts tracking events from DroneState and camera measurements (LOST = estimate invalid while airborne,
coasting time) and freeze events from /swarm/safety.

Writes  <out_dir>/<run_id>.csv            one row per sample
        <out_dir>/<run_id>_summary.json   RMS / p95 / max, % within tolerance, formation metrics, events
when the phase becomes 'done' or 'abort', or on shutdown.
"""
import csv
import json
import math
import os
import time

import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String

from geometry_msgs.msg import PointStamped, PoseStamped
from pluto_interfaces.msg import DroneState, PositionTarget, SwarmSafety
from pluto_sim_tools import metrics as M


class FormationEvaluator(Node):
    def __init__(self):
        super().__init__("formation_evaluator")
        d = self.declare_parameter
        self.ids = [int(v) for v in d("drone_ids", [1, 2, 3, 4]).value]
        self.rate = float(d("rate_hz", 50.0).value)
        self.out_dir = os.path.expanduser(d("out_dir", "~/pluto_runs").value)
        self.run_id = d("run_id", "").value or time.strftime("run_%Y%m%d_%H%M%S")
        self.tol = float(d("tolerance_m", 0.10).value)
        self.d_safe = float(d("d_safe", 0.20).value)
        self.score_phases = list(d("score_phases", ["transit", "wave", "hold"]).value)
        self.meta = json.loads(d("meta_json", "{}").value or "{}")
        gf_path = d("geofence_file", "").value
        self.gf = None
        if gf_path:
            from pluto_rc_interface import geofence as gfm
            self.gf = gfm.load(gf_path)
        os.makedirs(self.out_dir, exist_ok=True)

        self.des, self.est, self.true, self.camera, self.state = {}, {}, {}, {}, {}
        self.tof = {}
        self.phase = "idle"
        self.freeze = False
        self.events = {i: {"lost": 0, "coast_s": 0.0, "pose_loss": 0} for i in self.ids}
        self.freeze_events = 0
        self.freeze_s = 0.0
        self.rows = []
        self.t_first = None
        self.wall_first = None
        self.done = False
        for i in self.ids:
            self.create_subscription(PositionTarget, f"/pluto_{i}/cmd_target", self._cb(self.des, i), 10)
            self.create_subscription(Odometry, f"/pluto_{i}/filtered_odom", self._cb(self.est, i), 10)
            self.create_subscription(Odometry, f"/pluto_{i}/ground_truth/odom", self._cb(self.true, i), 10)
            self.create_subscription(PoseStamped, f"/pluto_{i}/camera_pose", self._cb(self.camera, i), 10)
            if self.meta.get("tof"):
                self.create_subscription(PointStamped, f"/pluto_{i}/tof_measurement", self._cb(self.tof, i), 10)
            self.create_subscription(DroneState, f"/pluto_{i}/state", self._on_state(i), 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, "/swarm/phase", self._on_phase, latched)
        self.create_subscription(SwarmSafety, "/swarm/safety", self._on_safety, 10)
        self.create_timer(1.0 / self.rate, self._tick)
        self.get_logger().info(f"evaluator: {self.ids}, scoring phases {self.score_phases}, tolerance "
                               f"{self.tol} m -> {self.out_dir}/{self.run_id}*")

    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    @staticmethod
    def _cb(store, i):
        def cb(m):
            store[i] = m
        return cb

    def _on_state(self, i):
        def cb(m: DroneState):
            prev = self.state.get(i)
            if prev is not None and prev.pose_valid and not m.pose_valid and m.state in ("FLYING", "TAKEOFF", "LANDING"):
                self.events[i]["pose_loss"] += 1
                self.events[i]["lost"] += 1
            self.state[i] = m
        return cb

    def _on_phase(self, m: String):
        if m.data != self.phase:
            self.get_logger().info(f"phase: {m.data}")
        self.phase = m.data
        if self.phase in ("done", "abort") and not self.done:
            self.finish()

    def _on_safety(self, m: SwarmSafety):
        if m.freeze and not self.freeze:
            self.freeze_events += 1
        self.freeze = m.freeze

    def _tick(self):
        if self.done:
            return
        if self.freeze:
            self.freeze_s += 1.0 / self.rate
        if self.phase not in self.score_phases:
            return
        if not all(i in self.des and i in self.est and i in self.true for i in self.ids):
            return
        t = self._now()
        if self.t_first is None:
            self.t_first, self.wall_first = t, time.time()
        P_des, P_est, P_true = [], [], []
        for i in self.ids:
            m = self.des[i]
            ts = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
            dt = min(max(0.0, t - ts), 0.1)
            P_des.append([m.position.x + m.velocity.x * dt, m.position.y + m.velocity.y * dt,
                          m.position.z + m.velocity.z * dt])
            p = self.est[i].pose.pose.position
            P_est.append([p.x, p.y, p.z])
            p = self.true[i].pose.pose.position
            P_true.append([p.x, p.y, p.z])
        P_des, P_est, P_true = np.array(P_des), np.array(P_est), np.array(P_true)
        sm = M.step_metrics(P_des, P_est, P_true, self.tol)
        row = {"t": round(t - self.t_first, 4), "phase": self.phase, "freeze": int(self.freeze)}
        for k, i in enumerate(self.ids):
            for a, ax in enumerate("xyz"):
                row[f"des{i}_{ax}"] = round(float(P_des[k, a]), 4)
                row[f"est{i}_{ax}"] = round(float(P_est[k, a]), 4)
                row[f"true{i}_{ax}"] = round(float(P_true[k, a]), 4)
            for key in ("e_track_xy", "e_track_z", "e_loc_xy", "e_loc_z", "e_tot_xy", "e_tot_z", "e_tot"):
                row[f"{key}_{i}"] = round(float(sm[key][k]), 4)
            row[f"within_{i}"] = int(sm["within_tol"][k])
            row[f"fov_{i}"] = round(self.gf.margin_to_edge(*P_true[k]), 4) if self.gf else ""
            camera = self.camera.get(i)
            age = t - (camera.header.stamp.sec + camera.header.stamp.nanosec * 1e-9) if camera else math.inf
            state = self.state.get(i)
            coasting = bool(state and state.pose_valid and age > 0.15)
            self.events[i]["coast_s"] += float(coasting) / self.rate
            row[f"coast_{i}"] = int(coasting)
            row[f"camera_age_{i}_s"] = round(age, 4) if math.isfinite(age) else ""
            if self.meta.get("tof"):
                tof = self.tof.get(i)
                tof_age = t - (tof.header.stamp.sec + tof.header.stamp.nanosec * 1e-9) if tof else math.inf
                row[f"tof_z_{i}"] = round(tof.point.z, 4) if tof else ""
                row[f"tof_age_{i}_s"] = round(tof_age, 4) if tof else ""
            if "radius_err" in sm:
                row[f"radius_err_{i}"] = round(float(sm["radius_err"][k]), 4)
            if "line_dev" in sm:
                row[f"line_dev_{i}"] = round(float(sm["line_dev"][k]), 4)
        row["shape_rms"] = round(sm["shape_rms"], 4)
        row["centroid_off"] = round(sm["centroid_off"], 4)
        row["min_sep"] = round(sm["min_sep"], 4)
        if "spacing_err_deg" in sm:
            row["spacing_err_max_deg"] = round(float(np.abs(sm["spacing_err_deg"]).max()), 2)
        self.rows.append(row)

    # ------------------------------------------------------------------ output
    def finish(self):
        self.done = True
        rows = self.rows
        base = os.path.join(self.out_dir, self.run_id)
        if rows:
            keys = list(dict.fromkeys(k for r in rows for k in r))
            with open(base + ".csv", "w", newline="") as f:
                w = csv.DictWriter(f, fieldnames=keys)
                w.writeheader()
                w.writerows(rows)
        summ = {"run_id": self.run_id, "meta": self.meta, "phase_end": self.phase, "samples": len(rows),
                "scored_sim_s": rows[-1]["t"] if rows else 0.0,
                "wall_s": (time.time() - self.wall_first) if self.wall_first else 0.0,
                "tolerance_m": self.tol, "d_safe_m": self.d_safe, "per_drone": {}, "overall": {}}
        if rows:
            summ["rtf"] = summ["scored_sim_s"] / summ["wall_s"] if summ["wall_s"] > 0 else None
            col = lambda k: np.array([r[k] for r in rows if r.get(k, "") != ""], float)  # noqa: E731
            allv = {k: [] for k in ("e_tot_xy", "e_tot_z", "e_tot", "e_track_xy", "e_track_z", "e_loc_xy", "e_loc_z")}
            within, fovs = [], []
            for i in self.ids:
                pd = {k: M.summarize(col(f"{k}_{i}")) for k in allv}
                for k in allv:
                    allv[k].append(col(f"{k}_{i}"))
                w = col(f"within_{i}")
                within.append(w)
                pd["pct_within_tol"] = float(100.0 * w.mean())
                if self.gf:
                    fv = col(f"fov_{i}")
                    fovs.append(fv)
                    pd["fov_margin_min"] = float(fv.min())
                pd.update(self.events[i])
                if f"radius_err_{i}" in rows[0]:
                    pd["radius_err"] = M.summarize(col(f"radius_err_{i}"))
                if f"line_dev_{i}" in rows[0]:
                    pd["line_dev"] = M.summarize(col(f"line_dev_{i}"))
                # wave phase / amplitude (scored rows in the wave phase)
                wr = [r for r in rows if r["phase"] == "wave"]
                if len(wr) > 50:
                    t = np.array([r["t"] for r in wr])
                    pd["wave"] = M.wave_errors(t, np.array([r[f"des{i}_z"] for r in wr]),
                                               np.array([r[f"true{i}_z"] for r in wr]))
                summ["per_drone"][f"pluto_{i}"] = pd
            ov = {k: M.summarize(np.concatenate(v)) for k, v in allv.items()}
            ov["pct_within_tol"] = float(100.0 * np.concatenate(within).mean())
            ov["shape_rms"] = M.summarize(col("shape_rms"))
            ov["centroid_off"] = M.summarize(col("centroid_off"))
            ov["min_sep_m"] = float(col("min_sep").min())
            ov["min_sep_ok"] = bool(ov["min_sep_m"] >= self.d_safe)
            if "spacing_err_max_deg" in rows[0]:
                ov["spacing_err_max_deg"] = M.summarize(col("spacing_err_max_deg"))
            if fovs:
                ov["fov_margin_min"] = float(np.concatenate(fovs).min())
            ov["lost_events"] = int(sum(e["lost"] for e in self.events.values()))
            ov["pose_loss_events"] = int(sum(e["pose_loss"] for e in self.events.values()))
            ov["coast_s"] = float(sum(e["coast_s"] for e in self.events.values()))
            ov["freeze_events"] = self.freeze_events
            ov["freeze_s"] = self.freeze_s
            waves = [p["wave"] for p in summ["per_drone"].values() if "wave" in p]
            if waves:
                ov["wave_phase_err_deg_max"] = float(max(abs(w["phase_err_deg"]) for w in waves))
                ov["wave_amp_err_max"] = float(max(abs(w["amp_err"]) for w in waves))
            summ["overall"] = ov
        with open(base + "_summary.json", "w") as f:
            json.dump(summ, f, indent=2)
        ov = summ["overall"]
        if ov:
            if not ov["min_sep_ok"]:
                self.get_logger().warn(
                    f"Ground-truth separation {ov['min_sep_m']:.3f} m fell below {self.d_safe:.3f} m"
                )
            self.get_logger().info(
                f"RESULT {self.run_id}: e_tot RMS xy {ov['e_tot_xy']['rms']*100:.1f} cm, z {ov['e_tot_z']['rms']*100:.1f} cm, "
                f"p95 {ov['e_tot']['p95']*100:.1f} cm, within {self.tol*100:.0f} cm {ov['pct_within_tol']:.1f} %, "
                f"e_loc RMS xy {ov['e_loc_xy']['rms']*100:.1f} z {ov['e_loc_z']['rms']*100:.1f} cm, min sep "
                f"{ov['min_sep_m']:.3f} m, LOST {ov['lost_events']}, freeze {ov['freeze_events']} -> {base}_summary.json")
        else:
            self.get_logger().warn(f"no scored samples (phase ended '{self.phase}') -> {base}_summary.json")


def main():
    rclpy.init()
    n = FormationEvaluator()
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        if not n.done:
            n.finish()
        n.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
