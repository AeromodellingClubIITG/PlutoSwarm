#!/usr/bin/env python3
"""
Accuracy report for the ceiling-camera ArUco pose estimate (simulation only).

Compares /pluto_N/camera_pose with the simulator's ground truth (evaluation only; nothing here feeds a
controller). Reference topic: gt_topic (default /pluto_N/pose = gt_pose_source output, ground truth at 60 Hz
with no noise configured; lighter than the 110 Hz ground_truth/odom stream, which cost ~60 % CPU in Python).
Set gt_topic:=ground_truth/odom to use the raw odometry instead. Per processed camera frame (/ceiling_camera/aruco_frames) it
also checks, from the ground truth, whether each marker was inside the image (with a margin), to separate
"not detected" from "out of view".

  ros2 run pluto_aruco aruco_accuracy --ros-args -p drones:="[1,2,3,4]" -p duration:=60.0
Prints a report every report_period s and at the end (Ctrl-C or duration).
"""
import bisect
import json
import math

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import String

from pluto_aruco import aruco_core as ac


def _stamp(h):
    return h.stamp.sec + h.stamp.nanosec * 1e-9


def _yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class ArucoAccuracy(Node):
    def __init__(self):
        super().__init__("aruco_accuracy")
        d = self.declare_parameter
        self.ids = [int(v) for v in d("drones", [1, 2, 3, 4]).value]
        self.duration = float(d("duration", 0.0).value)
        self.period = float(d("report_period", 10.0).value)
        self.marker_height = float(d("marker_height", 0.02721).value)
        self.margin_px = float(d("fov_margin_px", 30.0).value)
        self.gt_topic = d("gt_topic", "pose").value
        self.est_topic = d("est_topic", "camera_pose").value     # camera mode: est_topic:=pose gt_topic:=gt_pose
        csv_path = d("csv_path", "").value                      # optional per-sample log
        self.csv = open(csv_path, "w") if csv_path else None
        if self.csv:
            self.csv.write("stamp,id,est_x,est_y,est_z,est_yaw,gt_x,gt_y,gt_z,gt_yaw\n")
        cam_xyz = [float(v) for v in d("camera_xyz", [0.0, 0.0, 3.0]).value]
        cam_rpy = [float(v) for v in d("camera_rpy", [0.0, math.pi / 2, 0.0]).value]
        self.W, self.H = int(d("image_width", 1920).value), int(d("image_height", 1080).value)
        f = (self.W / 2.0) / math.tan(float(d("hfov", 1.7453).value) / 2.0)
        K = np.array([[f, 0, (self.W - 1) / 2.0], [0, f, (self.H - 1) / 2.0], [0, 0, 1]])
        self.cam = ac.CeilingCamera(cam_xyz, cam_rpy, K, None)
        self.gt = {i: ([], []) for i in self.ids}             # stamps, (pos, yaw)
        self.err = {i: [] for i in self.ids}                  # (dx, dy, dz, dyaw, z_true)
        self.vis = {i: [0, 0, 0] for i in self.ids}           # frames in view, detected in view, detected out of view
        self.proc = []
        self.t_first = None
        for i in self.ids:
            if self.gt_topic == "ground_truth/odom":
                self.create_subscription(Odometry, f"/pluto_{i}/ground_truth/odom", self._gt_cb(i), 50)
            else:
                self.create_subscription(PoseStamped, f"/pluto_{i}/{self.gt_topic}", self._gt_cb(i), 50)
            self.create_subscription(PoseStamped, f"/pluto_{i}/{self.est_topic}", self._cam_cb(i), 50)
        self.create_subscription(String, "/ceiling_camera/aruco_frames", self._on_frame, 50)
        self.create_timer(self.period, self.report)

    def _gt_cb(self, i):
        def cb(m):
            st, val = self.gt[i]
            st.append(_stamp(m.header))
            pose = m.pose.pose if isinstance(m, Odometry) else m.pose
            p = pose.position
            val.append((np.array([p.x, p.y, p.z]), _yaw(pose.orientation)))
            if len(st) > 5000:
                del st[:1000]; del val[:1000]
        return cb

    def _gt_at(self, i, t):
        st, val = self.gt[i]
        if not st:
            return None
        k = bisect.bisect_left(st, t)
        cands = [j for j in (k - 1, k) if 0 <= j < len(st)]
        j = min(cands, key=lambda j: abs(st[j] - t))
        return val[j] if abs(st[j] - t) < 0.02 else None

    def _cam_cb(self, i):
        def cb(m):
            g = self._gt_at(i, _stamp(m.header))
            if g is None:
                return
            p = m.pose.position
            e = np.array([p.x, p.y, p.z]) - g[0]
            if self.csv:
                self.csv.write(f"{_stamp(m.header):.3f},{i},{p.x:.4f},{p.y:.4f},{p.z:.4f},{_yaw(m.pose.orientation):.4f},"
                               f"{g[0][0]:.4f},{g[0][1]:.4f},{g[0][2]:.4f},{g[1]:.4f}\n")
            self.err[i].append((e[0], e[1], e[2], ac.wrap_pi(_yaw(m.pose.orientation) - g[1]), g[0][2]))
        return cb

    def _on_frame(self, m):
        f = json.loads(m.data)
        t = f["stamp"]
        if self.t_first is None:
            self.t_first = t
        self.proc.append(f["proc_ms"])
        for i in self.ids:
            g = self._gt_at(i, t)
            if g is None:
                continue
            centre = g[0] + np.array([0, 0, self.marker_height])
            uv = self.cam.project(centre)
            inside = uv is not None and self.margin_px <= uv[0] <= self.W - self.margin_px \
                and self.margin_px <= uv[1] <= self.H - self.margin_px
            det = i in f["ids"]
            if inside:
                self.vis[i][0] += 1
                self.vis[i][1] += det
            elif det:
                self.vis[i][2] += 1
        if self.duration > 0 and t - self.t_first >= self.duration:
            self.report(final=True)
            raise SystemExit

    def report(self, final=False):
        lines = ["=" * 92, f"ArUco ceiling-camera accuracy ({'FINAL' if final else 'running'})",
                 f"{'drone':<8}{'in view':>8}{'det.rate':>9}{'n':>6}{'xy mean':>9}{'xy RMS':>8}{'xy max':>8}"
                 f"{'z bias':>8}{'z RMS':>8}{'yaw bias':>9}{'yaw RMS':>9}  (cm / deg)"]
        allxy = []
        for i in self.ids:
            fin, det, _ = self.vis[i]
            e = np.array(self.err[i]) if self.err[i] else np.zeros((0, 5))
            rate = f"{100.0 * det / fin:6.1f}%" if fin else "   n/a"
            if len(e):
                xy = np.hypot(e[:, 0], e[:, 1]) * 100
                allxy.append(xy)
                lines.append(f"pluto_{i:<2}{fin:>8}{rate:>9}{len(e):>6}{xy.mean():>9.2f}{math.sqrt((xy**2).mean()):>8.2f}"
                             f"{xy.max():>8.2f}{e[:, 2].mean()*100:>8.2f}{math.sqrt((e[:, 2]**2).mean())*100:>8.2f}"
                             f"{math.degrees(math.atan2(np.sin(e[:, 3]).mean(), np.cos(e[:, 3]).mean())):>9.2f}"
                             f"{math.degrees(math.sqrt((e[:, 3]**2).mean())):>9.2f}")
            else:
                lines.append(f"pluto_{i:<2}{fin:>8}{rate:>9}{0:>6}   (no camera poses matched)")
        if self.proc:
            p = np.array(self.proc)
            lines.append(f"processing: {len(p)} frames, detect+PnP mean {p.mean():.1f} ms, p95 {np.percentile(p, 95):.1f} ms")
        lines.append("=" * 92)
        if self.csv:
            self.csv.flush()
        print("\n".join(lines), flush=True)   # print: also works after Ctrl-C shut the context down


def main():
    rclpy.init()
    n = ArucoAccuracy()
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, ExternalShutdownException):
        n.report(final=True)
    except SystemExit:
        pass
    finally:
        n.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
