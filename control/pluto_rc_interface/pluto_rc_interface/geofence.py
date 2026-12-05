"""
Camera field-of-view geofence (doc 01): the overhead camera only localises a drone while its marker is
inside a pyramid (frustum). This module describes the SAFE part of that pyramid and is shared by the
planner (pre-flight check, formation sizing), the drone manager (runtime soft fence) and the evaluator.

    d(z)        = camera_height - (z + marker_height)          camera -> marker plane
    half_long   = d * tan(HFOV/2) * shrink - margin            along the image's long side
    half_short  = d * tan(VFOV/2) * shrink - margin            along the image's short side

`margin` (per side) = drone half size + allowed position error + safety buffer; `shrink` removes the
image border where lens distortion is worst and ArUco detection is least reliable. The safe box is then
intersected with the room walls / ceiling (if a room is configured).

Assumes the camera looks straight down with its image axes aligned to the world axes (`long_axis` says
which world axis the long image side lies along). Pure Python: no ROS, no Gazebo (hardware-safe).
"""
import math
from dataclasses import dataclass, field
from typing import Optional, Tuple

import yaml


@dataclass
class Room:
    center: Tuple[float, float] = (0.0, 0.0)
    size: Tuple[float, float] = (3.0, 3.0)      # inner wall-to-wall extent along world x, y (m)
    ceiling: float = 3.048
    wall_margin: float = 0.25
    ceiling_margin: float = 0.40

    def guard_horizontal(self, target, feedforward, position, velocity, horizon):
        """Keep XY targets inside the wall clearance and brake motion toward a nearby wall."""
        braking_inset = 0.18  # Allow for tracking lag and overhead-camera position error.
        braking_horizon = max(horizon, 0.60)
        xy, xy_velocity, inward = [], [], []
        for c, size, goal, ff, p, v in zip(self.center, self.size, target, feedforward, position, velocity):
            half = max(0.0, size / 2.0 - self.wall_margin - braking_inset)
            lower, upper = c - half, c + half
            goal = min(max(goal, lower), upper)
            predicted = p + braking_horizon * v
            direction = 0
            if min(p, predicted) < lower and max(p, predicted) <= upper:
                goal = max(goal, min(upper, lower + braking_horizon * max(0.0, -v)))
                direction = 1
            elif max(p, predicted) > upper and min(p, predicted) >= lower:
                goal = min(goal, max(lower, upper - braking_horizon * max(0.0, v)))
                direction = -1
            if direction > 0 or goal + horizon * ff < lower:
                ff = max(0.0, ff)
            if direction < 0 or goal + horizon * ff > upper:
                ff = min(0.0, ff)
            xy.append(goal)
            xy_velocity.append(ff)
            inward.append(direction)
        return xy, xy_velocity, inward


@dataclass
class FovGeofence:
    camera_xy: Tuple[float, float] = (0.0, 0.0)  # point on the floor under the lens (optical axis)
    camera_height: float = 3.0                   # lens above the floor (m)
    hfov_deg: float = 70.4                       # C920 16:9, from the 78 deg diagonal (CONFIRM by calibration)
    vfov_deg: float = 43.3
    long_axis: str = "y"                         # world axis along the image's long side
    margin: float = 0.30                         # per side (m)
    shrink: float = 0.88                         # fraction of the image kept (edge distortion)
    marker_height: float = 0.0272                # marker centre above the drone's pose origin (m)
    z_min: float = 0.0                           # flight floor for the soft fence (m)
    z_max: float = 1.20                          # flight ceiling for the soft fence (m)
    room: Optional[Room] = None
    enabled: bool = True
    _tl: float = field(init=False, repr=False, default=0.0)
    _ts: float = field(init=False, repr=False, default=0.0)

    def __post_init__(self):
        if self.long_axis not in ("x", "y"):
            raise ValueError(f"long_axis must be 'x' or 'y', got {self.long_axis!r}")
        self._tl = math.tan(math.radians(self.hfov_deg) / 2.0) * self.shrink
        self._ts = math.tan(math.radians(self.vfov_deg) / 2.0) * self.shrink

    # ------------------------------------------------------------------ construction
    @classmethod
    def from_dict(cls, d: dict) -> "FovGeofence":
        d = dict(d.get("geofence", d))
        room = d.pop("room", None)
        # optional: field of view from calibrated intrinsics (fx, fy in px) and the image size
        fx, fy = d.pop("fx", None), d.pop("fy", None)
        w, h = d.pop("image_width", None), d.pop("image_height", None)
        if fx and w:
            d["hfov_deg"] = math.degrees(2.0 * math.atan(w / 2.0 / fx))
        if fy and h:
            d["vfov_deg"] = math.degrees(2.0 * math.atan(h / 2.0 / fy))
        if "camera_xy" in d:
            d["camera_xy"] = tuple(float(v) for v in d["camera_xy"])
        known = {k: v for k, v in d.items() if k in cls.__dataclass_fields__ and not k.startswith("_")}
        gf = cls(**known)
        if room:
            r = dict(room)
            for k in ("center", "size"):
                if k in r:
                    r[k] = tuple(float(v) for v in r[k])
            gf.room = Room(**r)
        return gf

    @classmethod
    def from_yaml(cls, path: str) -> "FovGeofence":
        with open(path) as f:
            return cls.from_dict(yaml.safe_load(f) or {})

    # ------------------------------------------------------------------ geometry
    def half_extents(self, z: float) -> Tuple[float, float]:
        """Safe half widths (hx, hy) along world x / y around camera_xy for a drone at height z.
        Negative = no safe area at that height."""
        d = self.camera_height - (z + self.marker_height)
        hl, hs = d * self._tl - self.margin, d * self._ts - self.margin
        hx, hy = (hs, hl) if self.long_axis == "y" else (hl, hs)
        if self.room is not None:
            r = self.room
            cx, cy = self.camera_xy
            # room limits expressed as half widths around the camera point (conservative if off-centre)
            rx = r.size[0] / 2.0 - r.wall_margin - abs(cx - r.center[0])
            ry = r.size[1] / 2.0 - r.wall_margin - abs(cy - r.center[1])
            hx, hy = min(hx, rx), min(hy, ry)
        return hx, hy

    def z_limits(self) -> Tuple[float, float]:
        zmax = self.z_max
        if self.room is not None:
            zmax = min(zmax, self.room.ceiling - self.room.ceiling_margin)
        return self.z_min, zmax

    def margin_to_edge(self, x: float, y: float, z: float) -> float:
        """Distance (m) from the drone to the nearest safe-box edge at its height; < 0 = outside."""
        hx, hy = self.half_extents(z)
        dx, dy = abs(x - self.camera_xy[0]), abs(y - self.camera_xy[1])
        zlo, zhi = self.z_limits()
        return min(hx - dx, hy - dy, z - zlo + 1e-9 if z < zlo else math.inf, zhi - z)

    def contains(self, x: float, y: float, z: float, tol: float = 1e-9) -> bool:
        return self.margin_to_edge(x, y, z) >= -tol

    def clamp(self, x: float, y: float, z: float, inset: float = 0.0) -> Tuple[float, float, float]:
        """Nearest point inside the safe box (shrunk by `inset`); z first, then x/y at that z."""
        zlo, zhi = self.z_limits()
        z = min(max(z, zlo), zhi)
        hx, hy = self.half_extents(z)
        hx, hy = max(0.0, hx - inset), max(0.0, hy - inset)
        cx, cy = self.camera_xy
        return (min(max(x, cx - hx), cx + hx), min(max(y, cy - hy), cy + hy), z)

    # ------------------------------------------------------------------ formation sizing
    def max_circle_radius(self, z_top: float) -> float:
        """Largest circle (centred under the camera) that stays inside the safe box up to height z_top."""
        hx, hy = self.half_extents(z_top)
        return max(0.0, min(hx, hy))

    def max_line_half_length(self, z_top: float) -> float:
        """Half length available along the long image axis up to height z_top."""
        hx, hy = self.half_extents(z_top)
        return max(0.0, hy if self.long_axis == "y" else hx)

    def describe(self, z: float) -> str:
        hx, hy = self.half_extents(z)
        return (f"z={z:.2f} m: safe box x {self.camera_xy[0]-hx:+.2f}..{self.camera_xy[0]+hx:+.2f}, "
                f"y {self.camera_xy[1]-hy:+.2f}..{self.camera_xy[1]+hy:+.2f} m ({2*hx:.2f} x {2*hy:.2f} m)")

    def audit(self, traj, step_labels=None):
        """traj: array-like (N, steps, 3). Returns (ok, worst_margin, messages)."""
        worst, msgs, bad = math.inf, [], {}
        n, steps = len(traj), len(traj[0])
        for i in range(n):
            for k in range(steps):
                x, y, z = traj[i][k][0], traj[i][k][1], traj[i][k][2]
                m = self.margin_to_edge(x, y, z)
                worst = min(worst, m)
                if m < -1e-6 and i not in bad:
                    bad[i] = (k, x, y, z, m)
        for i, (k, x, y, z, m) in bad.items():
            lab = f" [{step_labels[k]}]" if step_labels else ""
            msgs.append(f"drone index {i} leaves the camera geofence at step {k}{lab}: "
                        f"({x:+.2f}, {y:+.2f}, {z:.2f}) by {-m*100:.1f} cm; {self.describe(z)}")
        return not bad, worst, msgs


def load(path: Optional[str]) -> Optional[FovGeofence]:
    """None / '' path -> None (no geofence)."""
    if not path:
        return None
    gf = FovGeofence.from_yaml(path)
    return gf if gf.enabled else None
