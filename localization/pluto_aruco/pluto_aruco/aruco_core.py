"""
ArUco pose estimation core (no ROS, no Gazebo): marker detection, marker pose from one camera, and the
camera -> world transform for a fixed (ceiling-mounted) camera. Used identically for the simulated and the
real Logitech C920; only the intrinsics (camera_info) and the camera mounting pose differ.

Frames
- world: ENU, z up (the Gazebo world / room frame).
- camera link: Gazebo camera convention, optical axis along +X, image "up" along +Z, image "right" along -Y.
  The mounting pose (xyz, roll-pitch-yaw) is given for this frame, e.g. (0, 0, 3.0, 0, pi/2, 0) = looking down.
- optical: OpenCV convention, z forward, x right, y down (what solvePnP returns).
- marker: OpenCV ArUco convention, origin at the marker centre, x right, y up (as printed), z out of the
  marker (towards the camera). The marker lies flat on top of the drone, so marker z = body z.
- body: base_link (FLU). marker_height = marker centre above base_link along body z;
  marker_yaw = rotation of the printed marker about body z (body yaw = marker yaw - marker_yaw).

OpenCV 4.6 API (cv2.aruco.detectMarkers / DetectorParameters_create); 4.7+ renamed these.
"""
import math

import cv2
import numpy as np

# optical -> camera link (columns: optical x, y, z expressed in the link frame)
R_LINK_OPTICAL = np.array([[0.0, 0.0, 1.0],
                           [-1.0, 0.0, 0.0],
                           [0.0, -1.0, 0.0]])

# Corner marker IDs on the arena floor (DICT_4X4_50)
FLOOR_IDS = (6, 5, 7, 10)

# Floor marker centres ordered by floor_marker_ids in the RunCam configuration.
FLOOR_WORLD_ARENA = np.array([
    [0.0, 0.0, 0.0],  # ID 6: origin
    [0.0, 3.0, 0.0],  # ID 5
    [3.0, 0.0, 0.0],  # ID 7
    [3.0, 3.0, 0.0],  # ID 10
], dtype=np.float64)


def rot_rpy(roll, pitch, yaw):
    """Rotation matrix for fixed-axis roll-pitch-yaw (SDF / ROS convention): R = Rz(yaw) Ry(pitch) Rx(roll)."""
    cr, sr, cp, sp, cy, sy = math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch), math.cos(yaw), math.sin(yaw)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def rot_z(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def quat_from_rot(R):
    """(x, y, z, w) from a rotation matrix."""
    t = np.trace(R)
    if t > 0:
        s = math.sqrt(t + 1.0) * 2
        return ((R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s, 0.25 * s)
    i = int(np.argmax(np.diag(R)))
    if i == 0:
        s = math.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2
        return (0.25 * s, (R[0, 1] + R[1, 0]) / s, (R[0, 2] + R[2, 0]) / s, (R[2, 1] - R[1, 2]) / s)
    if i == 1:
        s = math.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2
        return ((R[0, 1] + R[1, 0]) / s, 0.25 * s, (R[1, 2] + R[2, 1]) / s, (R[0, 2] - R[2, 0]) / s)
    s = math.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2
    return ((R[0, 2] + R[2, 0]) / s, (R[1, 2] + R[2, 1]) / s, 0.25 * s, (R[1, 0] - R[0, 1]) / s)


def make_detector(dict_name="DICT_4X4_50", min_marker_distance_rate=0.01, min_marker_perimeter_rate=0.002):
    """
    min_marker_distance_rate: OpenCV default 0.05. A marker printed on a white plate (quiet zone) on a dark
    drone gives two nested square candidates (plate outline and marker) whose corners are closer than
    5 % of the perimeter; OpenCV 4.6 then keeps the LARGER one (the plate), which has no valid code, and the
    marker is never decoded. 0.01 keeps both. Applies to the real stickers as well.
    min_marker_perimeter_rate: OpenCV default 0.03. For wide-angle lenses (e.g. RunCam 5 145 deg FOV), markers
    at higher distance or altitude produce smaller perimeters; 0.002 allows detecting these smaller projections.
    """
    dictionary = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, dict_name))
    params = cv2.aruco.DetectorParameters_create()
    params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    params.minMarkerDistanceRate = min_marker_distance_rate
    params.minMarkerPerimeterRate = min_marker_perimeter_rate
    return dictionary, params


def detect(gray, dictionary, params):
    """Returns {marker_id: corners (4, 2) float32, order TL, TR, BR, BL}."""
    corners, ids, _ = cv2.aruco.detectMarkers(gray, dictionary, parameters=params)
    if ids is None:
        return {}
    return {int(i): c.reshape(4, 2) for i, c in zip(ids.ravel(), corners)}


def marker_object_points(size):
    h = size / 2.0
    # same order as the detected corners (TL, TR, BR, BL), marker frame x right, y up
    return np.array([[-h, h, 0.0], [h, h, 0.0], [h, -h, 0.0], [-h, -h, 0.0]], dtype=np.float64)


def dilate_corners(corners, dilation_px):
    """
    Grow the detected marker square by dilation_px pixels per side (corners scaled about their centroid).
    Compensates a constant apparent edge erosion (blur / edge rendering makes the black square look a few
    pixels smaller), which biases the range from the marker size by a fraction that grows with distance.
    """
    if not dilation_px:
        return corners
    c = corners.mean(axis=0)
    side = float(np.mean([np.linalg.norm(corners[k] - corners[(k + 1) % 4]) for k in range(4)]))
    return c + (corners - c) * ((side + dilation_px) / side)


def marker_side_px(corners):
    return float(np.mean([np.linalg.norm(corners[k] - corners[(k + 1) % 4]) for k in range(4)]))


def marker_pose_optical(corners, size, K, D):
    """solvePnP (IPPE_SQUARE) -> (R_optical_marker 3x3, t_optical_marker 3) or None."""
    ok, rvec, tvec = cv2.solvePnP(marker_object_points(size), corners.astype(np.float64), K, D,
                                  flags=cv2.SOLVEPNP_IPPE_SQUARE)
    if not ok:
        return None
    R, _ = cv2.Rodrigues(rvec)
    return R, tvec.ravel()


class CeilingCamera:
    """Fixed camera: mounting pose (Gazebo camera-link convention) + intrinsics."""

    def __init__(self, xyz, rpy, K, D):
        self.t_world_link = np.asarray(xyz, dtype=float)
        self.R_world_optical = rot_rpy(*rpy) @ R_LINK_OPTICAL
        self.K = np.asarray(K, dtype=float).reshape(3, 3)
        self.D = np.asarray(D, dtype=float).ravel() if D is not None and len(D) else np.zeros(5)

    def body_pose_world(self, corners, marker_size, marker_height, marker_yaw=0.0, range_scale=1.0, dilation_px=0.0):
        """
        Drone base_link pose in the world from one detected marker.
        range_scale: multiplies the camera-to-marker distance along the viewing ray (marker-size / depth bias
        correction, see ground_range_scale). Returns (position xyz (3,), R_world_body 3x3,
        marker_centre_world (3,)) or None.
        """
        res = marker_pose_optical(dilate_corners(corners, dilation_px), marker_size, self.K, self.D)
        if res is None:
            return None
        R_om, t_om = res
        R_wm = self.R_world_optical @ R_om
        p_marker = self.R_world_optical @ (t_om * range_scale) + self.t_world_link
        R_wb = R_wm @ rot_z(-marker_yaw)
        p_body = p_marker - R_wb[:, 2] * marker_height
        return p_body, R_wb, p_marker

    def corner_rays_world(self, corners):
        """Unit-free viewing-ray directions (world frame) through the given pixel corners (distortion removed)."""
        und = cv2.undistortPoints(corners.reshape(-1, 1, 2).astype(np.float64), self.K, self.D).reshape(-1, 2)
        return (self.R_world_optical @ np.column_stack([und, np.ones(len(und))]).T).T

    def body_pose_world_level(self, corners, marker_size, marker_height, marker_yaw=0.0, dilation_px=0.0):
        """
        Drone pose from one marker ASSUMING THE MARKER IS HORIZONTAL (drone level).
        Cut the four corner rays with a horizontal plane: the cut square scales linearly with the plane's
        depth below the camera, so the marker height is the depth at which the square's side equals
        marker_size. Exact perspective at any viewing angle, no tilt degrees of freedom to absorb pixel
        errors (general PnP turned a few px of edge error into tilt + depth error off-axis: +7..11 cm z at
        1 m from the image axis in sim). Error from a real tilt t: side shrinks by cos(t) (5 deg: 0.4 %).
        Returns (position xyz (3,), R_world_body 3x3, marker_centre_world (3,)) or None.
        """
        rays = self.corner_rays_world(dilate_corners(corners, dilation_px))
        if np.any(rays[:, 2] >= -1e-6):
            return None
        unit = rays / -rays[:, 2:3]                         # ray points 1 m below the camera (relative)
        side_unit = float(np.mean([np.linalg.norm(unit[k, :2] - unit[(k + 1) % 4, :2]) for k in range(4)]))
        depth = marker_size / side_unit                     # camera height minus marker height
        pts = self.t_world_link + unit * depth              # marker corners in the world (z = marker plane)
        centre = pts.mean(axis=0)                           # square: corner mean = centre
        xdir = (pts[1] - pts[0]) + (pts[2] - pts[3])        # TL->TR and BL->BR = marker +x
        yaw_m = math.atan2(xdir[1], xdir[0])
        R_wb = rot_z(yaw_m - marker_yaw)
        p_body = centre - np.array([0.0, 0.0, marker_height])
        return p_body, R_wb, centre

    def ground_range_scale(self, marker_centre_world, marker_true_z):
        """
        Range scale that moves a marker seen at marker_centre_world (computed with range_scale 1) along its
        viewing ray to the known height marker_true_z (a drone standing on the floor).
        """
        cz = self.t_world_link[2]
        dz = cz - marker_centre_world[2]
        return (cz - marker_true_z) / dz if abs(dz) > 1e-6 else 1.0

    def project(self, p_world):
        """Pixel (u, v) of a world point, or None if behind the camera."""
        p_o = self.R_world_optical.T @ (np.asarray(p_world, float) - self.t_world_link)
        if p_o[2] <= 1e-6:
            return None
        uv, _ = cv2.projectPoints(p_o.reshape(1, 3), np.zeros(3), np.zeros(3), self.K, self.D)
        return uv.ravel()


def yaw_of(R):
    return math.atan2(R[1, 0], R[0, 0])


def wrap_pi(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def floor_centers(markers, matrix, distortion, floor_ids=FLOOR_IDS):
    """
    Computes undistorted center points of floor markers from their detected quads.
    Uses intersection of marker diagonals.
    """
    if not all(i in markers for i in floor_ids):
        return None
    quads = np.stack([markers[i] for i in floor_ids])
    points = cv2.undistortPoints(quads.reshape(-1, 1, 2).astype(np.float64),
                                 matrix, distortion, P=matrix).reshape(len(floor_ids), 4, 2)
    p = np.concatenate((points, np.ones((len(floor_ids), 4, 1))), axis=2)
    centers = np.cross(np.cross(p[:, 0], p[:, 2]), np.cross(p[:, 1], p[:, 3]))
    if np.any(np.abs(centers[:, 2]) < 1e-9) or not np.isfinite(centers).all():
        return None
    return centers[:, :2] / centers[:, 2:]


def poses(objects, pixels, matrix, distortion, method):
    """
    Generator yielding (rotation, translation, rms) for solvePnPGeneric.
    """
    try:
        _, rotations, translations, _ = cv2.solvePnPGeneric(
            np.asarray(objects, dtype=np.float64),
            np.asarray(pixels, dtype=np.float64),
            np.asarray(matrix, dtype=np.float64),
            np.asarray(distortion, dtype=np.float64) if distortion is not None and len(distortion) else None,
            flags=method
        )
    except cv2.error:
        return
    for rvec, tvec in zip(rotations, translations):
        if not np.isfinite(rvec).all() or not np.isfinite(tvec).all():
            continue
        rotation = cv2.Rodrigues(rvec)[0]
        translation = tvec.ravel()
        if np.any(objects @ rotation[2] + translation[2] <= 0):
            continue
        projected = cv2.projectPoints(objects, rvec, tvec, matrix, distortion)[0]
        residual = projected.reshape(-1, 2) - pixels
        rms = float(np.sqrt(np.mean(np.sum(residual ** 2, axis=1))))
        if math.isfinite(rms):
            yield rotation, translation, rms


def lock_floor(samples, world=FLOOR_WORLD_ARENA, matrix=None, height=3.048):
    """
    Computes the world-to-camera inverse transform from accumulated floor center observations.
    Returns (R_wc, t_wc, rms):
      R_wc: 3x3 rotation from camera optical frame to arena world frame
      t_wc: 3x1 camera position in arena world frame (m)
      rms: reprojection RMS fit error in pixels
    """
    pixels = np.median(samples, axis=0)
    candidates = []
    for method in (cv2.SOLVEPNP_IPPE, cv2.SOLVEPNP_ITERATIVE):
        for rotation, translation, rms in poses(world, pixels, matrix, None, method):
            inverse = rotation.T
            camera = -inverse @ translation
            candidates.append((rms, inverse, camera))
    if not candidates:
        raise RuntimeError("Floor rejected: no valid pose.")
    valid = [p for p in candidates if 0.7 * height <= p[2][2] <= 1.3 * height and p[0] <= 5.0]
    if not valid:
        rms, _, camera = min(candidates, key=lambda p: p[0])
        raise RuntimeError(f"Floor rejected: camera Z={camera[2]:.2f} m, fit={rms:.2f} px")
    rms, inverse, camera = min(valid, key=lambda p: p[0])
    return inverse, camera, rms


def marker_pose_floor(quad, marker_size, matrix, distortion, R_wc, t_wc, marker_height=0.02721, marker_yaw=0.0, max_rms=4.0):
    """
    Computes drone body pose in arena world frame using floor-locked camera pose.
    R_wc: 3x3 rotation from camera optical frame to world frame
    t_wc: 3x1 camera position in world frame
    Returns (p_body, R_wb, p_marker_world, rms) or None.
    """
    edges = np.linalg.norm(np.roll(quad, -1, axis=0) - quad, axis=1)
    if edges.min() < 8:
        return None
    square = marker_object_points(marker_size)

    best = None
    for R_cm, t_cm, rms in poses(square, quad, matrix, distortion, cv2.SOLVEPNP_IPPE_SQUARE):
        if best is None or rms < best[0]:
            best = (rms, R_cm, t_cm)

    if best is None or best[0] > max_rms:
        return None

    rms, R_cm, t_cm = best
    p_marker_world = R_wc @ t_cm + t_wc
    R_wm = R_wc @ R_cm
    R_wb = R_wm @ rot_z(-marker_yaw)
    p_body = p_marker_world - R_wb[:, 2] * marker_height
    return p_body, R_wb, p_marker_world, rms


def track_missing(previous_gray, gray, tracks, decoded, now, max_age=0.25):
    """
    Bidirectional Lucas-Kanade optical flow on marker corners from runcam_shits.
    tracks: dict of marker_id -> (corners (4,2), last_seen_timestamp)
    decoded: set or dict of marker_ids already detected in current frame
    now: current timestamp (s)
    """
    if previous_gray is None or previous_gray.shape != gray.shape:
        return {}

    candidates = [
        (marker_id, corners, last_seen)
        for marker_id, (corners, last_seen) in tracks.items()
        if marker_id not in decoded and now - last_seen <= max_age
    ]
    if not candidates:
        return {}

    points = np.concatenate([item[1] for item in candidates])
    points = np.ascontiguousarray(points, dtype=np.float32).reshape(-1, 1, 2)
    settings = {"winSize": (31, 31), "maxLevel": 3}

    moved, forward_status, _ = cv2.calcOpticalFlowPyrLK(
        previous_gray, gray, points, None, **settings
    )
    if moved is None or forward_status is None:
        return {}

    forward_ok = forward_status.ravel().astype(bool)
    forward_ok &= np.isfinite(moved).all(axis=(1, 2))
    if not forward_ok.any():
        return {}

    returned, backward_status, _ = cv2.calcOpticalFlowPyrLK(
        gray, previous_gray, moved[forward_ok], None, **settings
    )
    if returned is None or backward_status is None:
        return {}

    error = np.linalg.norm(
        (returned - points[forward_ok]).reshape(-1, 2), axis=1
    )
    valid = forward_ok.copy()
    valid[forward_ok] = (backward_status.ravel() != 0) & (error <= 2.0)

    height, width = gray.shape
    tracked = {}
    for index, (marker_id, old_corners, last_seen) in enumerate(candidates):
        section = slice(index * 4, index * 4 + 4)
        if not valid[section].all():
            continue

        corners = moved[section].reshape(4, 2)
        x, y = corners.T
        if (x < 1).any() or (x >= width - 1).any():
            continue
        if (y < 1).any() or (y >= height - 1).any():
            continue

        old_area = cv2.contourArea(old_corners, oriented=True)
        area = cv2.contourArea(corners, oriented=True)
        if abs(old_area) < 1 or abs(area) < 36:
            continue
        if not cv2.isContourConvex(corners) or not 0.55 <= area / old_area <= 1.8:
            continue

        tracked[marker_id] = (corners, last_seen)

    return tracked


def enhance_image(gray, clahe=None):
    """CLAHE and unsharp masking image enhancement for recovering low-contrast / blurred markers."""
    if clahe is None:
        clahe = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(8, 8))
    enhanced = clahe.apply(gray)
    soft = cv2.GaussianBlur(enhanced, (0, 0), 1.0)
    return cv2.addWeighted(enhanced, 1.35, soft, -0.35, 0)
