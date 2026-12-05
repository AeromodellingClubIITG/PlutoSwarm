"""Synthetic round trip: render a marker with a known pose through a pinhole camera, detect, recover pose."""
import math

import cv2
import numpy as np

from pluto_aruco import aruco_core as ac


def _render(cam, body_xyz, body_yaw, size, height, marker_id=3, W=1920, H=1080):
    d, _ = ac.make_detector()
    px = 400
    img_m = cv2.aruco.drawMarker(d, marker_id, px)
    img_m = cv2.copyMakeBorder(img_m, 40, 40, 40, 40, cv2.BORDER_CONSTANT, value=255)
    plate = size * (px + 80) / px
    R_wb = ac.rot_z(body_yaw)
    centre = np.asarray(body_xyz) + R_wb[:, 2] * height
    h = plate / 2.0
    corners_w = [centre + R_wb @ np.array(v) for v in ([-h, h, 0], [h, h, 0], [h, -h, 0], [-h, -h, 0])]
    dst = np.array([cam.project(p) for p in corners_w], dtype=np.float32)
    src = np.array([[0, 0], [px + 80, 0], [px + 80, px + 80], [0, px + 80]], dtype=np.float32)
    Hm = cv2.getPerspectiveTransform(src, dst)
    canvas = np.full((H, W), 140, np.uint8)
    warped = cv2.warpPerspective(img_m, Hm, (W, H), borderValue=0)
    mask = cv2.warpPerspective(np.full_like(img_m, 255), Hm, (W, H), borderValue=0)
    canvas[mask > 0] = warped[mask > 0]
    return canvas


def test_round_trip():
    f = 960 / math.tan(1.2290 / 2)
    K = np.array([[f, 0, 959.5], [0, f, 539.5], [0, 0, 1]])
    cam = ac.CeilingCamera((0, 0, 3.0), (0, math.pi / 2, 0), K, np.zeros(5))
    d, p = ac.make_detector()
    for xyz, yaw in [((0.3, -0.2, 1.5), 0.4), ((-0.5, 0.3, 0.8), -1.2), ((0.0, 0.0, 0.03), 2.5)]:
        img = _render(cam, xyz, yaw, 0.05, 0.027)
        det = ac.detect(img, d, p)
        assert 3 in det, f"marker not detected at {xyz}"
        pos, R, _ = cam.body_pose_world(det[3], 0.05, 0.027)
        # Checks the frame chain (signs, axes, yaw), not accuracy (measured in Gazebo, see README).
        # Monocular 5 cm marker, 1080p: depth comes from the marker's apparent size (~47 px at 1.5 m below
        # the camera -> ~2 %/px); on these interpolated synthetic images the refined corners sit slightly
        # outside the true edge, so depth is biased short by a few cm and leaks into x/y off-axis.
        dist = 3.0 - xyz[2]                       # camera to marker, m
        assert np.linalg.norm(pos[:2] - np.array(xyz[:2])) < 0.015 * dist, (pos, xyz)
        assert abs(pos[2] - xyz[2]) < 0.04 * dist, (pos, xyz)
        assert abs(ac.wrap_pi(ac.yaw_of(R) - yaw)) < math.radians(3), (ac.yaw_of(R), yaw)


def test_projection_centre():
    f = 1360.0
    K = np.array([[f, 0, 960], [0, f, 540], [0, 0, 1]])
    cam = ac.CeilingCamera((0, 0, 3.0), (0, math.pi / 2, 0), K, None)
    u, v = cam.project((0, 0, 0))
    assert abs(u - 960) < 1e-6 and abs(v - 540) < 1e-6
    u, v = cam.project((0.5, 0, 1.0))       # world +X = image up
    assert v < 540 and abs(u - 960) < 1e-6
    u, v = cam.project((0, 0.5, 1.0))       # world +Y = image left
    assert u < 960 and abs(v - 540) < 1e-6


def test_ground_range_scale_recovers_bias():
    """A range biased by factor b (marker looks 1/b size) is corrected by the scale computed on the floor."""
    cam = ac.CeilingCamera((0, 0, 3.0), (0, math.pi / 2, 0), np.eye(3), None)
    true_marker = np.array([0.4, -0.3, 0.05])
    c = cam.t_world_link
    for b in (0.92, 1.0, 1.08):
        seen = c + (true_marker - c) * b                      # what a biased estimate would report
        k = cam.ground_range_scale(seen, true_marker[2])
        assert np.allclose(c + (seen - c) * k, true_marker, atol=1e-9)
        assert abs(k * b - 1.0) < 1e-9


def test_dilate_corners_grows_side():
    sq = np.array([[0, 0], [20, 0], [20, 20], [0, 20]], dtype=float)
    out = ac.dilate_corners(sq, 2.0)
    assert abs(ac.marker_side_px(out) - 22.0) < 1e-9
    assert np.allclose(out.mean(axis=0), sq.mean(axis=0))


def test_level_model_round_trip():
    f = 960 / math.tan(1.2290 / 2)
    K = np.array([[f, 0, 959.5], [0, f, 539.5], [0, 0, 1]])
    cam = ac.CeilingCamera((0, 0, 3.0), (0, math.pi / 2, 0), K, np.zeros(5))
    d, p = ac.make_detector()
    for xyz, yaw in [((0.3, -0.2, 1.5), 0.4), ((-0.5, 0.9, 0.8), -1.2), ((0.0, 0.0, 0.03), 2.5)]:
        det = ac.detect(_render(cam, xyz, yaw, 0.05, 0.027), d, p)
        pos, R, _ = cam.body_pose_world_level(det[3], 0.05, 0.027)
        dist = 3.0 - xyz[2]
        assert np.linalg.norm(pos[:2] - np.array(xyz[:2])) < 0.015 * dist, (pos, xyz)
        assert abs(pos[2] - xyz[2]) < 0.04 * dist, (pos, xyz)
        assert abs(ac.wrap_pi(ac.yaw_of(R) - yaw)) < math.radians(3)


def test_floor_lock_arena():
    # Synthetic floor markers at standard arena corners
    f = 621.85
    K = np.array([[f, 0, 640.0], [0, f, 360.0], [0, 0, 1]])
    cam = ac.CeilingCamera((0, 0, 3.048), (0, math.pi / 2, 0), K, np.zeros(5))

    # Project the 4 floor markers to camera pixels
    samples = []
    # Order: 6, 5, 7, 10
    centers_2d = []
    for corner_pt in ac.FLOOR_WORLD_ARENA:
        uv = cam.project(corner_pt)
        centers_2d.append(uv)
    samples.append(np.array(centers_2d))

    R_wc, t_wc, rms = ac.lock_floor(samples, ac.FLOOR_WORLD_ARENA, K, height=3.048)
    assert np.allclose(t_wc, [0, 0, 3.048], atol=0.05)
    assert rms < 1.0


def test_optical_flow_tracking():
    # Create two grayscale images with a square moving slightly
    gray1 = np.full((200, 200), 128, dtype=np.uint8)
    gray2 = np.full((200, 200), 128, dtype=np.uint8)

    # Draw a 40x40 black square
    gray1[50:90, 50:90] = 0
    gray2[52:92, 53:93] = 0  # moved by dx=+3, dy=+2

    corners1 = np.array([[50, 50], [90, 50], [90, 90], [50, 90]], dtype=np.float32)
    tracks = {1: (corners1, 0.0)}
    decoded = set()  # marker 1 was missed by detector in frame 2

    tracked = ac.track_missing(gray1, gray2, tracks, decoded, now=0.033, max_age=0.25)
    assert 1 in tracked
    c_tracked, _ = tracked[1]
    assert np.allclose(c_tracked.mean(axis=0), [73.0, 72.0], atol=2.0)
