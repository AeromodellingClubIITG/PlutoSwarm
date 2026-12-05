"""Unit tests for the VL53L0X ToF height estimator and camera-ray integration."""
import math

from pluto_rc_interface.vl53l0x_tof import Vl53l0xHeightEstimator


def test_vl53l0x_flat_and_tilted_height():
    est = Vl53l0xHeightEstimator(min_range=0.03, max_range=2.0, mount_z=-0.020, alpha=1.0)
    # Level drone at z=0.80 m -> true range = 0.80 - 0.020 = 0.780 m
    est.update_imu((0.0, 0.0, 0.0, 1.0))
    z = est.update_range(0.780, t=1.0)
    assert abs(z - 0.80) < 1e-6

    # Drone pitched 20 deg: slant range increases by 1/cos(20 deg)
    roll = math.radians(20.0)
    est.update_imu((math.sin(roll / 2.0), 0.0, 0.0, math.cos(roll / 2.0)))
    slant = 0.780 / math.cos(roll)
    z2 = est.update_range(slant, t=1.03)
    assert abs(z2 - 0.80) < 1e-5


def test_vl53l0x_floor_and_out_of_range():
    est = Vl53l0xHeightEstimator(min_range=0.03, max_range=2.0, mount_z=-0.020, ground_z=0.0232)
    # Resting on pad: gpu_lidar returns +inf (or -inf) when closer than min_range
    assert abs(est.update_range(float("inf"), t=0.05) - 0.0232) < 1e-6
    assert abs(est.update_range(float("-inf"), t=0.1) - 0.0232) < 1e-6
    # Climb smoothly into mid-air, then exceed max_range (> 2.0 m): rejected
    for idx, r in enumerate([0.10, 0.35, 0.65, 0.95, 1.25, 1.50]):
        est.update_range(r, t=0.15 + 0.03 * idx)
    assert est.update_range(float("inf"), t=0.40) is None
    assert est.update_range(2.05, t=0.43) is None


def test_vl53l0x_spike_gate_and_camera_ray_merge():
    est = Vl53l0xHeightEstimator(alpha=1.0, max_jump_m=0.35, camera_xyz=(0.0, 0.0, 3.048), marker_height=0.02721)
    est.update_range(0.780, t=1.0)  # z = 0.80 m

    # Single-frame outlier spike (e.g. flying over another drone) is rejected
    assert est.update_range(0.250, t=1.03) is None
    assert abs(est.z - 0.80) < 1e-6

    # Camera reports biased depth (z = 0.10 m instead of 0.80 m), scaling XY outward along viewing ray
    # True drone at (0.40, -0.30, 0.80): marker at (0.40, -0.30, 0.82721), dz_true = 3.048 - 0.82721 = 2.22079
    dz_true = 3.048 - (0.80 + 0.02721)
    dz_biased = 3.048 - (0.10 + 0.02721)
    scale = dz_biased / dz_true
    x, y, z = est.merge_camera_pose((0.40 * scale, -0.30 * scale, 0.10), now=1.05, ray_project=True)
    assert abs(z - 0.80) < 1e-6
    assert abs(x - 0.40) < 1e-6
    assert abs(y - (-0.30)) < 1e-6


def test_floor_height_corrects_slant_and_mount_at_tilt():
    from pluto_rc_interface.vl53l0x_tof import floor_height

    tilt = math.radians(25)
    q = (math.sin(tilt / 2), 0.0, 0.0, math.cos(tilt / 2))
    distance = 0.8 / math.cos(tilt) - 0.02
    assert math.isclose(floor_height(distance, 0.03, 2.0, q, -0.02, 0.85), 0.8)
    for invalid in (float("inf"), float("-inf"), float("nan"), 0.01, 2.0):
        assert floor_height(invalid, 0.03, 2.0, q, -0.02, 0.85) is None
    assert floor_height(distance, 0.03, 2.0, (1, 0, 0, 0), -0.02, 0.85) is None


def test_tof_z_authority_and_baro_fallback():
    from pluto_rc_interface.ekf import EkfEstimator

    ekf = EkfEstimator()
    ekf.init_state((1.4, 1.5, 1.2))
    assert ekf.update_tof(1.0, sigma=0.02, gate=0.30)
    z = ekf.x[2]
    assert abs(z - 1.0) < 0.01
    assert not ekf.update_tof(0.40, sigma=0.02, gate=0.15)
    for _ in range(3):
        # Includes camera XY re-lock. It must preserve the independently observed Z.
        ekf.update_pose((3.0, 1.5, 1.5), use_z=False)
        ekf.update_baro(1.25, 0.0, use_altitude=False)
    assert math.isclose(ekf.x[2], z)
    assert math.isclose(ekf.x[0], 3.0)
    assert ekf.update_baro(1.25, use_altitude=True)
    assert math.isclose(ekf.x[2], z)
    ekf.update_pose((3.0, 1.5, 0.9), use_z=True)
    assert ekf.x[2] < z


def test_msp_tof_decoder_rejects_the_stock_reply():
    import struct
    from pluto_msp.protocol import MSP_SONAR_ALTITUDE, Telemetry, decode_into

    telemetry = Telemetry()
    assert not decode_into(telemetry, MSP_SONAR_ALTITUDE, struct.pack("<i", 0))
    assert telemetry.tof_sequence is None
    assert decode_into(telemetry, MSP_SONAR_ALTITUDE, struct.pack("<HHI", 780, 9700, 4))
    assert (telemetry.tof_mm, telemetry.tof_cosine, telemetry.tof_sequence) == (780, 0.97, 4)
    assert decode_into(telemetry, MSP_SONAR_ALTITUDE, struct.pack("<HHI", 0, 9700, 5))
    assert telemetry.tof_mm == 0


def test_constant_velocity_prediction_updates_covariance_without_imu():
    import numpy as np
    from pluto_rc_interface.ekf import EkfEstimator

    ekf = EkfEstimator()
    ekf.init_state((1.0, 2.0, 0.8), vel=(1.0, -0.1, 0.0), yaw=0.5)
    covariance = ekf.P.copy()
    ekf.predict_constant_velocity(0.1)
    pos, vel, yaw = ekf.get_state()
    np.testing.assert_allclose(pos, (1.1, 1.99, 0.8))
    np.testing.assert_allclose(vel, (1.0, -0.1, 0.0))
    assert yaw == 0.5
    assert ekf.P[2, 2] > covariance[2, 2]
    two_steps = EkfEstimator()
    two_steps.init_state((1.0, 2.0, 0.8), vel=(1.0, -0.1, 0.0), yaw=0.5)
    two_steps.predict_constant_velocity(0.04)
    two_steps.predict_constant_velocity(0.06)
    np.testing.assert_allclose(two_steps.P, ekf.P)


def test_first_tof_fix_recovers_from_camera_depth_bias():
    from pluto_rc_interface.ekf import EkfEstimator

    ekf = EkfEstimator()
    ekf.init_state((1.4, 1.5, 0.3), vel=(0.1, 0.2, -1.0), yaw=0.5)
    assert not ekf.update_tof(0.9, sigma=0.02, gate=0.30)
    ekf.initialize_tof_height(0.9, sigma=0.02)
    assert ekf.get_state() == ((1.4, 1.5, 0.9), (0.1, 0.2, 0.0), 0.5)
    assert not ekf.update_tof(0.4, sigma=0.02, gate=0.15)
    assert ekf.update_tof(0.91, sigma=0.02, gate=0.15)
