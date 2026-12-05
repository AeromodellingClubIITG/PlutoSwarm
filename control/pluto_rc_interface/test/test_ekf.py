"""Unit tests for the EKF estimator (ekf.py)."""
import math
import numpy as np

from pluto_rc_interface.ekf import EkfEstimator, quat_to_rot, yaw_from_quat, wrap_angle, G_ACCEL


def test_quat_to_rot():
    # Identity
    R = quat_to_rot([0, 0, 0, 1])
    assert np.allclose(R, np.eye(3))

    # 90 deg rotation around Z: [0, 0, sin(45), cos(45)]
    s = math.sin(math.pi / 4.0)
    c = math.cos(math.pi / 4.0)
    Rz = quat_to_rot([0, 0, s, c])
    assert np.allclose(Rz @ [1, 0, 0], [0, 1, 0], atol=1e-6)
    assert np.allclose(Rz @ [0, 1, 0], [-1, 0, 0], atol=1e-6)
    assert np.allclose(Rz @ [0, 0, 1], [0, 0, 1], atol=1e-6)


def test_yaw_from_quat():
    assert abs(yaw_from_quat([0, 0, 0, 1])) < 1e-6
    s = math.sin(math.pi / 4.0)
    c = math.cos(math.pi / 4.0)
    assert abs(yaw_from_quat([0, 0, s, c]) - (math.pi / 2.0)) < 1e-6


def test_ekf_init():
    ekf = EkfEstimator()
    assert not ekf.initialized
    ekf.init_state([1.0, 2.0, 3.0], [0.1, -0.2, 0.0], yaw=0.5)
    assert ekf.initialized
    pos, vel, yaw = ekf.get_state()
    assert np.allclose(pos, [1.0, 2.0, 3.0])
    assert np.allclose(vel, [0.1, -0.2, 0.0])
    assert abs(yaw - 0.5) < 1e-6


def test_ekf_stationary_hover_and_bias_convergence():
    np.random.seed(42)
    ekf = EkfEstimator(accel_noise=0.02, bias_noise=0.002, cam_noise_xy=0.01, cam_noise_z=0.02)
    true_bias = np.array([0.04, -0.03, 0.08])
    ekf.init_state([0.0, 0.0, 1.0])

    dt_imu = 1.0 / 250.0
    dt_cam = 1.0 / 30.0
    t_cam = 0.0

    for step in range(750):  # 3.0 seconds
        t = step * dt_imu
        a_m = np.array([0.0, 0.0, G_ACCEL]) + true_bias + np.random.normal(0, 0.015, 3)
        ekf.predict_imu(a_m, [0, 0, 0, 1], dt_imu, t=t)

        if t >= t_cam:
            p_cam = np.array([0.0, 0.0, 1.0]) + np.random.normal(0, [0.008, 0.008, 0.015], 3)
            ekf.update_pose(p_cam, t=t)
            t_cam += dt_cam

    pos, vel, _ = ekf.get_state()
    b = ekf.get_bias()
    assert np.allclose(pos, [0.0, 0.0, 1.0], atol=0.03)
    assert np.allclose(vel, [0.0, 0.0, 0.0], atol=0.035)
    assert np.allclose(b, true_bias, atol=0.03)


def test_ekf_dynamic_trajectory_tracking():
    np.random.seed(123)
    ekf = EkfEstimator(accel_noise=0.03, bias_noise=0.002, cam_noise_xy=0.01, cam_noise_z=0.02)
    dt_imu = 1.0 / 250.0
    dt_cam = 1.0 / 30.0
    t_cam = 0.0

    ekf.init_state([0.0, 0.0, 1.0], [0.5 * math.pi, 0.0, 0.0])

    pos_errs = []
    vel_errs = []

    for step in range(750):  # 3.0 seconds
        t = step * dt_imu
        true_x = 0.5 * math.sin(math.pi * t)
        true_vx = 0.5 * math.pi * math.cos(math.pi * t)
        true_ax = -0.5 * (math.pi ** 2) * math.sin(math.pi * t)

        a_m = np.array([true_ax, 0.0, G_ACCEL]) + np.random.normal(0, 0.02, 3)
        ekf.predict_imu(a_m, [0, 0, 0, 1], dt_imu, t=t)

        if t >= t_cam:
            p_cam = np.array([true_x, 0.0, 1.0]) + np.random.normal(0, [0.01, 0.01, 0.015], 3)
            ekf.update_pose(p_cam, t=t)
            t_cam += dt_cam

        if t > 1.0:
            pos, vel, _ = ekf.get_state()
            pos_errs.append(abs(pos[0] - true_x))
            vel_errs.append(abs(vel[0] - true_vx))

    assert np.mean(pos_errs) < 0.015
    assert np.mean(vel_errs) < 0.035


def test_ekf_outlier_rejection():
    ekf = EkfEstimator(outlier_gate_dist=1.0)
    ekf.init_state([0.0, 0.0, 1.0])

    # Settle filter with normal measurements
    for _ in range(30):
        ekf.predict_imu([0, 0, G_ACCEL], [0, 0, 0, 1], 0.01)
        ekf.update_pose([0.0, 0.0, 1.0])

    # Inject a 5-meter outlier glitch
    accepted = ekf.update_pose([5.0, 0.0, 1.0])
    assert not accepted, "Outlier should be rejected by gate"
    pos, _, _ = ekf.get_state()
    assert abs(pos[0]) < 0.1, "Filter state should not jump to outlier"

    # Verify re-acquisition after 3 consecutive measurements
    ekf.update_pose([2.0, 0.0, 1.0])
    ekf.update_pose([2.0, 0.0, 1.0])
    assert ekf.update_pose([2.0, 0.0, 1.0]), "Filter should re-acquire after 3 consecutive frames"
    pos, _, _ = ekf.get_state()
    assert abs(pos[0] - 2.0) < 0.1, "Filter should re-lock to new position"


def test_ekf_yaw_fusion():
    ekf = EkfEstimator()
    ekf.init_state([0.0, 0.0, 1.0], yaw=0.0)

    # Rotate 45 degrees
    s = math.sin(math.pi / 8.0)
    c = math.cos(math.pi / 8.0)
    q = [0, 0, s, c]  # 45 deg yaw
    ekf.predict_imu([0, 0, G_ACCEL], q, 0.01)
    _, _, yaw = ekf.get_state()
    assert abs(yaw - (math.pi / 4.0)) < 0.05


def test_ros_quaternion_and_point_objects():
    class MockQuat:
        def __init__(self, x, y, z, w):
            self.x, self.y, self.z, self.w = x, y, z, w

    class MockPoint:
        def __init__(self, x, y, z):
            self.x, self.y, self.z, self.x = x, y, z, x

    s = math.sin(math.pi / 4.0)
    c = math.cos(math.pi / 4.0)
    mq = MockQuat(0.0, 0.0, s, c)

    # Test yaw_from_quat with ROS Quaternion object
    yaw = yaw_from_quat(mq)
    assert abs(yaw - (math.pi / 2.0)) < 1e-6

    # Test quat_to_rot with ROS Quaternion object
    R = quat_to_rot(mq)
    assert np.allclose(R @ [1, 0, 0], [0, 1, 0], atol=1e-6)

    # Test EKF predict and update with mock objects
    ekf = EkfEstimator()
    ekf.init_state([0.0, 0.0, 1.0])
    ekf.predict_imu(MockPoint(0.0, 0.0, G_ACCEL), mq, 0.01)
    ekf.update_pose(MockPoint(0.0, 0.0, 1.0), q_cam=mq)
    pos, vel, yaw = ekf.get_state()
    assert abs(pos[2] - 1.0) < 0.05
    assert abs(yaw - (math.pi / 2.0)) < 0.05


def test_ekf_baro_fusion():
    ekf = EkfEstimator(baro_noise_z=0.03, baro_noise_vz=0.05)
    ekf.init_state([0.0, 0.0, 1.0])

    # Initial baseline baro reading at hover z=1.0
    ekf.update_baro(alt_m=0.0, vario_m_s=0.0)

    # Drone climbs by 0.5 m to 1.5 m and holds hover
    for _ in range(50):
        ekf.predict_imu([0, 0, G_ACCEL], [0, 0, 0, 1], 0.01)
        ekf.update_baro(alt_m=0.5, vario_m_s=0.0)

    pos, vel, _ = ekf.get_state()
    # Height should track to 1.0 + 0.5 = 1.5 m smoothly
    assert abs(pos[2] - 1.5) < 0.05
    assert abs(vel[2] - 0.0) < 0.05

