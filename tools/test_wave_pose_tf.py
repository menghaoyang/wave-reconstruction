#!/usr/bin/env python3
"""固定倾角/动态位姿补偿改用 ROS tf 模块后的等价性测试。"""
import math
import os
import sys
import unittest

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
SRC = os.path.join(HERE, "..", "src", "chapter10_tutorials", "src")
sys.path.insert(0, SRC)

import wave_pose_tf as pose_tf  # noqa: E402
import wave_reconstruction_preprocess as prep  # noqa: E402
from wave_reconstruction_imu_heave import (  # noqa: E402
    ImuHeaveEstimator,
    lever_arm_heave_m,
    resolve_lever_arm,
)


def _legacy_fixed_matrix(degrees: float) -> np.ndarray:
    rad = np.deg2rad(degrees)
    c, s = np.cos(rad), np.sin(rad)
    return np.array([[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]], dtype=float)


def _legacy_compensation_matrix(roll_deg: float, pitch_deg: float) -> np.ndarray:
    roll, pitch = np.deg2rad([roll_deg, pitch_deg])
    cr, sr = np.cos(roll), np.sin(roll)
    cp, sp = np.cos(pitch), np.sin(pitch)
    return np.array(
        [
            [cp, sp * sr, sp * cr],
            [0.0, cr, -sr],
            [-sp, cp * sr, cp * cr],
        ],
        dtype=float,
    )


class FixedTiltTests(unittest.TestCase):
    def test_matrix_matches_legacy_formula(self):
        for deg in (-20.0, 0.0, 15.0, 37.5):
            with self.subTest(deg=deg):
                np.testing.assert_allclose(
                    pose_tf.fixed_tilt_matrix(deg),
                    _legacy_fixed_matrix(deg),
                    rtol=0.0,
                    atol=1e-6,
                )

    def test_rotate_y_matches_legacy_application(self):
        rng = np.random.default_rng(7)
        points = rng.normal(size=(50, 3)).astype(np.float32)
        for deg in (-20.0, 0.0, 15.0):
            rad = np.deg2rad(deg)
            c, s = np.cos(rad), np.sin(rad)
            x, y, z = points[:, 0], points[:, 1], points[:, 2]
            expected = np.stack((x * c + z * s, y, -x * s + z * c), axis=1)
            with self.subTest(deg=deg):
                np.testing.assert_allclose(prep._rotate_y(points, deg), expected, atol=1e-6)

    def test_rotate_y_preserves_float64_dtype(self):
        points = np.array([[0.2, 0.1, 1.0], [-0.4, 0.0, 2.0]], dtype=float)
        self.assertEqual(prep._rotate_y(points, 0.0).dtype, np.float64)


class PoseCompensationTests(unittest.TestCase):
    def test_matrix_matches_legacy_formula(self):
        for roll, pitch in ((0.0, 0.0), (3.0, -2.0), (-7.5, 6.25)):
            with self.subTest(roll=roll, pitch=pitch):
                np.testing.assert_allclose(
                    prep.build_rotation_compensation_matrix(np.array([roll, pitch, 0.0])),
                    _legacy_compensation_matrix(roll, pitch),
                    rtol=0.0,
                    atol=1e-6,
                )

    def test_quaternion_to_rpy_matches_legacy(self):
        rng = np.random.default_rng(11)
        for _ in range(50):
            q = rng.normal(size=4)
            q /= np.linalg.norm(q)
            x, y, z, w = q
            sinr_cosp = 2.0 * (w * x + y * z)
            cosr_cosp = 1.0 - 2.0 * (x * x + y * y)
            roll = math.atan2(sinr_cosp, cosr_cosp)
            sinp = 2.0 * (w * y - z * x)
            pitch = math.copysign(math.pi / 2.0, sinp) if abs(sinp) >= 1.0 else math.asin(sinp)
            siny_cosp = 2.0 * (w * z + x * y)
            cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
            yaw = math.atan2(siny_cosp, cosy_cosp)
            expected = np.degrees([roll, pitch, yaw])
            np.testing.assert_allclose(
                pose_tf.quaternion_to_rpy_deg(x, y, z, w), expected, atol=1e-5
            )

    def test_preprocess_uses_fixed_matrix_without_changing_result(self):
        rng = np.random.default_rng(3)
        points = rng.uniform(-50.0, 200.0, size=(200, 3)).astype(np.float32)
        angles = np.array([2.5, -1.5, 0.0], dtype=np.float32)
        base = prep.preprocess_points(
            points, 15.0, 10.0, 200.0, True, True, angles,
            prep.build_rotation_compensation_matrix(angles),
        )
        with_matrix = prep.preprocess_points(
            points, 15.0, 10.0, 200.0, True, True, angles,
            prep.build_rotation_compensation_matrix(angles),
            fixed_rot_matrix=pose_tf.fixed_tilt_matrix(15.0),
        )
        for got, want in zip(with_matrix, base):
            np.testing.assert_array_equal(got, want)

    def test_bridge_caches_matrices_without_publishing(self):
        bridge = pose_tf.PoseTfBridge("lidar", "tilted", "level", 15.0, enable=False)
        np.testing.assert_allclose(bridge.fixed_matrix, _legacy_fixed_matrix(15.0), atol=1e-6)
        comp = bridge.update_attitude_deg(np.array([3.0, -2.0, 0.0], dtype=np.float32))
        np.testing.assert_allclose(comp, _legacy_compensation_matrix(3.0, -2.0), atol=1e-6)
        np.testing.assert_array_equal(bridge.compensation_matrix, comp)


class HeaveLeverArmTests(unittest.TestCase):
    def test_resolve_lever_arm_follows_mount_position(self):
        nan = float("nan")
        self.assertEqual(resolve_lever_arm("bow", nan, nan, nan, 105.0), (0.0, 0.0, 0.0))
        self.assertEqual(resolve_lever_arm("stern", nan, nan, nan, 105.0), (105.0, 0.0, 0.0))
        self.assertEqual(resolve_lever_arm("aft", nan, nan, nan, 105.0), (105.0, 0.0, 0.0))
        self.assertEqual(resolve_lever_arm("bow", 2.0, 1.0, 0.5, 105.0), (2.0, 1.0, 0.5))

    def test_lever_arm_sign_matches_rigid_body_rotation(self):
        lever = (105.0, 0.0, 0.0)
        self.assertAlmostEqual(lever_arm_heave_m(0.0, 0.0, lever), 0.0, places=9)
        # pitch 抬头 -> 艏部上升（正）
        self.assertGreater(lever_arm_heave_m(np.deg2rad(1.0), 0.0, lever), 1.8)
        # roll 左舷上抬 -> 位于左舷侧的点下降（负）
        self.assertLess(lever_arm_heave_m(0.0, np.deg2rad(1.0), (0.0, 5.0, 0.0)), -0.08)
        self.assertEqual(lever_arm_heave_m(0.1, 0.1, (0.0, 0.0, 0.0)), 0.0)

    def test_bridge_lever_heave_matches_tf_chain_composition(self):
        bridge = pose_tf.PoseTfBridge(
            "lidar", "tilt", "level", 15.0, enable=False, lever_arm_m=(105.0, 0.0, 0.0)
        )
        self.assertEqual(bridge.lever_arm_heave_m(), 0.0)
        bridge.update_attitude_deg(np.array([3.0, -2.0, 0.0], dtype=np.float32))
        # TF 链 level <- tilt 的 z 分量 = (C^T r)_z
        expected = float(
            (bridge.compensation_matrix.T.astype(float) @ np.array([105.0, 0.0, 0.0]))[2]
        )
        self.assertAlmostEqual(bridge.lever_arm_heave_m(), expected, places=6)
        # 与解析小角度式相差应在 0.1 m 内（3°/2° 量级）
        self.assertLess(
            abs(bridge.lever_arm_heave_m() - lever_arm_heave_m(np.deg2rad(-2.0), np.deg2rad(3.0), (105.0, 0.0, 0.0))),
            0.1,
        )

    def test_bridge_zero_lever_arm_publishes_zero_heave(self):
        bridge = pose_tf.PoseTfBridge(
            "lidar", "tilt", "level", 15.0, enable=False, lever_arm_m=(0.0, 0.0, 0.0)
        )
        bridge.update_attitude_deg(np.array([4.0, 3.0, 0.0], dtype=np.float32))
        self.assertEqual(bridge.lever_arm_heave_m(), 0.0)

    def test_estimate_uses_tf_lever_heave_when_provided(self):
        fs, amp, period = 100.0, 1.0, 6.0
        w = 2.0 * np.pi / period
        est = ImuHeaveEstimator(window_sec=12.0, highpass_hz=0.05, lever_arm_m=(105.0, 0.0, 0.0))
        n = int(40 * fs)
        for i in range(n):
            t = i / fs
            est.push(t, -amp * w * w * np.sin(w * t) + 9.81, 0.02, 0.0)
        heave_imu, heave_analytic, _ = est.estimate()
        _, heave_from_tf, _ = est.estimate(lever_heave_m=0.0)
        self.assertTrue(np.isfinite(heave_imu))
        # 传入 tf 杠杆臂 0 时不再叠加 105 m 的解析杠杆臂项
        self.assertAlmostEqual(heave_from_tf, heave_imu, places=9)
        self.assertNotAlmostEqual(heave_analytic, heave_from_tf, places=3)


class ImuAttitudeEstimatorTests(unittest.TestCase):
    """无 orientation 字段的 IMU（Livox /livox/imu）姿态估计与补偿矩阵。"""

    G = 9.80665

    @staticmethod
    def _sensor_to_level(roll_deg: float, pitch_deg: float, yaw_deg: float = 0.0) -> np.ndarray:
        return np.array(
            pose_tf._tft.euler_matrix(
                math.radians(roll_deg), math.radians(pitch_deg), math.radians(yaw_deg)
            )[:3, :3],
            dtype=float,
        )

    def _accel_sensor(self, roll_deg: float, pitch_deg: float) -> np.ndarray:
        rot = self._sensor_to_level(roll_deg, pitch_deg)
        return rot.T @ np.array([0.0, 0.0, self.G])

    def test_static_tilt_converges_to_truth(self):
        for roll_deg, pitch_deg in ((0.0, 0.0), (0.0, 60.0), (5.0, 60.0), (-7.0, 58.0)):
            acc = self._accel_sensor(roll_deg, pitch_deg)
            est = pose_tf.ImuAttitudeEstimator(kp=2.0)
            t = 0.0
            for _ in range(1500):
                t += 0.005
                q = est.update(t, 0.0, 0.0, 0.0, acc[0], acc[1], acc[2])
            rot = pose_tf.quaternion_to_matrix3(q).astype(float)
            roll = math.degrees(math.atan2(rot[2, 1], rot[2, 2]))
            pitch = math.degrees(math.atan2(-rot[2, 0], math.hypot(rot[2, 1], rot[2, 2])))
            self.assertAlmostEqual(roll, roll_deg, delta=0.05)
            self.assertAlmostEqual(pitch, pitch_deg, delta=0.05)

    def test_g_unit_accel_converges_from_attitude_error(self):
        """Livox 加速度以 g 为单位时，重力校正仍能收敛姿态误差。"""
        roll_deg, pitch_deg = 1.93, 55.05
        accel_si = self._accel_sensor(roll_deg, pitch_deg)
        accel_g = accel_si / self.G
        truth = self._sensor_to_level(roll_deg, pitch_deg)
        truth_up_sensor = truth.T @ np.array([0.0, 0.0, 1.0])
        est = pose_tf.ImuAttitudeEstimator(kp=2.0)
        est.init_from_accel(0.0, 0.0, 1.0)
        t = 0.0
        for _ in range(2000):
            t += 0.005
            q = est.update(t, 0.0, 0.0, 0.0, *accel_g)
        rot = pose_tf.quaternion_to_matrix3(q).astype(float)
        gravity_error_deg = math.degrees(math.acos(np.clip(
            rot[2, :] @ truth_up_sensor, -1.0, 1.0
        )))
        self.assertLess(gravity_error_deg, 0.2)

    def test_dynamic_roll_tracked_with_gyro(self):
        static = self._sensor_to_level(0.0, 60.0)
        est = pose_tf.ImuAttitudeEstimator(kp=0.2)
        est.init_from_accel(*self._accel_sensor(0.0, 60.0))
        dt = 0.005
        amp, period = 6.0, 6.0
        w = 2.0 * math.pi / period
        worst = 0.0
        for i in range(1, 2400):
            t = i * dt
            phi = amp * math.sin(w * t)
            phi_dot = math.radians(amp * w * math.cos(w * t))
            # 物理合成：R_sensor = R_body · R_static（船体横摇叠加在安装倾角上）
            truth = self._sensor_to_level(phi, 0.0) @ static
            acc = truth.T @ np.array([0.0, 0.0, self.G])
            # 传感器系角速度：ω_s = R_sensor^T · ω_level
            omega = truth.T @ np.array([phi_dot, 0.0, 0.0])
            q = est.update(t, omega[0], omega[1], omega[2], acc[0], acc[1], acc[2])
            if t > 2.0:
                rot = pose_tf.quaternion_to_matrix3(q).astype(float)
                err = math.degrees(
                    math.acos(max(-1.0, min(1.0, float(np.clip(rot[2, :] @ truth[2, :], -1, 1)))))
                )
                worst = max(worst, err)
        self.assertLess(worst, 0.5, f"动态姿态跟踪误差过大: {worst:.3f} deg")

    def test_sensor_frame_matrix_levels_cloud_exactly(self):
        rng = np.random.default_rng(7)
        points = rng.normal(size=(8, 3)) * 40.0
        rot_static = pose_tf.fixed_tilt_matrix(60.0).astype(float)
        for roll_deg, pitch_deg in ((0.0, 0.0), (5.0, 0.0), (-4.0, 3.0), (10.0, -6.0)):
            rot_sensor = self._sensor_to_level(roll_deg, pitch_deg) @ rot_static
            comp = rot_static @ rot_sensor  # 代码里 rot_comp_matrix 的取值
            leveled = (comp.T @ (rot_static @ points.T)).T
            truth = (rot_sensor.T @ points.T).T
            self.assertLess(float(np.abs(leveled - truth).max()), 1e-3)

    def test_legacy_tilt_matrix_is_not_exact_for_large_tilt(self):
        """反例：旧口径（仅 roll/pitch，忽略 yaw）在 60° 安装下会有明显残差。"""
        rot_static = pose_tf.fixed_tilt_matrix(60.0).astype(float)
        rot_sensor = self._sensor_to_level(6.0, 0.0) @ rot_static
        legacy = prep.build_rotation_compensation_matrix(
            np.array(pose_tf.quaternion_to_rpy_deg(
                *pose_tf._tft.quaternion_from_matrix(
                    np.vstack([np.hstack([rot_sensor, np.zeros((3, 1))]), [0, 0, 0, 1]])
                )
            )).astype(np.float32)
        )
        points = np.array([[50.0, 0.0, 0.0], [100.0, 0.0, 0.0]], dtype=float)
        leveled = (legacy.T @ (rot_static @ points.T)).T
        truth = (rot_sensor.T @ points.T).T
        self.assertGreater(float(np.abs(leveled - truth).max()), 1.0)


if __name__ == "__main__":
    unittest.main()
