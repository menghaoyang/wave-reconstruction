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


if __name__ == "__main__":
    unittest.main()
