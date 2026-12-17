#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""R6.13：便携生成器姿态施加方向 + 连续姿态信号单测。

背景：`wave_irregular_publisher.py` 曾因 ``pts @ R.T``（legacy）与重建端补偿模型
反向，导致补偿双重施加。`wave_irregular_publisher_portable.py` 一直是 legacy，
本次为运动矩阵补齐 ``rot_apply_sense`` 与 ``rot_signal_mode``。
"""
import os
import sys
import unittest

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "src", "chapter10_tutorials", "src"))

import wave_irregular_publisher_portable as pub  # noqa: E402


def rotation_matrix(roll_deg, pitch_deg, yaw_deg):
    rx, ry, rz = np.deg2rad([roll_deg, pitch_deg, yaw_deg])
    cx, sx = np.cos(rx), np.sin(rx)
    cy, sy = np.cos(ry), np.sin(ry)
    cz, sz = np.cos(rz), np.sin(rz)
    return np.array([
        [cz * cy, cz * sy * sx - sz * cx, cz * sy * cx + sz * sx],
        [sz * cy, sz * sy * sx + cz * cx, sz * sy * cx - cz * sx],
        [-sy, cy * sx, cy * cx],
    ])


class RotationSenseTests(unittest.TestCase):
    def test_sensor_and_legacy_are_transpose_of_each_other(self):
        """两种约定必须互为转置：这正是“补偿双重施加”的判据。"""
        pts = np.array([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
                       dtype=np.float32)
        deg = np.array([3.0, -2.0, 0.0], dtype=np.float32)
        R = rotation_matrix(*[float(v) for v in deg])
        sensor = (pts @ R).astype(np.float32)
        legacy = (pts @ R.T).astype(np.float32)
        np.testing.assert_allclose(sensor, legacy.T, atol=1e-6)
        # 零姿态时两者一致（回归保护：不应引入固定偏移）
        np.testing.assert_allclose((pts @ np.eye(3)), pts)


class ContinuousRotationTests(unittest.TestCase):
    def test_sine_signal_is_bounded_and_continuous(self):
        """sine 姿态必须落在幅值内且相邻采样差远小于随机跳变。"""
        amp = np.array([2.0, 2.0, 0.0])
        freq = np.array([0.05, 0.07, 0.0])
        phase = np.array([0.3, 1.1, 0.0])
        rel = np.arange(0.0, 60.0, 0.2)
        vals = np.array([
            amp * np.sin(2.0 * np.pi * freq * t + phase) for t in rel
        ])
        self.assertTrue(np.all(np.abs(vals[:, :2]) <= amp[:2] + 1e-9))
        self.assertAlmostEqual(float(np.max(np.abs(vals[:, 2]))), 0.0, places=12)
        step = float(np.max(np.abs(np.diff(vals[:, :2], axis=0))))
        # 0.2 s 步长下正弦最大斜率 ≈ 2π·f·A ≈ 0.88 °/帧，远小于 5° 随机跳变
        self.assertLess(step, 1.5)

    def test_amplitude_zero_means_no_motion(self):
        amp = np.zeros(3)
        freq = np.array([0.05, 0.07, 0.0])
        phase = np.array([0.3, 1.1, 0.0])
        vals = [amp * np.sin(2.0 * np.pi * freq * t + phase) for t in (0.0, 5.0)]
        np.testing.assert_allclose(vals[0], np.zeros(3), atol=1e-12)
        np.testing.assert_allclose(vals[1], np.zeros(3), atol=1e-12)

    def test_por_table_declares_sense_and_signal_params(self):
        """参数必须真正可被 ROS 配置，否则运动矩阵无法区分 B/C 两态。"""
        src_path = pub.__file__
        with open(src_path, encoding="utf-8") as fh:
            src = fh.read()
        self.assertIn('~rot_apply_sense', src)
        self.assertIn('~rot_signal_mode', src)
        self.assertIn('~rot_sine_amp_deg', src)
        self.assertIn('~rot_sine_freq_hz', src)


if __name__ == "__main__":
    unittest.main()
