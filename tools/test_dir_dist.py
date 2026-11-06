#!/usr/bin/env python3
"""R5.10：方向能量分布估计器单测（纯函数，无 ROS）。"""
import math
import os
import sys
import unittest

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "src", "chapter10_tutorials", "src"))

from wave_reconstruction_method_dir_dist import (  # noqa: E402
    _decimate_frames, estimate_direction_distribution)

G = 9.81


def make_samples(dirs, spread_offsets=None, n_pts=36, rate=5.0, dur=100.0, L=6.0,
                 hs=4.0, tp1=10.2, seed=0):
    """生成 (N,4) 观测。dirs: 主方向；spread_offsets: 各子方向相对主方向的偏角列表。"""
    rng = np.random.default_rng(seed)
    periods = np.linspace(tp1 * 1.35, 2.0 * tp1 * 0.75, 10)
    amps = np.full(10, hs / 4.0 / math.sqrt(10.0))
    phases = rng.uniform(0, 2 * math.pi, 10)
    comps = []
    for a, T, ph in zip(amps, periods, phases):
        if spread_offsets:
            for off in spread_offsets:
                comps.append((a / math.sqrt(len(spread_offsets)), T, dirs + off, float(rng.uniform(0, 2 * math.pi))))
        else:
            comps.append((a, T, dirs, ph))
    rows = []
    for k in range(int(dur * rate)):
        t = k / rate
        xs = rng.uniform(-L / 2, L / 2, n_pts)
        ys = rng.uniform(-L / 2, L / 2, n_pts)
        z = np.zeros(n_pts)
        for a, T, d, ph in comps:
            w = 2 * math.pi / T
            kk = w * w / G
            th = math.radians(d)
            z += a * np.sin(kk * (xs * math.cos(th) + ys * math.sin(th)) - w * t + ph)
        rows.extend((t, xs[i], ys[i], z[i]) for i in range(n_pts))
    return np.asarray(rows, dtype=float)


def ang_err(a, b, period=180.0):
    d = (a - b) % period
    return abs(d - period if d > period / 2 else d)


class DecimationRegressionTests(unittest.TestCase):
    def test_keeps_whole_frames_not_single_rows(self):
        """回归：曾错误地只保留每个时间槽的一行（观测数 6480→200）。"""
        s = make_samples(45.0, dur=20.0, n_pts=36, rate=5.0)
        d = _decimate_frames(s, 2.0)
        self.assertEqual(d.shape[1], 4)
        self.assertAlmostEqual(d.shape[0] / 36.0, 40.0, delta=1.0)   # 20 s × 2 Hz
        self.assertGreater(d.shape[0], 1000)

    def test_timestamps_are_unique_after_decimation(self):
        d = _decimate_frames(make_samples(45.0, dur=20.0), 2.0)
        self.assertEqual(len(np.unique(d[:, 0])), int(d.shape[0] / 36))


class KnownLimitationTests(unittest.TestCase):
    """显式记录：该估计器对短峰无效，不得集成进在线链路（spec §10）。"""

    def test_direction_error_is_unacceptable_for_both_crests(self):
        # 实测：长峰 3–86°、短峰 3–83°，均值均 >20°；目标 ≤5° 未达成（spec §10）
        for label, offs in (("long", None), ("short", [-21.8, 0.0, 21.8])):
            errs = []
            for seed in (0, 1, 2):
                r = estimate_direction_distribution(
                    make_samples(45.0, spread_offsets=offs, seed=seed),
                    n_theta=36, n_freq=8)
                errs.append(ang_err(r["dir_deg"], 45.0))
            self.assertGreater(float(np.mean(errs)), 10.0,
                               f"{label}: 若此断言失败说明方法已改善，应更新 spec §10")


class RobustnessTests(unittest.TestCase):
    def test_empty_is_invalid(self):
        r = estimate_direction_distribution(np.zeros((0, 4)))
        self.assertFalse(r["valid"])

    def test_too_few_samples_is_invalid(self):
        r = estimate_direction_distribution(np.zeros((40, 4)))
        self.assertFalse(r["valid"])

    def test_deterministic(self):
        s = make_samples(45.0, dur=60.0)
        a = estimate_direction_distribution(s, n_theta=24, n_freq=6)
        b = estimate_direction_distribution(s, n_theta=24, n_freq=6)
        self.assertAlmostEqual(a["dir_deg"], b["dir_deg"], places=9)

    def test_energy_distribution_shape(self):
        r = estimate_direction_distribution(make_samples(45.0, dur=60.0), n_theta=24, n_freq=4)
        self.assertEqual(len(r["energy"]), 24)
        self.assertEqual(len(r["thetas_deg"]), 24)
        self.assertAlmostEqual(float(np.sum(r["energy"])), 1.0, places=6)


if __name__ == "__main__":
    unittest.main()
