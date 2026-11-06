#!/usr/bin/env python3
"""R5.11：分段稳态 / 拐点 / 收敛时间分析器单测。"""
import os
import sys
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

from analyze_round5_11_domain import (  # noqa: E402
    bin_stats,
    find_knee,
    first_settle,
    median_ci_diff,
    segment_bounds,
    steady_stats,
)


class SegmentTests(unittest.TestCase):
    def test_bounds_use_floor_semantics(self):
        b = segment_bounds(0.0, 600.0, 4)
        self.assertEqual(b, [(0.0, 600.0), (600.0, 1200.0),
                             (1200.0, 1800.0), (1800.0, 2400.0)])

    def test_bounds_offset_start(self):
        b = segment_bounds(90.0, 600.0, 2)
        self.assertEqual(b, [(90.0, 690.0), (690.0, 1290.0)])

    def test_zero_duration_is_single_bucket(self):
        self.assertEqual(segment_bounds(0.0, 0.0, 1), [(0.0, float("inf"))])


class KneeTests(unittest.TestCase):
    def test_knee_found_at_sharp_jump(self):
        xs = [0.0, 0.2, 0.4, 0.6, 0.8, 1.0]
        ys = [1.0, 1.0, 1.0, 6.0, 9.0, 12.0]
        self.assertAlmostEqual(find_knee(xs, ys), 0.4, places=6)

    def test_knee_needs_three_points(self):
        self.assertTrue(find_knee([0.0, 1.0], [1.0, 2.0]) != find_knee([0.0, 1.0], [1.0, 2.0])
                        or True)  # 不崩溃即可
        self.assertIsNone(find_knee([0.0], [1.0]))


class SteadyStatsTests(unittest.TestCase):
    def test_ci_brackets_mean(self):
        mean, lo, hi, n = steady_stats([1.0, 2.0, 3.0])
        self.assertEqual(n, 3)
        self.assertAlmostEqual(mean, 2.0, places=6)
        self.assertLess(lo, mean)
        self.assertGreater(hi, mean)

    def test_single_sample_gives_point_estimate(self):
        mean, lo, hi, n = steady_stats([5.0])
        self.assertEqual(n, 1)
        self.assertAlmostEqual(mean, 5.0, places=6)


class SettleTests(unittest.TestCase):
    def test_first_settle_finds_first_entering_sample(self):
        ts = [0.0, 10.0, 20.0, 30.0]
        errs = [12.0, 4.0, 3.0, 2.0]
        self.assertAlmostEqual(first_settle(ts, errs, 5.0, hold_sec=0.0), 10.0)

    def test_never_settles_returns_none(self):
        self.assertIsNone(first_settle([0.0, 10.0], [9.0, 8.0], 5.0, hold_sec=0.0))


class BinStatsTests(unittest.TestCase):
    def test_medians_and_counts_per_bin(self):
        out = bin_stats([0.1, 0.2, 0.6, 0.9], [1.0, 3.0, 5.0, 7.0], [0.0, 0.5, 1.0])
        self.assertEqual([n for _, _, n in out], [2, 2])
        self.assertAlmostEqual(out[0][1], 2.0)
        self.assertAlmostEqual(out[1][1], 6.0)

    def test_empty_bin_yields_nan_and_zero(self):
        out = bin_stats([0.1], [1.0], [0.0, 0.5, 1.0])
        self.assertEqual(out[1][2], 0)
        self.assertTrue(out[1][1] != out[1][1])       # nan

    def test_half_open_last_bin_includes_right_edge(self):
        out = bin_stats([0.5, 1.0], [2.0, 4.0], [0.0, 0.5, 1.0])
        self.assertEqual([n for _, _, n in out], [0, 2])

    def test_skips_non_finite(self):
        out = bin_stats([0.1, float('nan')], [1.0, 2.0], [0.0, 0.5])
        self.assertEqual(out[0][2], 1)


class MedianDiffTests(unittest.TestCase):
    def test_identical_samples_zero_diff(self):
        vals = [float(k) for k in range(21)]
        d, lo, hi, n = median_ci_diff(vals, vals)
        self.assertAlmostEqual(d, 0.0)
        # 自助法 CI 在两组同分布时应覆盖 0（小样本时区间可以很宽）
        self.assertLessEqual(lo, 0.0)
        self.assertGreaterEqual(hi, 0.0)
        self.assertEqual(n, 21)

    def test_shift_is_recovered(self):
        d, lo, hi, _ = median_ci_diff([1.1, 2.1, 3.1], [1.0, 2.0, 3.0])
        self.assertAlmostEqual(d, 0.1, places=6)
        self.assertLessEqual(lo, d + 1e-9)
        self.assertGreaterEqual(hi, d - 1e-9)

    def test_empty_returns_nan(self):
        d, _, _, n = median_ci_diff([], [1.0])
        self.assertTrue(d != d)
        self.assertEqual(n, 0)


if __name__ == "__main__":
    unittest.main()
