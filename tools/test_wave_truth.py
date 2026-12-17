#!/usr/bin/env python3
"""R5.9 Task5：wave_truth 真值口径单测（解析可算用例）。"""
import math
import unittest

import numpy as np

from wave_truth import (circular_diff, dense_area_h13, dense_area_sigma4,
                        dense_probe_h13, regression_slope, true_dual_peaks)


def monochromatic(amplitude=0.5, wavelength=100.0, period=8.0, direction=45.0):
    """单色平面波：解析 H1/3 = 2A，4σ = 2√2·A。"""
    return [(amplitude, wavelength, period, direction, 0.0)]


class MonochromaticTruthTests(unittest.TestCase):
    def test_h13_of_sinusoid_is_twice_amplitude(self):
        comps = monochromatic(amplitude=0.5)
        h13 = dense_area_h13(comps, end_time=600.0, duration=200.0, grid_n=5)
        self.assertIsNotNone(h13)
        self.assertAlmostEqual(h13, 1.0, delta=0.05)

    def test_sigma4_of_sinusoid_is_two_sqrt2_amplitude(self):
        comps = monochromatic(amplitude=0.5)
        s4 = dense_area_sigma4(comps, end_time=600.0, duration=200.0, grid_n=5)
        self.assertAlmostEqual(s4, 2.0 * math.sqrt(2.0) * 0.5, delta=0.05)

    def test_area_median_attenuates_short_waves_more_than_pointwise(self):
        # 2 m 网格 + 20 m 波长：面积中位会衰减，逐点方差不会
        comps = monochromatic(amplitude=0.5, wavelength=20.0, period=3.6)
        h13 = dense_area_h13(comps, end_time=600.0, duration=200.0,
                             grid_n=5, x_min=-1, x_max=1, y_min=-1, y_max=1)
        s4 = dense_area_sigma4(comps, end_time=600.0, duration=200.0,
                               grid_n=5, x_min=-1, x_max=1, y_min=-1, y_max=1)
        self.assertLess(h13, 1.0)                       # 中位序列被抹平
        self.assertAlmostEqual(s4, 2.0 * math.sqrt(2.0) * 0.5, delta=0.05)


class ProbeTruthTests(unittest.TestCase):
    def test_probe_h13_uses_same_operator_order_as_fused_zc(self):
        # Same-frequency orthogonal components create spatial interference.
        # The estimator computes H1/3 at each probe and then fuses; taking an
        # area-median series first is a different, attenuated observable.
        comps = [(0.20, 5.0, 3.6, 0.0, 0.2),
                 (0.20, 5.0, 3.6, 90.0, 1.1)]
        probe = dense_probe_h13(comps, 600.0, duration=300.0,
                                x_min=-3.0, x_max=3.0,
                                y_min=-3.0, y_max=3.0, grid_n=5)
        area = dense_area_h13(comps, 600.0, duration=300.0,
                              x_min=-3.0, x_max=3.0,
                              y_min=-3.0, y_max=3.0, grid_n=5)
        self.assertGreater(probe, area)

    def test_probe_and_area_truth_coincide_for_uniform_wave(self):
        comps = monochromatic(amplitude=0.3, wavelength=1.0e9)
        self.assertAlmostEqual(dense_probe_h13(comps, 600.0),
                               dense_area_h13(comps, 600.0), places=10)


class CircularDiffTests(unittest.TestCase):
    def test_wraps_across_north(self):
        self.assertAlmostEqual(circular_diff(350.0, 10.0), -20.0)
        self.assertAlmostEqual(circular_diff(10.0, 350.0), 20.0)

    def test_mod_180_for_gradient(self):
        self.assertAlmostEqual(circular_diff(170.0, 10.0, period=180.0), -20.0)

    def test_nan_passthrough(self):
        self.assertTrue(math.isnan(circular_diff(float("nan"), 10.0)))


class DualPeakTests(unittest.TestCase):
    def test_matches_generator_tp_auto(self):
        tp1, tp2 = true_dual_peaks(4.0)
        self.assertAlmostEqual(tp1, 10.2, places=6)
        self.assertAlmostEqual(tp2, 20.4, places=6)

    def test_low_sea_state(self):
        tp1, tp2 = true_dual_peaks(0.5)
        self.assertAlmostEqual(tp1, 5.1 * math.sqrt(0.5), places=6)
        self.assertAlmostEqual(tp2, 2.0 * tp1, places=6)


class SlopeTests(unittest.TestCase):
    def test_exact_linear_slope(self):
        xs = np.array([1.0, 2.0, 3.0, 4.0])
        ys = 2.0 * xs + 1.0
        self.assertAlmostEqual(regression_slope(xs, ys), 2.0)

    def test_insufficient_points(self):
        self.assertTrue(math.isnan(regression_slope([1.0, 2.0], [1.0, 2.0])))


if __name__ == "__main__":
    unittest.main()
