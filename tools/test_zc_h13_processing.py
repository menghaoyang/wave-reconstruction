import unittest
import math

import numpy as np

from wave_reconstruction_method_zc import (
    _compute_probe_metrics,
    _interpolate_local_extreme,
    _resolve_smooth_window,
)
from wave_irregular_publisher_portable import _phase_at_time_origin
from analyze_round5_7_spatial_ablation import dense_area_h13


class ZcH13ProcessingTests(unittest.TestCase):
    def test_fixed_physical_width_maps_to_equivalent_sample_span(self):
        self.assertEqual(_resolve_smooth_window(0.2, 3, 0.4), 3)
        self.assertEqual(_resolve_smooth_window(0.1, 3, 0.4), 5)
        self.assertEqual(_resolve_smooth_window(0.1, 3, 0.0), 3)

    def test_local_parabola_recovers_between_sample_peak(self):
        times = [-0.2, 0.0, 0.2]
        values = [-(t - 0.13) ** 2 + 2.0 for t in times]
        vertex_time, vertex_value = _interpolate_local_extreme(times, values, 1, "max")
        self.assertAlmostEqual(vertex_time, 0.13, places=10)
        self.assertAlmostEqual(vertex_value, 2.0, places=10)

    def test_local_parabola_recovers_between_sample_trough(self):
        times = [-0.2, 0.0, 0.2]
        values = [(t + 0.07) ** 2 - 1.0 for t in times]
        vertex_time, vertex_value = _interpolate_local_extreme(times, values, 1, "min")
        self.assertAlmostEqual(vertex_time, -0.07, places=10)
        self.assertAlmostEqual(vertex_value, -1.0, places=10)

    def test_boundary_extreme_falls_back_to_sample(self):
        times = [0.0, 1.0, 2.0]
        values = [3.0, 2.0, 1.0]
        self.assertEqual(_interpolate_local_extreme(times, values, 0, "max"), (0.0, 3.0))

    def test_interpolated_extrema_reduce_discrete_h13_error(self):
        dt = 0.2
        times = np.arange(0.0, 600.0, dt)
        heights = 2.0 * np.sin(2.0 * math.pi * times / 3.6 + 0.23)
        raw = _compute_probe_metrics(times, heights, 2.5, 20.0, 0, 1.0,
                                     compute_spectrum=False,
                                     zc_extrema_interp_enable=False)[0]
        fitted = _compute_probe_metrics(times, heights, 2.5, 20.0, 0, 1.0,
                                        compute_spectrum=False,
                                        zc_extrema_interp_enable=True)[0]
        self.assertLess(abs(fitted - 4.0), abs(raw - 4.0))
        self.assertAlmostEqual(fitted, 4.0, delta=0.01)

    def test_phase_lock_preserves_wave_phase_at_generator_start(self):
        phase0 = 0.37
        omega = 2.0 * math.pi / 5.1
        origin = 1_793_626_000.0
        shifted = _phase_at_time_origin(phase0, omega, origin)
        self.assertAlmostEqual(math.sin(shifted - omega * origin), math.sin(phase0), places=6)

    def test_dense_area_truth_matches_spatially_uniform_wave(self):
        value = dense_area_h13([(0.5, 1e9, 10.0, 0.0, 0.2)], 1000.0, grid_n=3)
        self.assertAlmostEqual(value, 1.0, places=3)


if __name__ == "__main__":
    unittest.main()
