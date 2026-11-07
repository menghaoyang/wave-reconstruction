#!/usr/bin/env python3
"""Task 3: LSE snapshot and pointwise surface prediction tests."""
import math
import os
import sys
import unittest

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
SRC = os.path.join(HERE, "..", "src", "chapter10_tutorials", "src")
sys.path.insert(0, SRC)

from wave_reconstruction_method_lse_spec import (  # noqa: E402
    G,
    _blocks_mean,
    estimate_lse_spectrum,
    predict_lse_surface,
)


def synth_wave(duration=90.0, rate=2.0, points_per_frame=36, length=6.0, seed=4):
    rng = np.random.default_rng(seed)
    direction = math.radians(45.0)
    periods = np.linspace(8.0, 14.0, 6)
    amplitudes = np.full(periods.size, 0.18)
    phases = rng.uniform(0.0, 2.0 * math.pi, periods.size)
    rows = []
    for frame in range(int(duration * rate)):
        t = frame / rate
        x = rng.uniform(-length / 2.0, length / 2.0, points_per_frame)
        y = rng.uniform(-length / 2.0, length / 2.0, points_per_frame)
        z = np.zeros(points_per_frame)
        for amp, period, phase in zip(amplitudes, periods, phases):
            omega = 2.0 * math.pi / period
            wave_k = omega * omega / G
            along = x * math.cos(direction) + y * math.sin(direction)
            z += amp * np.sin(wave_k * along - omega * t + phase)
        rows.extend((t, float(x[i]), float(y[i]), float(z[i]))
                    for i in range(points_per_frame))
    return np.asarray(rows, dtype=np.float64)


class PointPredictionTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.samples = synth_wave()
        cls.options = dict(
            window_sec=90.0,
            decim_hz=1.0,
            fmin=0.03,
            fmax=0.50,
            scan_step_deg=9.0,
            golden_tol_deg=0.2,
            rss_invalid=0.95,
            dir_decim_hz=2.0,
            dir_window_sec=90.0,
            sigma_enable=False,
        )
        cls.result = estimate_lse_spectrum(cls.samples, **cls.options)

    def test_valid_fit_exports_reconstructable_snapshot(self):
        self.assertTrue(self.result["valid"])
        snapshot = self.result["model_snapshot"]
        for key in ("dir_deg", "f_line", "a_coef", "b_coef", "time_origin_sec",
                    "window_start_sec", "window_end_sec"):
            self.assertIn(key, snapshot)
        block = _blocks_mean(self.samples, self.options["decim_hz"])
        block = block[block[:, 0] >= block[-1, 0] - self.options["window_sec"]]
        predicted = predict_lse_surface(snapshot, block[:, :3])
        self.assertEqual(predicted.shape, (block.shape[0],))
        self.assertTrue(np.isfinite(predicted).all())
        self.assertLess(float(np.median(np.abs(predicted - block[:, 3]))),
                        float(np.median(np.abs(block[:, 3] - np.median(block[:, 3])))))

    def test_prediction_uses_snapshot_time_origin_and_direction_phase(self):
        frequency = np.array([0.125], dtype=float)
        snapshot = {
            "dir_deg": 0.0,
            "f_line": frequency,
            "a_coef": np.array([1.2]),
            "b_coef": np.array([-0.4]),
            "time_origin_sec": 10.0,
            "window_start_sec": 10.0,
            "window_end_sec": 20.0,
        }
        samples = np.array([[10.0, 0.0, 0.0], [12.0, 1.0, 0.0],
                            [23.0, -0.5, 0.2]], dtype=float)
        omega = 2.0 * math.pi * frequency[0]
        wave_k = omega * omega / G
        along = samples[:, 1]
        phase = omega * (samples[:, 0] - 10.0) - wave_k * along
        expected = 1.2 * np.cos(phase) - 0.4 * np.sin(phase)
        np.testing.assert_allclose(predict_lse_surface(snapshot, samples), expected,
                                   rtol=1e-12, atol=1e-12)

    def test_malformed_snapshot_fails_open_with_nan_predictions(self):
        samples = np.array([[30.0, 1.0, -1.0], [31.0, 0.0, 0.0]], dtype=float)
        predicted = predict_lse_surface({"dir_deg": 45.0}, samples)
        self.assertTrue(np.isnan(predicted).all())

    def test_snapshot_arrays_do_not_alias_estimator_working_arrays(self):
        snapshot = self.result["model_snapshot"]
        original = snapshot["f_line"].copy()
        snapshot["f_line"][0] += 1.0
        self.assertTrue(np.array_equal(self.result["f_line"], original))


if __name__ == "__main__":
    unittest.main()
