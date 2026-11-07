#!/usr/bin/env python3
"""Task 4: pure NumPy shadow classifier and clean calibration tests."""
import os
import sys
import unittest

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
SRC = os.path.join(HERE, "..", "src", "chapter10_tutorials", "src")
sys.path.insert(0, SRC)

from wave_noise_shadow import (  # noqa: E402
    NOISE_CANDIDATE,
    UNKNOWN,
    WAVE_LIKE,
    NoiseShadowConfig,
    calibrate_residual_threshold,
    classify_noise_candidates,
)


class ShadowClassifierTests(unittest.TestCase):
    def setUp(self):
        self.config = NoiseShadowConfig(
            residual_threshold_sigma=3.0,
            uncertainty_floor_m=0.05,
            support_radius_m=1.1,
            min_wave_support=2,
            cluster_radius_m=0.7,
            cluster_min_size=3,
            max_model_age_sec=2.0,
            max_rss_norm=0.6,
        )

    def test_clean_wave_and_true_crest_are_wave_like(self):
        xyz = np.array([
            [0.0, 0.0, -0.02], [0.4, 0.0, 0.02], [0.0, 0.4, 0.08],
            [0.4, 0.4, 0.24], [0.8, 0.0, 0.18],
        ])
        labels, diag = classify_noise_candidates(
            xyz, np.zeros(5), 0.1, True, 0.1, 0.05, self.config,
        )
        self.assertTrue(np.all(labels == WAVE_LIKE))
        self.assertEqual(diag["n_candidate"], 0)
        self.assertAlmostEqual(diag["rss_norm"], 0.05)

    def test_isolated_high_point_with_wave_support_is_candidate(self):
        xyz = np.array([
            [0.0, 0.0, 0.00], [0.4, 0.0, 0.02], [0.0, 0.4, -0.01],
            [0.4, 0.4, 0.01], [0.2, 0.2, 0.80],
        ])
        labels, diag = classify_noise_candidates(
            xyz, np.zeros(5), 0.1, True, 0.1, 0.05, self.config,
        )
        self.assertEqual(int(labels[-1]), NOISE_CANDIDATE)
        self.assertEqual(diag["n_candidate"], 1)

    def test_elevated_sparse_cluster_is_candidate_without_surface_neighbors(self):
        xyz = np.array([
            [0.00, 0.00, 0.8], [0.10, 0.00, 0.9], [0.00, 0.10, 1.0],
            [3.0, 3.0, 0.0],
        ])
        labels, diag = classify_noise_candidates(
            xyz, np.zeros(4), 0.1, True, 0.1, 0.05, self.config,
        )
        np.testing.assert_array_equal(labels[:3], np.full(3, NOISE_CANDIDATE))
        self.assertEqual(diag["n_candidate"], 3)

    def test_unsupported_single_high_point_is_unknown_not_deleted_candidate(self):
        xyz = np.array([[5.0, 5.0, 1.0], [0.0, 0.0, 0.0]])
        labels, _ = classify_noise_candidates(
            xyz, np.zeros(2), 0.1, True, 0.1, 0.05, self.config,
        )
        self.assertEqual(int(labels[0]), UNKNOWN)
        self.assertEqual(int(labels[1]), WAVE_LIKE)

    def test_invalid_stale_and_bad_rss_models_fail_open(self):
        xyz = np.array([[0.0, 0.0, 10.0], [0.2, 0.1, 0.0]])
        for valid, age, rss in ((False, 0.1, 0.1), (True, 3.0, 0.1), (True, 0.1, 0.9)):
            labels, diag = classify_noise_candidates(
                xyz, np.zeros(2), 0.1, valid, age, rss, self.config,
            )
            self.assertTrue(np.all(labels == UNKNOWN))
            self.assertFalse(diag["model_valid"])
            self.assertIn("rss_norm", diag)

    def test_malformed_inputs_return_unknown_with_reason(self):
        labels, diag = classify_noise_candidates(
            np.array([[0.0, 0.0, 1.0]]), np.zeros(2), 0.1,
            True, 0.1, 0.1, self.config,
        )
        self.assertEqual(int(labels[0]), UNKNOWN)
        self.assertTrue(diag["reason"])


class ThresholdCalibrationTests(unittest.TestCase):
    def test_empirical_threshold_meets_requested_clean_upper_tail(self):
        scores = np.linspace(0.0, 1.0, 1000)
        threshold = calibrate_residual_threshold(scores, target_fpr=0.01)
        self.assertGreaterEqual(threshold, 0.98)
        self.assertLessEqual(float(np.mean(scores > threshold)), 0.01)

    def test_invalid_target_and_empty_scores_raise(self):
        with self.assertRaises(ValueError):
            calibrate_residual_threshold([], target_fpr=0.01)
        with self.assertRaises(ValueError):
            calibrate_residual_threshold([0.1, 0.2], target_fpr=1.0)


if __name__ == "__main__":
    unittest.main()
