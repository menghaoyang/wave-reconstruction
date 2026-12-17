#!/usr/bin/env python3
"""Task 5: shadow buffer selection and reconstruction wiring tests."""
import os
import sys
import unittest

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, ".."))
SRC = os.path.join(ROOT, "src", "chapter10_tutorials", "src")
sys.path.insert(0, SRC)

from wave_noise_shadow import (  # noqa: E402
    NOISE_CANDIDATE,
    UNKNOWN,
    WAVE_LIKE,
    select_shadow_points,
)
from wave_lse_buffer import LseFrameBuffer  # noqa: E402

NODE = os.path.join(SRC, "wave_reconstruction.py")


class ShadowBufferSelectionTests(unittest.TestCase):
    def test_keeps_wave_like_and_unknown_rows_with_source_indices(self):
        xyz = np.array([[0, 0, 0], [1, 0, 2], [2, 0, 0.5], [3, 0, 3]], dtype=float)
        labels = np.array([WAVE_LIKE, NOISE_CANDIDATE, UNKNOWN, NOISE_CANDIDATE], dtype=np.uint8)
        kept, indices = select_shadow_points(xyz, labels)
        np.testing.assert_array_equal(indices, [0, 2])
        np.testing.assert_array_equal(kept, xyz[indices])

    def test_rejects_mismatched_labels(self):
        with self.assertRaises(ValueError):
            select_shadow_points(np.zeros((3, 3)), np.zeros((2,), dtype=np.uint8))

    def test_raw_and_shadow_buffers_are_separate(self):
        raw = LseFrameBuffer(keep_sec=10.0, max_rows=100, decim_sec=0.0)
        shadow = LseFrameBuffer(keep_sec=10.0, max_rows=100, decim_sec=0.0)
        xyz = np.array([[0, 0, 0], [1, 0, 2], [2, 0, 0.5]], dtype=float)
        labels = np.array([WAVE_LIKE, NOISE_CANDIDATE, UNKNOWN], dtype=np.uint8)
        shadow_xyz, _ = select_shadow_points(xyz, labels)
        raw.append(1.0, xyz)
        shadow.append(1.0, shadow_xyz)
        self.assertEqual(raw.snapshot().shape[0], 3)
        self.assertEqual(shadow.snapshot().shape[0], 2)


class ReconstructionShadowWiringTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        with open(NODE, encoding="utf-8") as fh:
            cls.source = fh.read()
        with open(os.path.join(ROOT, "src", "chapter10_tutorials", "launch", "wave_reconstruction.launch"), encoding="utf-8") as fh:
            cls.rec_launch = fh.read()
        with open(os.path.join(ROOT, "src", "chapter10_tutorials", "launch", "wave_udp_eval.launch"), encoding="utf-8") as fh:
            cls.eval_launch = fh.read()

    def test_shadow_is_opt_in_and_does_not_replace_raw_lse_input(self):
        self.assertIn('~noise_shadow_enable", False', self.source)
        # 原始 LSE 输入必须仍用摆平后的点云整帧写入（阴影路径不得替换它）
        self.assertIn("self._lse_buf.append(_t_lse, _lse_pts)", self.source)
        self.assertIn("self._score_noise_shadow_frame", self.source)
        self.assertIn("self._noise_shadow_buf.append(float(stamp_sec), shadow_points)", self.source)

    def test_raw_and_shadow_outputs_use_distinct_paths(self):
        self.assertIn('"/wave/lse_spectrum_shadow"', self.source)
        self.assertIn("estimate_lse_spectrum(", self.source)
        self.assertIn("self.pub_lse_spectrum_shadow", self.source)
        self.assertIn("classify_noise_candidates(", self.source)
        self.assertRegex(self.source, r"with self\._noise_shadow_buffer_lock:\s*\n\s*self\._noise_shadow_buf\.append")
        self.assertRegex(self.source, r"with self\._noise_shadow_buffer_lock:\s*\n\s*shadow_snap\s*=")

    def test_callback_uses_previous_model_and_publishes_frame_labels(self):
        self.assertIn("window_end_sec", self.source)
        self.assertIn("self._noise_candidate_model", self.source)
        self.assertIn('"/wave/noise_shadow_labels"', self.source)
        self.assertIn('"/wave/noise_shadow_diag"', self.source)
        self.assertIn('"/wave/noise_shadow_scores"', self.source)
        self.assertIn("sigma_residual", self.source)

    def test_shadow_configuration_is_forwarded_by_both_launch_files(self):
        names = (
            "noise_shadow_enable", "noise_shadow_residual_threshold_sigma",
            "noise_shadow_uncertainty_floor_m", "noise_shadow_support_radius_m",
            "noise_shadow_min_wave_support", "noise_shadow_cluster_radius_m",
            "noise_shadow_cluster_min_size", "noise_shadow_max_model_age_sec",
            "noise_shadow_max_rss_norm",
        )
        for name in names:
            with self.subTest(name=name):
                self.assertIn(f'name="{name}"', self.rec_launch)
                self.assertIn(f'name="{name}"', self.eval_launch)


if __name__ == "__main__":
    unittest.main()
