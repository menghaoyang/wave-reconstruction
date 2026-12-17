#!/usr/bin/env python3
"""R5.11：重建端用固定栅格接管探针集合的接线单测。"""
import os
import sys
import unittest

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "src", "chapter10_tutorials", "src"))

from wave_grid_boxes import BoxSeriesStore  # noqa: E402
from wave_reconstruction_method_zc import resolve_grid_probe_sets  # noqa: E402


class GridWiringTests(unittest.TestCase):
    def test_centers_and_series_come_from_store(self):
        st = BoxSeriesStore()
        st.append_frame(1.0, np.array([0.0, 4.0]), np.array([0.0, 0.0]),
                        np.array([1.0, 2.0]))
        centers, series, degraded, _keys = resolve_grid_probe_sets(
            st, [(0.0, 0.0), (4.0, 0.0)])
        self.assertEqual(centers.shape, (2, 2))
        self.assertEqual(len(series), 2)
        self.assertFalse(degraded)

    def test_legacy_centers_are_ignored_when_store_present(self):
        st = BoxSeriesStore()
        st.append_frame(1.0, np.array([0.0]), np.array([0.0]), np.array([1.0]))
        centers, _, _, _ = resolve_grid_probe_sets(st, [(99.0, 99.0)])
        np.testing.assert_allclose(centers, [[0.0, 0.0]])

    def test_empty_store_returns_empty_sets_not_nan(self):
        st = BoxSeriesStore()
        centers, series, degraded, _keys = resolve_grid_probe_sets(st, [(0.0, 0.0)])
        self.assertEqual(centers.shape[0], 0)
        self.assertEqual(series, [])
        self.assertFalse(degraded)


if __name__ == "__main__":
    unittest.main()
