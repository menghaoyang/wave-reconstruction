#!/usr/bin/env python3
"""R5.11：固定 2 m 栅格与入盒单测（无 ROS 依赖）。"""
import os
import sys
import unittest

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "src", "chapter10_tutorials", "src"))

from wave_grid_boxes import BoxSeriesStore, box_index_of  # noqa: E402


class BoxIndexTests(unittest.TestCase):
    def test_rounds_to_nearest_even_meter(self):
        self.assertEqual(box_index_of(0.9, -0.9), (0, 0))
        self.assertEqual(box_index_of(1.1, 1.1), (1, 1))
        self.assertEqual(box_index_of(-1.1, -1.1), (-1, -1))

    def test_boundary_points_go_to_distinct_boxes(self):
        self.assertNotEqual(box_index_of(1.0, 0.0), box_index_of(-1.0, 0.0))


class AppendFrameTests(unittest.TestCase):
    def test_single_box_frame_creates_one_sample(self):
        st = BoxSeriesStore()
        n = st.append_frame(10.0, np.array([0.0]), np.array([0.0]), np.array([1.5]))
        self.assertEqual(n, 1)
        self.assertEqual(st.keys(), [(0, 0)])
        self.assertEqual(st.series((0, 0)), [(10.0, 1.5)])

    def test_box_value_is_median_of_points_in_box(self):
        st = BoxSeriesStore()
        st.append_frame(1.0, np.array([0.0, 0.5, -0.5]), np.array([0.0, 0.0, 0.0]),
                        np.array([1.0, 5.0, 2.0]))
        self.assertEqual(st.series((0, 0)), [(1.0, 2.0)])

    def test_one_point_is_enough(self):
        st = BoxSeriesStore()
        st.append_frame(1.0, np.array([0.2]), np.array([0.2]), np.array([-3.0]))
        self.assertEqual(st.series((0, 0)), [(1.0, -3.0)])

    def test_points_far_apart_land_in_different_boxes(self):
        st = BoxSeriesStore()
        n = st.append_frame(1.0, np.array([0.0, 4.0]), np.array([0.0, 4.0]),
                            np.array([1.0, 2.0]))
        self.assertEqual(n, 2)
        self.assertEqual(st.keys(), [(0, 0), (2, 2)])

    def test_centers_are_even_meters(self):
        st = BoxSeriesStore()
        st.append_frame(1.0, np.array([0.0, 4.0]), np.array([0.0, -4.0]),
                        np.array([1.0, 2.0]))
        c = st.centers([(0, 0), (2, -2)])
        np.testing.assert_allclose(c, [[0.0, 0.0], [4.0, -4.0]])


if __name__ == "__main__":
    unittest.main()
