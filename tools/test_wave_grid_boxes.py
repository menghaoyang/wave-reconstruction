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


class EmptyRatioTests(unittest.TestCase):
    def test_ratio_uses_per_box_frame_count(self):
        st = BoxSeriesStore(p_max=0.5)
        st.append_frame(1.0, np.array([0.0]), np.array([0.0]), np.array([1.0]))
        for k in range(9):                      # 之后 9 帧该盒为空
            st.append_frame(2.0 + k, np.array([9.0]), np.array([9.0]), np.array([1.0]))
        self.assertAlmostEqual(st.empty_ratio((0, 0)), 0.9, places=6)

    def test_new_box_ratio_is_not_diluted_by_history(self):
        st = BoxSeriesStore(p_max=0.5)
        for k in range(10):
            st.append_frame(float(k), np.array([0.0]), np.array([0.0]), np.array([1.0]))
        st.append_frame(10.0, np.array([4.0]), np.array([4.0]), np.array([2.0]))
        self.assertEqual(st.empty_ratio((2, 2)), 0.0)

    def test_ratio_stays_zero_after_window_prune(self):
        # 序列按 keep_sec 截断后分母必须同步截断，否则长跑后 empty_ratio
        # 会随时间单调爬升（R5.11 P0 实测 0.55~0.72 的假象即由此而来）。
        st = BoxSeriesStore(keep_sec=10.0, gap_sec=1000.0)
        for k in range(100):
            t = float(k)
            st.append_frame(t, np.array([0.0]), np.array([0.0]), np.array([1.0]))
            st.prune(t)
        self.assertAlmostEqual(st.empty_ratio((0, 0)), 0.0, places=6)

    def test_ratio_counts_only_empties_inside_window(self):
        # 隔帧命中：窗口内命中/空帧各占一半，长跑历史不得灌水。
        st = BoxSeriesStore(keep_sec=10.0, gap_sec=1000.0)
        for k in range(100):
            t = float(k)
            xs = np.array([0.0]) if k % 2 == 0 else np.array([9.0])
            st.append_frame(t, xs, np.zeros_like(xs), np.array([1.0]))
            st.prune(t)
        self.assertAlmostEqual(st.empty_ratio((0, 0)), 0.5, places=2)


class FusionSetTests(unittest.TestCase):
    def test_drops_box_above_threshold(self):
        st = BoxSeriesStore(p_max=0.5)
        for k in range(10):
            xs = np.array([0.0]) if k < 2 else np.array([9.0])
            st.append_frame(float(k), xs, np.zeros_like(xs), np.array([1.0]))
        keys, degraded = st.fusion_set()
        self.assertNotIn((0, 0), keys)
        self.assertFalse(degraded)

    def test_empty_fusion_set_degrades_to_best_single_box(self):
        # p_max=0 时任何有缺帧的盒都会被剔；只剩一个带缺帧的盒时融合集为空，
        # 必须退化为它自己并置 degraded，而不是抛异常或返回空。
        st = BoxSeriesStore(p_max=0.0)
        for k, xs in enumerate([0.0, 9.0, 0.0, 0.0]):
            arr = np.array([xs])
            st.append_frame(float(k), arr, np.zeros_like(arr), np.array([1.0]))
        keys, degraded = st.fusion_set()
        self.assertEqual(keys, [(0, 0)])
        self.assertTrue(degraded)


class GapRuleTests(unittest.TestCase):
    def test_silence_longer_than_gap_clears_old_samples(self):
        st = BoxSeriesStore(gap_sec=30.0)
        st.append_frame(0.0, np.array([0.0]), np.array([0.0]), np.array([1.0]))
        st.append_frame(45.0, np.array([0.0]), np.array([0.0]), np.array([2.0]))
        self.assertEqual(st.series((0, 0)), [(45.0, 2.0)])


class PruneTests(unittest.TestCase):
    def test_drops_samples_older_than_window(self):
        # gap_sec 放大，确保本测试只检验窗口裁剪、不被间隙规则"顺带"满足
        st = BoxSeriesStore(keep_sec=300.0, gap_sec=1000.0)
        st.append_frame(0.0, np.array([0.0]), np.array([0.0]), np.array([1.0]))
        st.append_frame(400.0, np.array([0.0]), np.array([0.0]), np.array([2.0]))
        st.prune(400.0)
        self.assertEqual(st.series((0, 0)), [(400.0, 2.0)])


if __name__ == "__main__":
    unittest.main()
