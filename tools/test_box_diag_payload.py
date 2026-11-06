#!/usr/bin/env python3
"""R5.11：逐盒诊断载荷构造单测（无 ROS 依赖）。"""
import os
import sys
import unittest

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "src", "chapter10_tutorials", "src"))

from wave_grid_boxes import (  # noqa: E402
    BoxSeriesStore,
    build_box_diag_payload,
    build_box_summary,
)


class BoxDiagPayloadTests(unittest.TestCase):
    def test_payload_has_five_values_per_box(self):
        st = BoxSeriesStore()
        st.append_frame(1.0, np.array([0.0, 4.0]), np.array([0.0, 0.0]),
                        np.array([1.0, 2.0]))
        p = build_box_diag_payload(st)
        self.assertEqual(len(p), 10)
        self.assertEqual(p[0:2], [0.0, 0.0])

    def test_payload_empty_when_no_box(self):
        self.assertEqual(build_box_diag_payload(BoxSeriesStore()), [])

    def test_summary_counts_dropped(self):
        st = BoxSeriesStore(p_max=0.5)
        for k in range(10):
            xs = np.array([0.0]) if k < 2 else np.array([9.0])
            st.append_frame(float(k), xs, np.zeros_like(xs), np.array([1.0]))
        keys, degraded = st.fusion_set()
        s = build_box_summary(st, keys, degraded, p_max=0.5)
        self.assertEqual(s[0], 2)   # 两个盒都存在过样本
        self.assertEqual(s[1], 1)   # 只有 (5,0) 空帧率 0 被保留
        self.assertEqual(s[2], 1)   # (0,0) 空帧率 0.8 被剔除
        self.assertEqual(s[4], 0.0)  # 未触发单盒退化

    def test_payload_reports_empty_ratio_column(self):
        st = BoxSeriesStore(p_max=0.5)
        st.append_frame(1.0, np.array([0.0]), np.array([0.0]), np.array([1.0]))
        for k in range(3):
            st.append_frame(2.0 + k, np.array([9.0]), np.array([9.0]), np.array([1.0]))
        p = build_box_diag_payload(st)
        row = p[0:5]
        self.assertEqual(row[0], 0.0)
        self.assertEqual(row[1], 0.0)
        self.assertEqual(row[2], 1.0)
        self.assertAlmostEqual(row[3], 0.75, places=6)


if __name__ == "__main__":
    unittest.main()
