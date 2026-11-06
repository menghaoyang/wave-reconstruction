#!/usr/bin/env python3
"""R5.11：生成端区域调度纯函数单测（无 ROS 依赖）。"""
import os
import sys
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "src", "chapter10_tutorials", "src"))

from wave_domain_schedule import points_for_length, resolve_domain_segment  # noqa: E402


class DomainScheduleTests(unittest.TestCase):
    def test_empty_schedule_keeps_first_length(self):
        self.assertEqual(resolve_domain_segment(0.0, [], 600.0), (0.0, 0))

    def test_segment_boundary_belongs_to_next_segment(self):
        self.assertEqual(resolve_domain_segment(599.9, [2.0, 4.0], 600.0), (2.0, 0))
        self.assertEqual(resolve_domain_segment(600.0, [2.0, 4.0], 600.0), (4.0, 1))

    def test_clamps_at_last_segment(self):
        self.assertEqual(resolve_domain_segment(99999.0, [2.0, 4.0], 600.0), (4.0, 1))

    def test_non_positive_duration_is_treated_as_single_segment(self):
        self.assertEqual(resolve_domain_segment(500.0, [6.0], 0.0), (6.0, 0))

    def test_points_scale_with_area(self):
        self.assertEqual(points_for_length(2.0, 1.0), 4)
        self.assertEqual(points_for_length(10.0, 1.0), 100)

    def test_points_never_below_one(self):
        self.assertEqual(points_for_length(0.0, 1.0), 1)


if __name__ == "__main__":
    unittest.main()
