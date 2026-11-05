#!/usr/bin/env python3
import math
import unittest

from analyze_round5_7_spatial_ablation import confidence_interval_95, t_critical_95


class StudentTCriticalTests(unittest.TestCase):
    def test_df7_critical_matches_two_sided_95_percent_value(self):
        self.assertAlmostEqual(t_critical_95(7), 2.364624251, places=8)

    def test_df1_critical_preserves_existing_two_seed_interval(self):
        self.assertAlmostEqual(t_critical_95(1), 12.706204736, places=8)

    def test_eight_seed_interval_uses_df7(self):
        values = [-3.35, -3.0, -3.4, -3.2, -3.5, -3.1, -4.61, -3.78]
        mean, low, high = confidence_interval_95(values)
        self.assertAlmostEqual(mean, sum(values) / len(values))
        self.assertTrue(math.isfinite(low))
        self.assertTrue(math.isfinite(high))
        self.assertLess(low, mean)
        self.assertGreater(high, mean)


if __name__ == "__main__":
    unittest.main()
