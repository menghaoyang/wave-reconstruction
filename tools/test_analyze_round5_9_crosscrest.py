#!/usr/bin/env python3
"""R5.9 Task8：B9 分析器的纯函数单测。"""
import math
import unittest

from analyze_round5_9_crosscrest import ci95, crest_of, parse_prefix


class ParsePrefixTests(unittest.TestCase):
    def test_parses_long_and_short_tags(self):
        self.assertEqual(
            parse_prefix("/x/r59b9_20261105_213217_s51_h40L_f5_BASE3_series.csv"),
            (51, "h40L", 5, "BASE3"))
        self.assertEqual(
            parse_prefix("/x/r59b9_20261105_213217_s54_h05S_f5_BASE3_series.csv"),
            (54, "h05S", 5, "BASE3"))

    def test_rejects_unknown_names(self):
        self.assertIsNone(parse_prefix("/x/something_else.csv"))

    def test_crest_suffix(self):
        self.assertEqual(crest_of("h40S"), "short")
        self.assertEqual(crest_of("h40L"), "long")


class ConfidenceIntervalTests(unittest.TestCase):
    def test_five_seeds_uses_df4(self):
        vals = [-3.0, -4.0, -3.5, -2.5, -3.2]
        mean, lo, hi, n = ci95(vals)
        self.assertEqual(n, 5)
        self.assertAlmostEqual(mean, sum(vals) / 5.0)
        half = 2.776445105 * (sum((v - mean) ** 2 for v in vals) / 4) ** 0.5 / math.sqrt(5)
        self.assertAlmostEqual(hi - mean, half, places=5)

    def test_single_seed_reports_point_estimate_only(self):
        mean, lo, hi, n = ci95([3.0])
        self.assertEqual(n, 1)
        self.assertAlmostEqual(mean, 3.0)
        self.assertTrue(math.isnan(lo) and math.isnan(hi))

    def test_ignores_nan(self):
        mean, _, _, n = ci95([1.0, float("nan"), 3.0])
        self.assertEqual(n, 2)
        self.assertAlmostEqual(mean, 2.0)


if __name__ == "__main__":
    unittest.main()
