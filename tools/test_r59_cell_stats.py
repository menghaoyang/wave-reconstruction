#!/usr/bin/env python3
"""R5.9：r59_cell_stats 的纯函数单测。"""
import math
import os
import tempfile
import unittest

from r59_cell_stats import classify, parse_layer_log, percentile, row_count


class RowCountTests(unittest.TestCase):
    def test_subtracts_two_header_lines(self):
        with tempfile.NamedTemporaryFile("w", suffix=".csv", delete=False) as fh:
            fh.write("%time,field.data0\n")
            fh.write("header,header\n")
            for i in range(5):
                fh.write(f"{i},{i}\n")
            path = fh.name
        try:
            self.assertEqual(row_count(path), 5)
        finally:
            os.unlink(path)

    def test_missing_file_is_zero(self):
        self.assertEqual(row_count("/tmp/definitely-not-here-r59.csv"), 0)


class PercentileTests(unittest.TestCase):
    def test_median_and_p95(self):
        vals = [float(i) for i in range(1, 11)]
        self.assertAlmostEqual(percentile(vals, 50), 5.5)
        self.assertAlmostEqual(percentile(vals, 95), 9.55)

    def test_ignores_nan_and_empty(self):
        self.assertAlmostEqual(percentile([1.0, float("nan"), 3.0], 50), 2.0)
        self.assertTrue(math.isnan(percentile([], 50)))


class ClassifyTests(unittest.TestCase):
    def test_slow_wins_over_loss(self):
        self.assertEqual(classify(30.0, 20.0, 1000, 500, 0, 30), "SLOW")

    def test_loss_when_analyzed_frames_drop(self):
        self.assertEqual(classify(5.0, 20.0, 1000, 900, 30, 30), "LOSS")

    def test_lse_thin(self):
        self.assertEqual(classify(5.0, 20.0, 1000, 1000, 5, 30), "LSE_THIN")

    def test_ok(self):
        self.assertEqual(classify(5.0, 20.0, 1000, 995, 30, 30), "OK")


class LayerLogTests(unittest.TestCase):
    def test_parses_last_layer_line_and_max_lost(self):
        with tempfile.NamedTemporaryFile("w", suffix=".log", delete=False) as fh:
            fh.write("[LAYER] L1_msg:n=200 | L5_fft:n=195\n")
            fh.write("[FIDTRACE] inflight_lost=5 deq=196\n")
            fh.write("[LAYER] L1_msg:n=400 | L5_fft:n=386\n")
            fh.write("[FIDTRACE] inflight_lost=14 deq=387\n")
            path = fh.name
        try:
            l1, l5, lost = parse_layer_log(path)
        finally:
            os.unlink(path)
        self.assertEqual((l1, l5, lost), (400, 386, 14))

    def test_missing_log_is_zero(self):
        self.assertEqual(parse_layer_log("/tmp/nope-r59.log"), (0, 0, 0))


if __name__ == "__main__":
    unittest.main()
