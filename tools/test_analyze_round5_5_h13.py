import contextlib
import io
import os
import tempfile
import unittest

import analyze_round5_5_h13 as analyzer
from analyze_round5_5_h13 import confidence_interval_95, passes_tolerance, stable_pass
from analyze_round5_4_zc_framerate import window_h13_truth


class ConfidenceIntervalTests(unittest.TestCase):
    def test_five_seed_confidence_interval_uses_t_distribution(self):
        mean, low, high = confidence_interval_95([-2.0, 0.0, 1.0, 1.0, 0.0])
        self.assertAlmostEqual(mean, 0.0)
        self.assertAlmostEqual(low, -1.5205, places=3)
        self.assertAlmostEqual(high, 1.5205, places=3)

    def test_pass_requires_entire_confidence_interval_inside_tolerance(self):
        self.assertTrue(passes_tolerance(-2.0, 3.0, 5.0))
        self.assertFalse(passes_tolerance(-6.0, -2.0, 5.0))
        self.assertFalse(passes_tolerance(2.0, 5.1, 5.0))

    def test_stable_pass_requires_at_least_two_seeds(self):
        self.assertFalse(stable_pass([0.1]))
        self.assertTrue(stable_pass([0.1, 0.2]))
        self.assertFalse(stable_pass([6.0, 6.1]))

    def test_time_aligned_truth_recovers_regular_wave_height(self):
        value = window_h13_truth([(0.5, 100.0, 10.0, 0.0, 0.2)], 1000.0)
        self.assertAlmostEqual(value, 1.0, places=3)

    def test_analyzer_supports_h05_cell_name(self):
        old_root = analyzer.ROOT
        with tempfile.TemporaryDirectory() as root:
            analyzer.ROOT = root
            stem = os.path.join(root, "demo_s42_h05_f5")
            with open(stem + "_series.csv", "w") as handle:
                handle.write("t_sec,zc_h13_m\n1000,0.5\n1005,0.5\n")
            for suffix, values in (
                ("_gen_components.csv", [0.25, 100.0, 10.0, 0.0, 0.0]),
                ("_grid_stats.csv", [1.0] * 6),
            ):
                with open(stem + suffix, "w") as handle:
                    fields = ",".join(f"field.data{i}" for i in range(len(values)))
                    handle.write("%time," + fields + "\n")
                    handle.write("labels\n")
                    for timestamp in (1_000_000_000_000, 1_005_000_000_000):
                        handle.write(str(timestamp) + "," + ",".join(map(str, values)) + "\n")
            with open(stem + "_zc_probe.csv", "w") as handle:
                handle.write("t_sec,probe_x_m,probe_y_m\n1000,0,0\n1005,0,0\n")
            try:
                with contextlib.redirect_stdout(io.StringIO()):
                    rows = analyzer.analyze("demo", lo=0.0, hi=20.0)
            finally:
                analyzer.ROOT = old_root
        self.assertEqual(len(rows), 1)
        self.assertEqual(rows[0][0], "h05")

    def test_analyzer_pairs_series_with_component_truth_and_probe_csv(self):
        old_root = analyzer.ROOT
        with tempfile.TemporaryDirectory() as root:
            analyzer.ROOT = root
            stem = os.path.join(root, "demo_s42_h40_f5")
            with open(stem + "_series.csv", "w") as handle:
                handle.write("t_sec,zc_h13_m\n1000,4.0\n1005,4.0\n")
            for suffix, width, values in (
                ("_gen_components.csv", 5, [2.0, 100.0, 10.0, 0.0, 0.0]),
                ("_grid_stats.csv", 6, [1.0] * 6),
            ):
                with open(stem + suffix, "w") as handle:
                    fields = ",".join(f"field.data{i}" for i in range(width))
                    handle.write("%time," + fields + "\n")
                    handle.write("labels\n")
                    for timestamp in (1_000_000_000_000, 1_005_000_000_000):
                        handle.write(str(timestamp) + "," + ",".join(map(str, values)) + "\n")
            with open(stem + "_zc_probe.csv", "w") as handle:
                handle.write("t_sec,probe_x_m,probe_y_m\n1000,0,0\n1005,0,0\n")
            output = io.StringIO()
            try:
                with contextlib.redirect_stdout(output):
                    rows = analyzer.analyze("demo", lo=0.0, hi=20.0)
            finally:
                analyzer.ROOT = old_root
        self.assertEqual(len(rows), 1)
        self.assertAlmostEqual(rows[0][6], 0.0, places=2)
        self.assertIn("0.00", output.getvalue())


if __name__ == "__main__":
    unittest.main()