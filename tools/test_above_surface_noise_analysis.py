#!/usr/bin/env python3
"""Task 6: above-surface noise plan, metrics and dry-run tests."""
import os
import csv
import subprocess
import sys
import tempfile
import unittest
import uuid

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
SCRIPTS = os.path.join(ROOT, "src", "chapter10_tutorials", "scripts")
PLAN = os.path.join(SCRIPTS, "plans", "above_surface_noise_screen.csv")
RUNNER = os.path.join(SCRIPTS, "run_above_surface_noise.sh")
sys.path.insert(0, HERE)

from analyze_above_surface_noise import (  # noqa: E402
    classification_metrics,
    filter_args,
    layer_survival,
    paired_median_delta,
    read_plan,
    read_echo_messages,
    analyze,
    frame_alignment,
    frame_alignment_valid,
    shadow_health,
    valid_model_scores,
    calibrate_clean_threshold,
    trim_messages,
)


class PlanTests(unittest.TestCase):
    def test_screen_plan_has_two_clean_and_twelve_noisy_cells(self):
        rows = read_plan(PLAN)
        self.assertEqual(len(rows), 14)
        clean = [row for row in rows if int(row["noise_per_frame"]) == 0]
        noisy = [row for row in rows if int(row["noise_per_frame"]) > 0]
        self.assertEqual(len(clean), 2)
        self.assertEqual({row["filter_tag"] for row in clean}, {"F0", "F1"})
        self.assertEqual(len(noisy), 12)
        self.assertEqual({int(row["noise_per_frame"]) for row in noisy}, {4, 12, 24})
        self.assertEqual({row["noise_layout"] for row in noisy}, {"isolated", "clustered"})
        self.assertEqual({row["filter_tag"] for row in noisy}, {"F0", "F1"})
        self.assertEqual({float(row["offset_hs"]) for row in noisy}, {0.5})

    def test_optional_rows_are_present_but_disabled_by_default(self):
        rows = read_plan(PLAN, enabled_only=False)
        optional = [row for row in rows if row["enabled"] == "0"]
        self.assertEqual(len(optional), 8)
        self.assertEqual({float(row["offset_hs"]) for row in optional if row["filter_tag"] == "F1"}, {0.25, 1.0})
        self.assertEqual({row["filter_tag"] for row in optional}, {"F1", "F2", "F3"})

    def test_filter_tags_resolve_all_six_filter_switches_explicitly(self):
        f0 = filter_args("F0")
        f1 = filter_args("F1")
        f2 = filter_args("F2")
        f3 = filter_args("F3")
        switches = {"prefilter_enable", "prefilter_mad_enable", "ror_enable",
                    "temporal_enable", "sor_enable", "mcf_enable"}
        self.assertEqual(set(f0), switches)
        self.assertEqual(set(f1), switches)
        self.assertEqual(set(f2), switches)
        self.assertEqual(set(f3), switches)
        self.assertFalse(any(f0.values()))
        self.assertTrue(all(f1.values()))
        self.assertEqual([key for key, value in f2.items() if value], ["temporal_enable"])
        self.assertEqual({key for key, value in f3.items() if value}, {"ror_enable", "sor_enable"})

    def test_runner_dryrun_prints_plan_without_creating_data(self):
        prefix = "above_noise_dryrun_" + uuid.uuid4().hex
        manifest = os.path.join(ROOT, "wave_eval", prefix + "_manifest.csv")
        env = dict(os.environ, DRYRUN="1", RUN_PREFIX=prefix,
                   SHADOW_THRESHOLD_SIGMA="14.5", SHADOW_MAX_MODEL_AGE_SEC="45.0",
                   SHADOW_MIN_WAVE_SUPPORT="1")
        result = subprocess.run(["bash", RUNNER, PLAN], cwd=ROOT, env=env,
                                stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                universal_newlines=True, check=False)
        self.assertEqual(result.returncode, 0, result.stdout)
        self.assertIn("DRYRUN", result.stdout)
        self.assertIn("K=24", result.stdout)
        self.assertIn("noise_enable:=false", result.stdout)
        self.assertIn("noise_shadow_residual_threshold_sigma:=14.5", result.stdout)
        self.assertIn("noise_shadow_max_model_age_sec:=45.0", result.stdout)
        self.assertIn("noise_shadow_min_wave_support:=1", result.stdout)
        self.assertNotIn("zc_probe_centers:=", result.stdout)
        self.assertEqual(result.stdout.count("enabled=1"), 14)
        self.assertIn("prefilter_mad_enable:=false", result.stdout)
        self.assertIn("prefilter_mad_enable:=true", result.stdout)
        with open(RUNNER, encoding="utf-8") as source:
            runner_source = source.read()
        self.assertNotIn("pkill", runner_source)
        self.assertIn("shadow_threshold_sigma", runner_source)
        self.assertFalse(os.path.exists(manifest))


class MetricTests(unittest.TestCase):
    def test_classification_metrics_count_unknown_as_unresolved_not_correct(self):
        truth_noise = np.array([True, True, True, False, False, False])
        labels = np.array([1, 2, 0, 1, 2, 0], dtype=np.uint8)
        metrics = classification_metrics(truth_noise, labels)
        self.assertEqual(metrics["tp"], 1)
        self.assertEqual(metrics["fn"], 2)
        self.assertEqual(metrics["fp"], 1)
        self.assertEqual(metrics["tn"], 1)
        self.assertEqual(metrics["unknown"], 2)
        self.assertAlmostEqual(metrics["recall"], 1.0 / 3.0)
        self.assertAlmostEqual(metrics["fpr"], 1.0 / 3.0)

    def test_layer_survival_handles_zero_dose_without_division(self):
        counts = {"input": 0, "preprocess": 0, "mad": 0, "ror": 0,
                  "temporal": 0, "sor": 0, "mcf": 0}
        self.assertTrue(all(np.isnan(v) for v in layer_survival(0, counts).values()))

    def test_layer_survival_reports_fraction_remaining(self):
        counts = {"input": 12, "preprocess": 11, "mad": 8, "ror": 6,
                  "temporal": 5, "sor": 4, "mcf": 4}
        result = layer_survival(12, counts)
        self.assertAlmostEqual(result["mad"], 8.0 / 12.0)
        self.assertAlmostEqual(result["mcf"], 4.0 / 12.0)

    def test_paired_delta_and_ci_are_seed_paired(self):
        clean = {1: [0.01, 0.02], 2: [0.00, 0.01], 3: [-0.01, 0.0]}
        noisy = {1: [0.03, 0.04], 2: [0.02, 0.03], 3: [0.01, 0.02]}
        result = paired_median_delta(clean, noisy, bootstrap_reps=200, seed=17)
        self.assertAlmostEqual(result["median_delta"], 0.02)
        self.assertLessEqual(result["ci_low"], result["median_delta"])
        self.assertGreaterEqual(result["ci_high"], result["median_delta"])
        self.assertEqual(result["n_pairs"], 3)

    def test_paired_delta_rejects_mismatched_seed_sets(self):
        with self.assertRaises(ValueError):
            paired_median_delta({1: [0.0]}, {2: [0.1]})

    def test_frame_alignment_pairs_by_record_time_and_checks_point_counts(self):
        truth = [(100.005, [100.0, 12.0, 12.0, 12.0]),
                 (100.105, [100.1, 12.0, 12.0, 12.0]),
                 (100.205, [100.2, 12.0, 12.0, 12.0])]
        labels = [(100.010, [100.0, 48.0] + [2.0] * 48),
                  (100.110, [100.1, 48.0] + [2.0] * 48),
                  (100.210, [100.2, 47.0] + [2.0] * 47)]
        result = frame_alignment(truth, labels, noise_count=12)
        self.assertEqual(result["matched_frames"], 3)
        self.assertEqual(result["unmatched_truth_frames"], 0)
        self.assertEqual(result["bad_point_count_frames"], 1)
        self.assertEqual(result["bad_noise_count_frames"], 0)
        self.assertFalse(frame_alignment_valid(result))
        complete = dict(result, bad_point_count_frames=0)
        self.assertTrue(frame_alignment_valid(complete))
        self.assertFalse(frame_alignment_valid(dict(complete, unmatched_truth_frames=1)))

    def test_clean_threshold_uses_calibration_scores_and_checks_disjoint_holdout(self):
        result = calibrate_clean_threshold([0.0, 0.5, 1.0, 2.0, 3.0],
                                           [0.0, 0.5, 1.0, 1.5, 2.0],
                                           target_fpr=0.2)
        self.assertAlmostEqual(result["threshold_sigma"], 3.0)
        self.assertAlmostEqual(result["holdout_fpr"], 0.0)
        self.assertTrue(result["passed"])

    def test_trim_messages_excludes_each_topics_warmup_interval(self):
        messages = [(100.0, [1.0]), (101.0, [2.0]), (102.0, [3.0]), (103.0, [4.0])]
        self.assertEqual(trim_messages(messages, warmup_sec=2.0), messages[2:])
        self.assertEqual(trim_messages(messages, measurement_start=101.5), messages[2:])

    def test_shadow_health_reports_invalid_frame_and_unknown_point_rates(self):
        messages = [
            (100.0, [100.0, 1.0, 0.1, 36.0, 0.0, 0.0, 0.0, 0.0, 0.0]),
            (101.0, [101.0, 0.0, float("nan"), 36.0, 0.0, 36.0, 0.0, float("nan"), float("nan")]),
        ]
        result = shadow_health(messages)
        self.assertEqual(result["frames"], 2)
        self.assertAlmostEqual(result["model_valid_frame_fraction"], 0.5)
        self.assertAlmostEqual(result["unknown_point_rate"], 0.5)
        self.assertEqual(result["invalid_frames"], 1)

    def test_threshold_scores_exclude_invalid_or_stale_model_frames(self):
        scores = [(10.010, [10.0, 2.0, 1.0, 2.0]),
                  (10.110, [10.1, 2.0, 3.0, 4.0])]
        diagnostics = [(10.005, [10.0, 1.0, 0.1, 2.0, 0.0, 0.0, 0.0, 0.0, 0.0]),
                       (10.105, [10.1, 0.0, float("nan"), 2.0, 0.0, 2.0, 0.0,
                                 float("nan"), float("nan")])]
        self.assertEqual(valid_model_scores(scores, diagnostics), [1.0, 2.0])


class AnalyzerFixtureTests(unittest.TestCase):
    def _write_echo(self, path, values):
        with open(path, "w", newline="") as stream:
            writer = csv.writer(stream)
            writer.writerow(["time", "field.data"])
            for stamp, data in values:
                writer.writerow([stamp, repr(data)])

    def test_echo_reader_and_analysis_separate_raw_and_shadow_lse(self):
        with tempfile.TemporaryDirectory() as temp_dir:
            manifest_path = os.path.join(temp_dir, "manifest.csv")
            fields = ["cell", "prefix", "wave_seed", "noise_seed", "hs", "dir_deg",
                      "noise_per_frame", "noise_layout", "offset_hs", "filter_tag",
                      "converge_sec", "measure_sec"]
            runs = [
                ["clean", "clean", "42", "2", "2.0", "45", "0", "-", "0", "F0", "0", "5"],
                ["noisy", "noisy", "42", "2", "2.0", "45", "2", "isolated", "0.5", "F0", "0", "5"],
            ]
            with open(manifest_path, "w", newline="") as stream:
                writer = csv.writer(stream)
                writer.writerow(fields)
                writer.writerows(runs)
            series_fields = ["t_sec", "gen_hs_m", "gen_h13_m", "hs_4sigma_m",
                             "sig_hs_m", "zc_h13_m"]
            for prefix, h4 in (("clean", 2.0), ("noisy", 2.2)):
                with open(os.path.join(temp_dir, prefix + "_series.csv"), "w", newline="") as stream:
                    writer = csv.DictWriter(stream, fieldnames=series_fields)
                    writer.writeheader()
                    writer.writerow({"t_sec": 100, "gen_hs_m": 2.0, "gen_h13_m": 1.0,
                                     "hs_4sigma_m": h4, "sig_hs_m": 2.0, "zc_h13_m": 1.0})
                self._write_echo(os.path.join(temp_dir, prefix + "_noise_shadow_labels.csv"),
                                 [(100, [100, 36] + [0] * 36) if prefix == "clean" else
                                  (100, [100, 38, 1, 1] + [0] * 36)])
                self._write_echo(os.path.join(temp_dir, prefix + "_noise_truth_diag.csv"),
                                 [(100, [100, 0, 0, 0, 0, 0, 0, 0, 0]) if prefix == "clean" else
                                  (100, [100, 2, 2, 2, 1, 1, 1, 0, 0])])
                self._write_echo(os.path.join(temp_dir, prefix + "_probe_grid.csv"),
                                 [(100, [2.0 if prefix == "clean" else 2.2, 5, 5, 3, 9])])
                self._write_echo(os.path.join(temp_dir, prefix + "_lse_spectrum.csv"),
                                 [(100, [45, 0, 1.8, 5, 4, 0.1, 100, 300, 5, 8])])
                self._write_echo(os.path.join(temp_dir, prefix + "_lse_spectrum_shadow.csv"),
                                 [(100, [45, 0, 1.9, 5, 4, 0.1, 100, 300, 5, 8])])
            self.assertEqual(read_echo_messages(os.path.join(temp_dir, "noisy_noise_shadow_labels.csv"))[0][1],
                             [100.0, 38.0, 1.0, 1.0] + [0.0] * 36)
            output_dir = os.path.join(temp_dir, "analysis")
            analyze(temp_dir, manifest_path, output_dir)
            with open(os.path.join(output_dir, "noise_classification.csv"), newline="") as stream:
                classification = list(csv.DictReader(stream))[1]
            self.assertEqual(classification["tp"], "2")
            self.assertEqual(classification["fp"], "0")
            with open(os.path.join(output_dir, "noise_layer_survival.csv"), newline="") as stream:
                layers = {row["layer"]: row for row in csv.DictReader(stream) if row["cell"] == "noisy"}
            self.assertAlmostEqual(float(layers["mcf"]["survival_fraction"]), 0.0)
            with open(os.path.join(output_dir, "lse_quality.csv"), newline="") as stream:
                lse = {(row["cell"], row["path"]): row for row in csv.DictReader(stream)}
            self.assertEqual(lse[("noisy", "raw")]["median_hm0_m"], "1.8")
            self.assertEqual(lse[("noisy", "shadow")]["median_hm0_m"], "1.9")
            with open(os.path.join(output_dir, "paired_height_errors.csv"), newline="") as stream:
                paired = list(csv.DictReader(stream))
            self.assertIn("lse_shadow_hm0", {row["metric"] for row in paired})
            h4_delta = next(row for row in paired if row["metric"] == "time_4sigma")
            self.assertAlmostEqual(float(h4_delta["paired_median_delta_pct"]), 10.0)
            self.assertEqual(h4_delta["n_paired_seeds"], "1")
            self.assertEqual(h4_delta["status"], "screening_single_seed")

    def test_echo_reader_parses_flattened_ros_array_columns(self):
        with tempfile.TemporaryDirectory() as temp_dir:
            path = os.path.join(temp_dir, "labels.csv")
            with open(path, "w", newline="") as stream:
                writer = csv.writer(stream)
                writer.writerow(["%time", "field.layout.data_offset"] +
                                ["field.data{}".format(index) for index in range(5)])
                writer.writerow([1794045440678360939, 0, 1794045440.0, 3.0, 1.0, 0.0, 2.0])
            messages = read_echo_messages(path)
            self.assertEqual(len(messages), 1)
            self.assertEqual(messages[0][1], [1794045440.0, 3.0, 1.0, 0.0, 2.0])
            self.assertAlmostEqual(messages[0][0], 1794045440.6783609, places=5)

    def test_echo_reader_skips_unquoted_multiarray_label_columns(self):
        with tempfile.TemporaryDirectory() as temp_dir:
            path = os.path.join(temp_dir, "spectrum.csv")
            with open(path, "w", newline="") as stream:
                writer = csv.writer(stream)
                writer.writerow(["%time", "field.layout.dim0.label", "field.layout.dim0.size",
                                 "field.layout.dim0.stride", "field.layout.data_offset"] +
                                ["field.data{}".format(index) for index in range(5)])
                writer.writerow([1794045440678360939, "Hm0_m", "Tp_spec_s", "Tm_zc_s",
                                 "n_probes_used", "n_probes_total", 5, 5, 0,
                                 2.25, 8.0, 7.0, 9.0, 9.0])
            messages = read_echo_messages(path)
            self.assertEqual(messages[0][1], [2.25, 8.0, 7.0, 9.0, 9.0])


if __name__ == "__main__":
    unittest.main()
