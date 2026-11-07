#!/usr/bin/env python3
"""Summarize above-surface noise runs recorded by run_above_surface_noise.sh."""
import argparse
import ast
import csv
import math
import os
import re
import statistics
import sys

import numpy as np

FILTER_SWITCHES = (
    "prefilter_enable", "prefilter_mad_enable", "ror_enable",
    "temporal_enable", "sor_enable", "mcf_enable",
)
FILTERS = {
    "F0": dict.fromkeys(FILTER_SWITCHES, False),
    "F1": dict.fromkeys(FILTER_SWITCHES, True),
    "F2": {key: key == "temporal_enable" for key in FILTER_SWITCHES},
    "F3": {key: key in ("ror_enable", "sor_enable") for key in FILTER_SWITCHES},
}
LAYERS = ("input", "preprocess", "mad", "ror", "temporal", "sor", "mcf")
HEIGHT_FIELDS = {
    "time_4sigma": ("hs_4sigma_m", "gen_hs_m"),
    "time_sig": ("sig_hs_m", "gen_hs_m"),
    "zero_crossing_h13": ("zc_h13_m", "gen_h13_m"),
}


def read_plan(path, enabled_only=True):
    with open(path, newline="") as stream:
        rows = list(csv.DictReader(stream))
    required = {"cell", "enabled", "wave_seed", "noise_seed", "hs", "dir_deg",
                "noise_per_frame", "noise_layout", "offset_hs", "filter_tag"}
    if not rows or not required.issubset(rows[0]):
        raise ValueError("plan is empty or missing required columns")
    if enabled_only:
        rows = [row for row in rows if row["enabled"].strip() == "1"]
    return rows


def filter_args(tag):
    if tag not in FILTERS:
        raise ValueError("unknown filter tag: {}".format(tag))
    return dict(FILTERS[tag])


def classification_metrics(truth_noise, labels):
    truth_noise = np.asarray(truth_noise, dtype=bool)
    labels = np.asarray(labels, dtype=np.uint8)
    if truth_noise.shape != labels.shape:
        raise ValueError("truth and label lengths differ")
    predicted_noise = labels == 1
    unknown = labels == 2
    tp = int(np.count_nonzero(truth_noise & predicted_noise))
    fn = int(np.count_nonzero(truth_noise & ~predicted_noise))
    fp = int(np.count_nonzero(~truth_noise & predicted_noise))
    tn = int(np.count_nonzero(~truth_noise & (labels == 0)))
    positive_count = int(np.count_nonzero(truth_noise))
    true_count = int(np.count_nonzero(~truth_noise))
    return {
        "tp": tp, "fn": fn, "fp": fp, "tn": tn,
        "unknown": int(np.count_nonzero(unknown)),
        "recall": tp / positive_count if positive_count else float("nan"),
        "fpr": fp / true_count if true_count else float("nan"),
    }


def calibrate_clean_threshold(calibration_scores, holdout_scores, target_fpr=0.01):
    calibration = np.asarray(calibration_scores, dtype=float)
    holdout = np.asarray(holdout_scores, dtype=float)
    calibration = calibration[np.isfinite(calibration)]
    holdout = holdout[np.isfinite(holdout)]
    if calibration.size == 0 or holdout.size == 0:
        raise ValueError("calibration and holdout scores must both contain finite values")
    if not 0.0 < float(target_fpr) < 1.0:
        raise ValueError("target_fpr must be between 0 and 1")
    threshold = float(np.quantile(calibration, 1.0 - target_fpr, interpolation="higher"))
    measured_fpr = float(np.count_nonzero(holdout >= threshold)) / float(holdout.size)
    return {
        "threshold_sigma": threshold,
        "target_fpr": float(target_fpr),
        "holdout_fpr": measured_fpr,
        "calibration_points": int(calibration.size),
        "holdout_points": int(holdout.size),
        "passed": measured_fpr <= float(target_fpr),
    }


def layer_survival(noise_count, counts):
    if int(noise_count) <= 0:
        return {key: float("nan") for key in LAYERS}
    return {key: float(counts.get(key, float("nan"))) / float(noise_count) for key in LAYERS}


def paired_median_delta(clean, noisy, bootstrap_reps=2000, seed=0):
    clean_seeds, noisy_seeds = set(clean), set(noisy)
    if not clean_seeds or clean_seeds != noisy_seeds:
        raise ValueError("clean and noisy runs must have the same non-empty seed set")
    seed_deltas = []
    for wave_seed in sorted(clean_seeds):
        if not clean[wave_seed] or not noisy[wave_seed]:
            raise ValueError("each paired seed must contain observations")
        seed_deltas.append(float(np.median(noisy[wave_seed]) - np.median(clean[wave_seed])))
    if bootstrap_reps < 1:
        raise ValueError("bootstrap_reps must be positive")
    rng = np.random.RandomState(seed)
    samples = np.asarray(seed_deltas, dtype=float)
    boot = np.median(rng.choice(samples, size=(bootstrap_reps, samples.size), replace=True), axis=1)
    return {
        "median_delta": float(np.median(samples)),
        "ci_low": float(np.percentile(boot, 2.5)),
        "ci_high": float(np.percentile(boot, 97.5)),
        "n_pairs": int(samples.size),
    }


def _flatten_numeric(value):
    if isinstance(value, (list, tuple)):
        result = []
        for item in value:
            result.extend(_flatten_numeric(item))
        return result
    if isinstance(value, (int, float)):
        return [float(value)]
    return []


def read_echo_messages(path):
    """Read rostopic echo -p rows as (message/record seconds, Float32MultiArray.data)."""
    messages = []
    if not os.path.isfile(path):
        return messages
    with open(path, newline="") as stream:
        reader = csv.reader(stream)
        header = next(reader, [])
        data_indices = [i for i, name in enumerate(header)
                if re.search(r"(?:^|\.)data\d*$", name.strip())]
        for row in reader:
            if not row:
                continue
            try:
                stamp = float(row[0])
            except (ValueError, IndexError):
                continue
            if stamp > 1e12:
                stamp *= 1e-9
            if data_indices and len(row) > len(header):
                candidates = row[-len(data_indices):]
            else:
                candidates = [row[i] for i in data_indices if i < len(row)]
            if not candidates and len(row) > 1:
                candidates = [row[-1]]
            values = []
            if data_indices and len(candidates) == len(data_indices):
                try:
                    values = [float(candidate) for candidate in candidates]
                except ValueError:
                    values = []
            for candidate in candidates if not values else ():
                match = re.search(r"\[[^\]]*\]", candidate)
                if match:
                    try:
                        values = _flatten_numeric(ast.literal_eval(match.group(0)))
                        break
                    except (ValueError, SyntaxError):
                        pass
            if not values:
                # Some ROS CSV versions flatten arrays into adjacent columns.
                for candidate in reversed(candidates):
                    parsed = []
                    for token in candidate.split(","):
                        try:
                            parsed.append(float(token.strip()))
                        except ValueError:
                            continue
                    if parsed:
                        values = parsed
                        break
            if values:
                messages.append((stamp, values))
    return messages


def frame_alignment(truth_messages, label_messages, noise_count, base_points=36,
                    tolerance_sec=0.05):
    unused = set(range(len(truth_messages)))
    matched = 0
    unmatched_labels = 0
    bad_points = 0
    bad_noise_counts = 0
    point_counts = []
    for label_stamp, label_values in label_messages:
        if len(label_values) < 2:
            unmatched_labels += 1
            continue
        point_count = int(label_values[1])
        labels = label_values[2:2 + point_count]
        point_counts.append(point_count)
        if point_count != base_points + int(noise_count) or len(labels) != point_count:
            bad_points += 1
        candidates = [(abs(truth_messages[index][0] - label_stamp), index)
                      for index in unused]
        if not candidates:
            unmatched_labels += 1
            continue
        distance, truth_index = min(candidates)
        if distance > tolerance_sec:
            unmatched_labels += 1
            continue
        unused.remove(truth_index)
        truth_values = truth_messages[truth_index][1]
        if len(truth_values) < 3 or int(truth_values[1]) != int(noise_count) \
                or int(truth_values[2]) != int(noise_count):
            bad_noise_counts += 1
        matched += 1
    return {
        "label_frames": len(label_messages),
        "truth_frames": len(truth_messages),
        "matched_frames": matched,
        "unmatched_label_frames": unmatched_labels,
        "unmatched_truth_frames": len(unused),
        "bad_point_count_frames": bad_points,
        "bad_noise_count_frames": bad_noise_counts,
        "point_count_min": min(point_counts) if point_counts else "",
        "point_count_max": max(point_counts) if point_counts else "",
    }


def frame_alignment_valid(result):
    return (result["matched_frames"] > 0
            and result["unmatched_label_frames"] == 0
            and result["unmatched_truth_frames"] == 0
            and result["bad_point_count_frames"] == 0
            and result["bad_noise_count_frames"] == 0)


def shadow_health(messages):
    valid_frames = 0
    point_count = 0
    candidate_count = 0
    unknown_count = 0
    rss_values = []
    for _, values in messages:
        if len(values) < 6:
            continue
        n = max(0, int(values[3]))
        point_count += n
        candidate_count += max(0, int(values[4]))
        unknown_count += max(0, int(values[5]))
        if float(values[1]) >= 0.5:
            valid_frames += 1
            if math.isfinite(values[2]):
                rss_values.append(values[2])
    frames = len(messages)
    return {
        "frames": frames,
        "valid_frames": valid_frames,
        "invalid_frames": frames - valid_frames,
        "model_valid_frame_fraction": valid_frames / frames if frames else float("nan"),
        "point_count": point_count,
        "candidate_count": candidate_count,
        "unknown_count": unknown_count,
        "candidate_point_rate": candidate_count / point_count if point_count else float("nan"),
        "unknown_point_rate": unknown_count / point_count if point_count else float("nan"),
        "median_valid_rss_norm": float(np.median(rss_values)) if rss_values else float("nan"),
    }


def valid_model_scores(score_messages, diagnostic_messages, tolerance_sec=0.05):
    unused = set(range(len(diagnostic_messages)))
    result = []
    for score_stamp, score_values in score_messages:
        if len(score_values) < 2:
            continue
        n = int(score_values[1])
        candidates = [(abs(diagnostic_messages[index][0] - score_stamp), index)
                      for index in unused]
        if not candidates:
            continue
        distance, diag_index = min(candidates)
        if distance > tolerance_sec:
            continue
        unused.remove(diag_index)
        diag_values = diagnostic_messages[diag_index][1]
        if (len(diag_values) < 6 or float(diag_values[1]) < 0.5
                or int(diag_values[3]) != n):
            continue
        result.extend(value for value in score_values[2:2 + n] if math.isfinite(value))
    return result


def trim_messages(messages, warmup_sec=0.0, measurement_start=None):
    if not messages:
        return messages
    if measurement_start is not None:
        cutoff = float(measurement_start)
    elif float(warmup_sec) > 0.0:
        cutoff = min(stamp for stamp, _ in messages) + float(warmup_sec)
    else:
        return messages
    return [(stamp, values) for stamp, values in messages if stamp >= cutoff]


def read_named_csv(path):
    if not os.path.isfile(path):
        return []
    with open(path, newline="") as stream:
        return list(csv.DictReader(stream))


def _finite_float(value):
    try:
        number = float(value)
        return number if math.isfinite(number) else None
    except (TypeError, ValueError):
        return None


def _relative_errors(rows, estimate_field, truth_field):
    errors = []
    for row in rows:
        estimate = _finite_float(row.get(estimate_field))
        truth = _finite_float(row.get(truth_field))
        if estimate is not None and truth is not None and truth != 0:
            errors.append(100.0 * (estimate / truth - 1.0))
    return errors


def _nearest_truth(series_rows, stamp):
    candidates = []
    for row in series_rows:
        row_stamp = _finite_float(row.get("t_sec"))
        truth = _finite_float(row.get("gen_hs_m"))
        if row_stamp is not None and truth is not None:
            candidates.append((abs(row_stamp - stamp), truth))
    return min(candidates)[1] if candidates else None


def _write_csv(path, fieldnames, rows):
    with open(path, "w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=fieldnames)
        writer.writeheader()
        writer.writerows(rows)


def analyze(data_dir, manifest_path, output_dir, calibration_seeds=None, holdout_seeds=None,
            target_fpr=0.01):
    manifest = read_named_csv(manifest_path)
    if not manifest:
        raise ValueError("manifest is empty or missing: {}".format(manifest_path))
    os.makedirs(output_dir, exist_ok=True)
    classification_rows = []
    layer_rows = []
    lse_rows = []
    threshold_rows = []
    alignment_rows = []
    health_rows = []
    run_records = []
    clean_scores_by_seed = {}

    for run in manifest:
        prefix = run.get("prefix", "")
        if not prefix:
            continue
        cell = run.get("cell", prefix)
        k = int(run.get("noise_per_frame", run.get("k", 0)) or 0)
        wave_seed = int(run.get("wave_seed", 0) or 0)
        filter_tag = run.get("filter_tag", "")
        converge_sec = _finite_float(run.get("converge_sec")) or 0.0
        measurement_start = _finite_float(run.get("measurement_start_sec"))
        base = os.path.join(data_dir, prefix)
        labels = trim_messages(read_echo_messages(base + "_noise_shadow_labels.csv"), converge_sec, measurement_start)
        diag_rows = trim_messages(read_echo_messages(base + "_noise_truth_diag.csv"), converge_sec, measurement_start)
        shadow_diags = trim_messages(read_echo_messages(base + "_noise_shadow_diag.csv"), converge_sec, measurement_start)
        health = shadow_health(shadow_diags)
        health_rows.append({"cell": cell, "filter_tag": filter_tag, "k": k,
                    "frames": health["frames"], "valid_frames": health["valid_frames"],
                    "invalid_frames": health["invalid_frames"],
                    "model_valid_frame_fraction": health["model_valid_frame_fraction"],
                    "point_count": health["point_count"],
                    "candidate_count": health["candidate_count"],
                    "unknown_count": health["unknown_count"],
                    "candidate_point_rate": health["candidate_point_rate"],
                    "unknown_point_rate": health["unknown_point_rate"],
                    "median_valid_rss_norm": health["median_valid_rss_norm"]})
        alignment = frame_alignment(diag_rows, labels, k)
        alignment["cell"] = cell
        alignment_rows.append(alignment)
        aligned = frame_alignment_valid(alignment)
        aggregate = {key: 0 for key in ("tp", "fn", "fp", "tn", "unknown")}
        valid_label_frames = 0
        for _, values in labels:
            if len(values) < 2:
                continue
            n = int(values[1])
            predicted = np.asarray(values[2:2 + n], dtype=np.uint8)
            if n <= 0 or predicted.size != n:
                continue
            truth = np.arange(n) < min(k, n)
            scores = classification_metrics(truth, predicted)
            for key in aggregate:
                aggregate[key] += scores[key]
            valid_label_frames += 1
        positive = aggregate["tp"] + aggregate["fn"]
        all_true = 0
        for _, values in labels:
            if len(values) >= 2:
                all_true += max(0, int(values[1]) - min(k, int(values[1])))
        classification_rows.append({
            "cell": cell, "filter_tag": filter_tag, "k": k,
            "tp": aggregate["tp"], "fn": aggregate["fn"],
            "fp": aggregate["fp"], "tn": aggregate["tn"], "unknown": aggregate["unknown"],
            "recall": aggregate["tp"] / positive if aligned and positive else "",
            "fpr": aggregate["fp"] / all_true if aligned and all_true else "",
            "valid_frames": valid_label_frames,
            "alignment_valid": aligned,
            "status": "ok" if aligned else "frame_alignment_failed",
        })

        stage_totals = {name: [] for name in LAYERS}
        for _, values in diag_rows:
            if len(values) >= 9:
                for index, name in enumerate(LAYERS, 2):
                    stage_totals[name].append(values[index])
        survival = layer_survival(k, {name: statistics.median(values) for name, values in stage_totals.items() if values})
        for name in LAYERS:
            stage_values = stage_totals[name]
            layer_rows.append({"cell": cell, "k": k, "filter_tag": filter_tag,
                               "layer": name,
                               "noise_remaining_median": statistics.median(stage_values) if stage_values else "",
                               "survival_fraction": (survival[name]
                                                     if aligned and math.isfinite(survival[name]) else ""),
                               "alignment_valid": aligned})

        series = read_named_csv(base + "_series.csv")
        if series and measurement_start is not None:
            series = [row for row in series
                      if (_finite_float(row.get("t_sec")) or float("-inf")) >= measurement_start]
        elif series and converge_sec > 0:
            series_stamps = [_finite_float(row.get("t_sec")) for row in series]
            first_stamp = next((stamp for stamp in series_stamps if stamp is not None), None)
            if first_stamp is not None:
                series = [row for row in series
                          if (_finite_float(row.get("t_sec")) or float("-inf")) >= first_stamp + converge_sec]
        run_metrics = {}
        for metric, (estimate_field, truth_field) in HEIGHT_FIELDS.items():
            values = _relative_errors(series, estimate_field, truth_field)
            run_metrics[metric] = values
        probe_errors = []
        probe_messages = trim_messages(read_echo_messages(base + "_probe_grid.csv"), converge_sec, measurement_start)
        for stamp, values in probe_messages:
            truth = _nearest_truth(series, stamp)
            if len(values) >= 1 and truth and math.isfinite(values[0]):
                probe_errors.append(100.0 * (values[0] / truth - 1.0))
        run_metrics["probe_grid_hm0"] = probe_errors

        raw_lse = trim_messages(read_echo_messages(base + "_lse_spectrum.csv"), converge_sec, measurement_start)
        shadow_lse = trim_messages(read_echo_messages(base + "_lse_spectrum_shadow.csv"), converge_sec, measurement_start)
        for path_name, messages in (("raw", raw_lse), ("shadow", shadow_lse)):
            errors, hm0_values = [], []
            for stamp, values in messages:
                if len(values) < 3 or not math.isfinite(values[2]):
                    continue
                hm0_values.append(values[2])
                truth = _nearest_truth(series, stamp)
                if truth and truth != 0:
                    errors.append(100.0 * (values[2] / truth - 1.0))
            run_metrics["lse_{}_hm0".format(path_name)] = errors
            lse_rows.append({"cell": cell, "path": path_name,
                             "valid_windows": len(hm0_values),
                             "median_hm0_m": statistics.median(hm0_values) if hm0_values else "",
                             "median_relative_error_pct": statistics.median(errors) if errors else "",
                             "status": "ok" if errors else "missing_or_invalid_windows"})

        scores = trim_messages(read_echo_messages(base + "_noise_shadow_scores.csv"), converge_sec, measurement_start)
        clean_scores = valid_model_scores(scores, shadow_diags) if k == 0 else []
        if k == 0:
            clean_scores_by_seed.setdefault((filter_tag, wave_seed), []).extend(clean_scores)
        threshold = (float(np.quantile(clean_scores, 1.0 - target_fpr, interpolation="higher"))
                 if k == 0 and clean_scores else float("nan"))
        if k == 0:
            threshold_rows.append({"cell": cell, "filter_tag": filter_tag,
                                   "target_fpr": target_fpr,
                                   "positive_sigma_threshold": threshold if math.isfinite(threshold) else "",
                                   "clean_scores": len(clean_scores), "calibration_seeds": str(wave_seed),
                                   "holdout_seeds": "", "holdout_fpr": "",
                                   "holdout_points": 0, "passed": ""})
        run_records.append({"cell": cell, "filter_tag": filter_tag,
                           "wave_seed": wave_seed,
                           "noise_seed": int(run.get("noise_seed", 0) or 0), "k": k,
                           "layout": run.get("noise_layout", run.get("noise_mode", "")),
                           "offset_hs": run.get("offset_hs", ""),
                           "metrics": run_metrics})

    paired_rows = []
    clean_by_seed = {}
    for run in run_records:
        if run["k"] == 0:
            clean_by_seed[(run["filter_tag"], run["wave_seed"], run["noise_seed"])] = run
    grouped = {}
    metrics = list(HEIGHT_FIELDS) + ["probe_grid_hm0", "lse_raw_hm0", "lse_shadow_hm0"]
    for run in run_records:
        if run["k"] <= 0:
            continue
        condition = (run["k"], run["layout"], run["offset_hs"], run["filter_tag"])
        for metric in metrics:
            pair_seed = (run["wave_seed"], run["noise_seed"])
            clean = clean_by_seed.get((run["filter_tag"],) + pair_seed)
            clean_values = clean["metrics"].get(metric, []) if clean else []
            noisy_values = run["metrics"].get(metric, [])
            if clean_values and noisy_values:
                grouped.setdefault((condition, metric), {"clean": {}, "noisy": {}, "cells": []})
                grouped[(condition, metric)]["clean"][pair_seed] = clean_values
                grouped[(condition, metric)]["noisy"][pair_seed] = noisy_values
                grouped[(condition, metric)]["cells"].append(run["cell"])
    for (condition, metric), values in grouped.items():
        seeds = set(values["clean"]) & set(values["noisy"])
        deltas = [float(np.median(values["noisy"][seed]) - np.median(values["clean"][seed]))
                  for seed in sorted(seeds)]
        median_delta = float(np.median(deltas)) if deltas else ""
        ci_low = ci_high = ""
        status = "screening_single_seed"
        if len(seeds) >= 2:
            ci = paired_median_delta(values["clean"], values["noisy"], seed=0)
            median_delta, ci_low, ci_high = ci["median_delta"], ci["ci_low"], ci["ci_high"]
            status = "paired_seed_bootstrap"
        paired_rows.append({"cell": ";".join(sorted(set(values["cells"]))), "metric": metric,
                            "wave_seed": ";".join("{}/{}".format(*seed) for seed in sorted(seeds)),
                            "paired_median_delta_pct": median_delta,
                            "ci_low_pct": ci_low, "ci_high_pct": ci_high,
                            "n_paired_seeds": len(seeds), "status": status})

    if calibration_seeds is not None or holdout_seeds is not None:
        calibration_seeds = set(calibration_seeds or ())
        holdout_seeds = set(holdout_seeds or ())
        if not calibration_seeds or not holdout_seeds or calibration_seeds & holdout_seeds:
            raise ValueError("calibration and holdout seed sets must be non-empty and disjoint")
        tags = sorted({tag for tag, _ in clean_scores_by_seed})
        for tag in tags:
            calibration = [score for (run_tag, seed), values in clean_scores_by_seed.items()
                           if run_tag == tag and seed in calibration_seeds for score in values]
            holdout = [score for (run_tag, seed), values in clean_scores_by_seed.items()
                       if run_tag == tag and seed in holdout_seeds for score in values]
            result = calibrate_clean_threshold(calibration, holdout, target_fpr)
            threshold_rows.append({"cell": "POOLED", "filter_tag": tag,
                                   "target_fpr": result["target_fpr"],
                                   "positive_sigma_threshold": result["threshold_sigma"],
                                   "clean_scores": result["calibration_points"],
                                   "calibration_seeds": ";".join(map(str, sorted(calibration_seeds))),
                                   "holdout_seeds": ";".join(map(str, sorted(holdout_seeds))),
                                   "holdout_fpr": result["holdout_fpr"],
                                   "holdout_points": result["holdout_points"],
                                   "passed": result["passed"]})

    _write_csv(os.path.join(output_dir, "noise_classification.csv"),
               ["cell", "filter_tag", "k", "tp", "fn", "fp", "tn", "unknown", "recall", "fpr",
                "valid_frames", "alignment_valid", "status"],
               classification_rows)
    _write_csv(os.path.join(output_dir, "frame_alignment.csv"),
               ["cell", "label_frames", "truth_frames", "matched_frames",
                "unmatched_label_frames", "unmatched_truth_frames",
                "bad_point_count_frames", "bad_noise_count_frames",
                "point_count_min", "point_count_max"], alignment_rows)
    _write_csv(os.path.join(output_dir, "noise_shadow_model_health.csv"),
               ["cell", "filter_tag", "k", "frames", "valid_frames", "invalid_frames",
                "model_valid_frame_fraction", "point_count", "candidate_count", "unknown_count",
                "candidate_point_rate", "unknown_point_rate", "median_valid_rss_norm"], health_rows)
    _write_csv(os.path.join(output_dir, "noise_layer_survival.csv"),
               ["cell", "k", "filter_tag", "layer", "noise_remaining_median", "survival_fraction",
                "alignment_valid"], layer_rows)
    _write_csv(os.path.join(output_dir, "paired_height_errors.csv"),
               ["cell", "metric", "wave_seed", "paired_median_delta_pct", "ci_low_pct", "ci_high_pct", "n_paired_seeds", "status"], paired_rows)
    _write_csv(os.path.join(output_dir, "lse_quality.csv"),
               ["cell", "path", "valid_windows", "median_hm0_m", "median_relative_error_pct", "status"], lse_rows)
    _write_csv(os.path.join(output_dir, "clean_score_thresholds.csv"),
               ["cell", "filter_tag", "target_fpr", "positive_sigma_threshold", "clean_scores",
                "calibration_seeds", "holdout_seeds", "holdout_fpr", "holdout_points", "passed"], threshold_rows)
    return {"runs": len(run_records), "classification_rows": len(classification_rows),
            "paired_rows": len(paired_rows)}


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--data-dir", required=True, help="wave_eval directory containing run CSVs")
    parser.add_argument("--manifest", required=True, help="runner manifest CSV")
    parser.add_argument("--output-dir", help="defaults to data-dir/analysis")
    parser.add_argument("--calibration-seeds", help="comma-separated clean wave seeds used to fit threshold")
    parser.add_argument("--holdout-seeds", help="disjoint comma-separated clean wave seeds used to check FPR")
    parser.add_argument("--target-fpr", type=float, default=0.01,
                        help="clean residual-score tail target, default 0.01")
    args = parser.parse_args(argv)
    try:
        calibration_seeds = ([int(seed) for seed in args.calibration_seeds.split(",") if seed]
                             if args.calibration_seeds else None)
        holdout_seeds = ([int(seed) for seed in args.holdout_seeds.split(",") if seed]
                         if args.holdout_seeds else None)
        result = analyze(args.data_dir, args.manifest,
                         args.output_dir or os.path.join(args.data_dir, "analysis"),
                         calibration_seeds, holdout_seeds, args.target_fpr)
    except (OSError, ValueError, csv.Error) as exc:
        print("analysis failed: {}".format(exc), file=sys.stderr)
        return 2
    print("analyzed {runs} runs; wrote {classification_rows} classification rows and {paired_rows} paired rows".format(**result))
    return 0


if __name__ == "__main__":
    sys.exit(main())
