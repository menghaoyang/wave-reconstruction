#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Analyze paired-seed R5.5 zero-upcrossing H1/3 rate scan."""
import csv
import glob
import math
import os
import re
import statistics
import sys

from analyze_round5_4_zc_framerate import window_h13_truth

ROOT = "/home/ouc/catkin_ws/wave_eval"
TRUE_HS = {"h40": 4.0, "h10": 1.0, "h05": 0.5}
TP1 = {"h40": 10.2, "h10": 5.1, "h05": 3.61}
T95 = {2: 12.706, 3: 4.303, 4: 3.182, 5: 2.776, 6: 2.571,
       7: 2.447, 8: 2.365, 9: 2.306, 10: 2.262}


def confidence_interval_95(values):
    values = [float(v) for v in values if math.isfinite(float(v))]
    if len(values) not in T95:
        raise ValueError(f"95% t interval supports 2-10 seeds; got {len(values)}")
    mean = statistics.mean(values)
    half = T95[len(values)] * statistics.stdev(values) / math.sqrt(len(values))
    return mean, mean - half, mean + half


def passes_tolerance(low, high, tolerance=5.0):
    return low >= -abs(tolerance) and high <= abs(tolerance)


def stable_pass(errors, tolerance=5.0, min_seeds=2):
    """Require at least min_seeds paired seeds and the whole 95% CI inside tolerance."""
    if len(errors) < min_seeds:
        return False
    _, low, high = confidence_interval_95(errors)
    return passes_tolerance(low, high, tolerance)


def read_series(path):
    out = []
    with open(path, newline="") as handle:
        for row in csv.DictReader(handle):
            try:
                out.append((float(row["t_sec"]), row))
            except (ValueError, KeyError):
                continue
    return out


def read_echo(path):
    if not os.path.exists(path):
        return []
    with open(path, newline="") as handle:
        lines = [line.rstrip("\n").split(",") for line in handle if line.strip()]
    if len(lines) < 3:
        return []
    k = sum(1 for name in lines[0] if re.fullmatch(r"field\.data\d+", name))
    if not k:
        return []
    rows = []
    for row in lines[2:]:
        try:
            timestamp = float(row[0]) / 1e9
            values = [float(value) for value in row[-k:]]
        except (ValueError, IndexError):
            continue
        rows.append((timestamp, values))
    return rows


def median_in_window(values, base, lo, hi):
    selected = [value for timestamp, value in values
                if lo <= timestamp - base <= hi and math.isfinite(value)]
    return statistics.median(selected) if selected else None


def analyze(prefix, lo=300.0, hi=600.0):
    files = sorted(glob.glob(os.path.join(ROOT, f"{prefix}_*_series.csv")))
    individual = []
    for path in files:
        match = re.search(r"_s(\d+)_(h40|h10|h05)_f(2|5|10)_series\.csv$", path)
        if not match:
            continue
        seed, cell, rate = int(match.group(1)), match.group(2), int(match.group(3))
        series = read_series(path)
        if not series:
            continue
        base = series[0][0]
        stem = path[:-len("_series.csv")]
        estimates = []
        paired_errors = []
        truth_values = []
        component_rows = read_echo(stem + "_gen_components.csv")
        component_values = next((values for _, values in component_rows if len(values) >= 5), None)
        if component_values is None or len(component_values) % 5:
            print(f"MISSING {os.path.basename(stem)} generator component parameters")
            continue
        components = [tuple(component_values[index:index + 5])
                      for index in range(0, len(component_values), 5)]
        probe_rows = read_series(stem + "_zc_probe.csv")
        probe_x_values = []
        probe_y_values = []
        for timestamp, row in probe_rows:
            if lo <= timestamp - base <= hi:
                try:
                    probe_x_values.append(float(row["probe_x_m"]))
                    probe_y_values.append(float(row["probe_y_m"]))
                except (KeyError, ValueError):
                    pass
        probe_x = statistics.median(probe_x_values) if probe_x_values else 0.0
        probe_y = statistics.median(probe_y_values) if probe_y_values else 0.0
        for sample_index, (timestamp, row) in enumerate(series):
            if lo <= timestamp - base <= hi:
                try:
                    value = float(row["zc_h13_m"])
                    if math.isfinite(value):
                        estimates.append(value)
                        if sample_index % 5 == 0:
                            truth = window_h13_truth(
                                components, timestamp, duration=300.0, x=probe_x, y=probe_y
                            )
                            if truth is not None and math.isfinite(truth) and truth > 0.0:
                                truth_values.append(truth)
                                paired_errors.append(100.0 * (value / truth - 1.0))
                except (KeyError, ValueError):
                    pass
        grid_rows = read_echo(stem + "_grid_stats.csv")
        grid_times = sorted(t for t, _ in grid_rows if lo <= t - base <= hi)
        actual_hz = ((len(grid_times) - 1) / (grid_times[-1] - grid_times[0])
                     if len(grid_times) > 1 and grid_times[-1] > grid_times[0] else None)
        if not estimates or not paired_errors:
            print(f"MISSING {os.path.basename(stem)} estimate={len(estimates)} matched_truth={len(paired_errors)}")
            continue
        if actual_hz is None:
            print(f"MISSING {os.path.basename(stem)} grid_stats rate")
            continue
        estimate = statistics.median(estimates)
        truth = statistics.median(truth_values)
        err_truth = statistics.median(paired_errors)
        err_hs = 100.0 * (estimate / TRUE_HS[cell] - 1.0)
        individual.append((cell, rate, seed, actual_hz, estimate, truth, err_truth, err_hs, len(estimates)))

    print(f"R5.5 paired-seed scan: {prefix}; relative window [{lo:.0f},{hi:.0f}] s")
    print("Error pairs each estimate with high-rate truth from the same absolute-time trailing 300 s window.")
    print("Truth uses generator params_gen components; Hz is measured from grid_stats.")
    print("Per seed: cell rate seed actual_Hz estimate_m truth_m err_H13_% err_Hs_% samples")
    for row in sorted(individual, key=lambda x: (x[0], x[1], x[2])):
        print(f"{row[0]:4s} {row[1]:4d} {row[2]:4d} {row[3]:9.3f} {row[4]:10.4f} "
              f"{row[5]:9.4f} {row[6]:10.2f} {row[7]:9.2f} {row[8]:7d}")

    print("\nAcross-seed summary (mean error [95% t CI]); stable pass requires the full CI inside ±5%.")
    print("cell rate n mean_% CI_low_% CI_high_% within_5%_seeds stable_pass")
    for cell in ("h40", "h10", "h05"):
        if not any(row[0] == cell for row in individual):
            continue
        for rate in (5, 10):
            errors = [row[6] for row in individual if row[0] == cell and row[1] == rate]
            if len(errors) < 2:
                print(f"{cell:4s} {rate:4d} {len(errors):1d} insufficient data")
                continue
            mean, low, high = confidence_interval_95(errors)
            count = sum(abs(value) < 5.0 for value in errors)
            passed = stable_pass(errors)
            print(f"{cell:4s} {rate:4d} {len(errors):1d} {mean:7.2f} {low:9.2f} {high:10.2f} "
                  f"{count:17d} {str(passed):>11s}"
                  f"{' (n<5: wide CI, weak evidence)' if len(errors) < 5 else ''}")
    return individual


def main(argv):
    if not argv:
        print("Usage: python3 tools/analyze_round5_5_h13.py <prefix> [--win 300 900]")
        return 2
    prefix = argv[0]
    lo, hi = 300.0, 600.0
    if "--win" in argv:
        index = argv.index("--win")
        lo, hi = float(argv[index + 1]), float(argv[index + 2])
    analyze(prefix, lo, hi)
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
