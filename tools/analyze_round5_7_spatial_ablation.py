#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Analyze R5.7 fixed-center spatial-truth H1/3 processing ablation."""
import csv
import glob
import math
import os
import re
import statistics
import sys

import numpy as np

ROOT = "/home/ouc/catkin_ws/wave_eval"
TRUE_HS = {"h40": 4.0, "h05": 0.5}
T95_CRITICAL = {
    1: 12.706204736,
    2: 4.302652730,
    3: 3.182446305,
    4: 2.776445105,
    5: 2.570581836,
    6: 2.446911851,
    7: 2.364624252,
    8: 2.306004135,
    9: 2.262157163,
    10: 2.228138852,
    11: 2.200985160,
    12: 2.178812830,
    13: 2.160368656,
    14: 2.144786688,
    15: 2.131449546,
    16: 2.119905299,
    17: 2.109815578,
    18: 2.100922040,
    19: 2.093024054,
    20: 2.085963447,
    21: 2.079613845,
    22: 2.073873068,
    23: 2.068657610,
    24: 2.063898562,
    25: 2.059538553,
    26: 2.055529439,
    27: 2.051830516,
    28: 2.048407142,
    29: 2.045229642,
    30: 2.042272456,
}
VARIANTS = ("BASE3", "RAW", "TIME04", "PARABOLA")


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
    with open(path, newline="") as handle:
        lines = [line.rstrip("\n").split(",") for line in handle if line.strip()]
    if len(lines) < 3:
        return []
    count = sum(1 for name in lines[0] if re.fullmatch(r"field\.data\d+", name))
    rows = []
    for row in lines[2:]:
        if len(row) < count + 1:
            continue
        try:
            rows.append((float(row[0]) / 1e9, [float(v) for v in row[-count:]]))
        except (ValueError, TypeError):
            continue
    return rows


def read_components(path):
    rows = read_echo(path)
    values = next((v for _, v in rows if len(v) >= 5), None)
    if values is None or len(values) % 5:
        raise ValueError(f"missing or malformed generator components: {path}")
    return [tuple(values[i:i + 5]) for i in range(0, len(values), 5)]


def time_domain_h13(z, dt, min_period=2.5, max_period=25.0):
    z = np.asarray(z, dtype=float)
    z = z - float(np.mean(z))
    crossings = np.flatnonzero((z[:-1] < 0.0) & (z[1:] >= 0.0))
    if crossings.size < 2:
        return None
    alpha = -z[crossings] / (z[crossings + 1] - z[crossings] + 1e-12)
    crossing_times = (crossings + alpha) * dt
    periods = np.diff(crossing_times)
    heights = []
    for i, period in enumerate(periods):
        if min_period <= period <= max_period:
            segment = z[crossings[i] + 1:crossings[i + 1] + 1]
            if segment.size:
                heights.append(float(np.max(segment) - np.min(segment)))
    if not heights:
        return None
    heights.sort(reverse=True)
    return statistics.mean(heights[:max(1, len(heights) // 3)])


def dense_area_h13(components, end_time, duration=300.0, dt=0.05,
                   x_min=-1.0, x_max=1.0, y_min=-1.0, y_max=1.0, grid_n=5):
    """H1/3 of the dense per-frame spatial-median series over the 2x2 m footprint."""
    sample_count = int(round(duration / dt))
    relative_time = np.arange(sample_count, dtype=float) * dt
    start_time = end_time - duration
    axis_x = np.linspace(x_min, x_max, grid_n)
    axis_y = np.linspace(y_min, y_max, grid_n)
    xx, yy = np.meshgrid(axis_x, axis_y, indexing="xy")
    x = xx.ravel()
    y = yy.ravel()
    surface = np.zeros((x.size, sample_count), dtype=float)
    for amplitude, wavelength, period, direction, phase0 in components:
        if wavelength <= 0.0 or period <= 0.0:
            continue
        k = 2.0 * math.pi / wavelength
        omega = 2.0 * math.pi / period
        theta = math.radians(direction)
        spatial_phase = k * (math.cos(theta) * x + math.sin(theta) * y) + phase0
        time_phase = -omega * (start_time + relative_time)
        surface += amplitude * np.sin(spatial_phase[:, None] + time_phase[None, :])
    area_median = np.median(surface, axis=0)
    return time_domain_h13(area_median, dt)


def confidence_interval_95(values):
    values = [float(v) for v in values if math.isfinite(float(v))]
    if len(values) < 2:
        return None, None, None
    mean = statistics.mean(values)
    df = len(values) - 1
    critical = t_critical_95(df)
    half = critical * statistics.stdev(values) / math.sqrt(len(values))
    return mean, mean - half, mean + half


def t_critical_95(df):
    """Two-sided 95% Student-t critical value; df>30 uses conservative df=30."""
    if df < 1:
        raise ValueError("degrees of freedom must be positive")
    return T95_CRITICAL.get(df, T95_CRITICAL[30])


def analyze(prefix, lo=300.0, hi=600.0, truth_stride_sec=30.0, grid_n=5):
    prefixes = [prefix] if isinstance(prefix, str) else list(prefix)
    files = sorted({path for item in prefixes
                    for path in glob.glob(os.path.join(ROOT, f"{item}_*_series.csv"))})
    per_cell = []
    for path in files:
        match = re.search(
            r"_s(\d+)_(h40|h05)_f(5|10)_(BASE3|RAW|TIME04|PARABOLA)_series\.csv$",
            path,
        )
        if not match:
            continue
        seed, cell, rate, variant = int(match.group(1)), match.group(2), int(match.group(3)), match.group(4)
        series = read_series(path)
        if not series:
            continue
        base = series[0][0]
        components = read_components(path[:-len("_series.csv")] + "_gen_components.csv")
        records = []
        target = lo + truth_stride_sec
        while target <= hi:
            timestamp, row = min(series, key=lambda item: abs((item[0] - base) - target))
            if abs((timestamp - base) - target) <= 2.0:
                try:
                    estimate = float(row["zc_h13_m"])
                except (KeyError, ValueError):
                    estimate = float("nan")
                if math.isfinite(estimate):
                    truth = dense_area_h13(components, timestamp, grid_n=grid_n)
                    if truth is not None and truth > 0.0:
                        records.append((100.0 * (estimate / truth - 1.0), estimate, truth))
            target += truth_stride_sec
        if not records:
            print(f"MISSING {os.path.basename(path)} paired windows")
            continue
        error = statistics.median(v[0] for v in records)
        estimate = statistics.median(v[1] for v in records)
        truth = statistics.median(v[2] for v in records)
        error_hs = 100.0 * (estimate / TRUE_HS[cell] - 1.0)
        per_cell.append((cell, rate, seed, variant, error, error_hs, estimate, truth, len(records)))

    print(f"Fixed-center spatial-truth ablation: {', '.join(prefixes)}; window [{lo:.0f},{hi:.0f}] s")
    print(f"area truth: dense {grid_n}x{grid_n} spatial median over [-1,1]^2; paired every {truth_stride_sec:.0f}s")
    print("cell seed rate variant   err_area_%  err_Hs_% estimate_m truth_area_m windows")
    for row in sorted(per_cell, key=lambda x: (x[0], x[1], x[2], x[3])):
        print(f"{row[0]:4s} {row[2]:4d} {row[1]:4d} {row[3]:8s} {row[4]:10.2f} "
              f"{row[5]:9.2f} {row[6]:10.4f} {row[7]:12.4f} {row[8]:7d}")

    lookup = {(cell, rate, seed, variant): error
              for cell, rate, seed, variant, error, *_ in per_cell}
    print("\nPaired variant deltas vs BASE3 (percentage points; same cell/rate/seed):")
    print("cell rate variant n mean_delta_pp seed_deltas_pp")
    for cell in ("h40", "h05"):
        for rate in (5, 10):
            for variant in VARIANTS[1:]:
                deltas = []
                seeds = sorted({row[2] for row in per_cell
                                if row[0] == cell and row[1] == rate and row[3] == "BASE3"})
                for seed in seeds:
                    base_error = lookup.get((cell, rate, seed, "BASE3"))
                    error = lookup.get((cell, rate, seed, variant))
                    if base_error is not None and error is not None:
                        deltas.append(error - base_error)
                if deltas:
                    print(f"{cell:4s} {rate:4d} {variant:8s} {len(deltas):1d} "
                          f"{statistics.mean(deltas):9.2f} {deltas}")

    print("\nAcross-seed summaries (two-sided 95% Student-t CI):")
    print("cell rate variant n df mean_% CI_low_% CI_high_% stable_pass")
    for cell in ("h40", "h05"):
        for rate in (5, 10):
            for variant in VARIANTS:
                values = [row[4] for row in per_cell
                          if row[0] == cell and row[1] == rate and row[3] == variant]
                mean, low, high = confidence_interval_95(values)
                passed = low is not None and low >= -5.0 and high <= 5.0
                if mean is None:
                    print(f"{cell:4s} {rate:4d} {variant:8s} {len(values):1d} {-1:2d} insufficient")
                else:
                    print(f"{cell:4s} {rate:4d} {variant:8s} {len(values):1d} {len(values)-1:2d} "
                          f"{mean:7.2f} {low:9.2f} {high:10.2f} {str(passed):>11s}")
    return per_cell


def main(argv):
    if not argv:
        print("Usage: python3 tools/analyze_round5_7_spatial_ablation.py <prefix> [--win 300 600]")
        return 2
    prefixes = [argv[0]]
    lo, hi = 300.0, 600.0
    index = 1
    while index < len(argv):
        if argv[index] == "--win" and index + 2 < len(argv):
            lo, hi = float(argv[index + 1]), float(argv[index + 2])
            index += 3
        elif argv[index] == "--also" and index + 1 < len(argv):
            prefixes.append(argv[index + 1])
            index += 2
        else:
            print("Usage: python3 analyze_round5_7_spatial_ablation.py <prefix> [--also <prefix>] [--win 300 600]")
            return 2
    analyze(prefixes, lo, hi)
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
