#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Analyze B4 online frame-rate scan against both H1/3 and spectral Hs."""
import csv
import glob
import math
import os
import re
import statistics
import sys

import numpy as np

ROOT = "/home/ouc/catkin_ws/wave_eval"
TRUE_HS = {"h40": 4.0, "h10": 1.0}
TP1 = {"h40": 10.2, "h10": 5.1}
_PHASES = (4.86290927269, 2.75755456429, 5.39472983516, 4.38169255388,
           0.591733728517, 6.13001602516, 4.78238179226, 4.93898769341,
           0.804961694476, 2.82985830755)
_PERIODS = {
    "h40": (22.7148650697, 19.944567921, 17.6734674179, 13.6866044596,
            11.3055169004, 10.2828620504, 9.45065269297, 8.63148930805,
            7.67646905906, 5.90389865943),
    "h10": (11.3574325348, 9.97228396052, 8.83673370894, 6.84330222981,
            5.6527584502, 5.14143102521, 4.72532634648, 4.31574465403,
            3.83823452953, 2.95194932971),
}
_WAVELENGTHS = {
    "h40": (805.581458417, 621.066927804, 487.677440708, 292.469492716,
            199.558387537, 165.088627965, 139.448146361, 116.321665773,
            92.0051518798, 54.4210513312),
    "h10": (201.395364604, 155.266731951, 121.919360177, 73.1173731789,
            49.8895968843, 41.2721569912, 34.8620365903, 29.0804164433,
            23.00128797, 13.6052628328),
}
_AMPLITUDE = {"h40": 0.4472135955, "h10": 0.111803398875}
B4_COMPONENTS = {
    cell: [(_AMPLITUDE[cell], wavelength, period, 45.0, phase)
           for wavelength, period, phase in zip(_WAVELENGTHS[cell], _PERIODS[cell], _PHASES)]
    for cell in ("h40", "h10")
}


def median(values):
    finite = [float(v) for v in values if v is not None and math.isfinite(float(v))]
    return statistics.median(finite) if finite else None


def read_series(path):
    rows = []
    with open(path, newline="") as handle:
        for row in csv.DictReader(handle):
            try:
                rows.append((float(row["t_sec"]), row))
            except (ValueError, KeyError):
                continue
    return rows


def echo_rows(path):
    if not os.path.exists(path):
        return []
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


def window_median(series, key, base, lo, hi):
    return median(
        float(row[key]) for timestamp, row in series
        if lo <= timestamp - base <= hi and row.get(key) not in ("", "nan", "NaN")
    )


def echo_median(rows, base, lo, hi, index):
    return median(
        values[index] for timestamp, values in rows
        if lo <= timestamp - base <= hi and len(values) > index
    )


def measured_rate(rows, base, lo, hi):
    timestamps = sorted(timestamp for timestamp, _ in rows
                        if lo <= timestamp - base <= hi)
    if len(timestamps) < 2 or timestamps[-1] <= timestamps[0]:
        return None
    return (len(timestamps) - 1) / (timestamps[-1] - timestamps[0])


def fmt(value, percent=False):
    if value is None or not math.isfinite(value):
        return "—"
    return f"{value:+.1f}%" if percent else f"{value:.2f}"


def window_h13_truth(components, end_time, duration=300.0, dt=0.05,
                     min_period=2.5, max_period=25.0, x=0.0, y=0.0):
    sample_count = int(round(duration / dt))
    if sample_count < 8:
        return None
    relative_time = np.arange(sample_count, dtype=float) * dt
    elevation = np.zeros(sample_count, dtype=float)
    start_time = end_time - duration
    for amplitude, wavelength, period, direction, phase0 in components:
        omega = 2.0 * math.pi / period
        wave_number = 2.0 * math.pi / wavelength
        theta = math.radians(direction)
        phase0 += wave_number * (math.cos(theta) * x + math.sin(theta) * y)
        phase = math.remainder(phase0 - omega * start_time, 2.0 * math.pi)
        elevation += amplitude * np.sin(phase - omega * relative_time)
    elevation -= float(np.mean(elevation))
    crossings = np.flatnonzero((elevation[:-1] < 0.0) & (elevation[1:] >= 0.0))
    if crossings.size < 2:
        return None
    alpha = -elevation[crossings] / (elevation[crossings + 1] - elevation[crossings] + 1e-12)
    cross_times = (crossings + alpha) * dt
    periods = np.diff(cross_times)
    heights = []
    for index, period in enumerate(periods):
        if min_period <= period <= max_period:
            segment = elevation[crossings[index] + 1:crossings[index + 1] + 1]
            if segment.size > 0:
                heights.append(float(np.max(segment) - np.min(segment)))
    if not heights:
        return None
    ordered = sorted(heights, reverse=True)
    return statistics.mean(ordered[:max(1, len(ordered) // 3)])


def main(argv):
    if not argv:
        print("Usage: python3 tools/analyze_round5_4_zc_framerate.py <prefix> [--win 300 900]")
        return 2
    prefix = argv[0]
    lo, hi = 300.0, 900.0
    if "--win" in argv:
        index = argv.index("--win")
        lo, hi = float(argv[index + 1]), float(argv[index + 2])

    files = sorted(glob.glob(os.path.join(ROOT, f"{prefix}_*_series.csv")))
    print(f"B4 frame-rate scan: {prefix}; relative window [{lo:.0f},{hi:.0f}] s")
    print("Hz is measured from grid_stats timestamps. Errors are median relative errors.")
    print(f"{'cell':<8}{'target':>8}{'actual Hz':>11}{'samp/Tp1':>10}"
          f"{'err H13':>9}{'err Hs':>9}{'Tm_zc':>9}{'n_waves':>9}"
          f"{'4sigma':>9}{'tdSIG':>9}{'Hm0-var':>10}{'Hm0-spec':>11}{'cap':>8}{'N':>7}")
    results = []
    for path in files:
        match = re.search(r"_(h(?:40|10))_f(1|2|5|10)_series\.csv$", path)
        if not match:
            continue
        cell, rate_string = match.group(1), match.group(2)
        target = float(rate_string)
        hs = TRUE_HS[cell]
        series = read_series(path)
        if not series:
            continue
        base = series[0][0]
        stem = path[:-len("_series.csv")]
        grid = echo_rows(stem + "_grid_stats.csv")
        zc = echo_rows(stem + "_params_zc.csv")
        diag = echo_rows(stem + "_probe_spec_diag.csv")
        probe_diag = read_series(stem + "_zc_probe.csv")
        actual = measured_rate(grid, base, lo, hi)
        h13 = window_median(series, "zc_h13_m", base, lo, hi)
        h4 = window_median(series, "hs_4sigma_ts_m", base, lo, hi)
        sig = window_median(series, "hs_tdsig_m", base, lo, hi)
        tmzc = echo_median(zc, base, lo, hi, 5)
        nwaves = echo_median(zc, base, lo, hi, 3)
        hm0_var = echo_median(diag, base, lo, hi, 0)
        hm0_spec = echo_median(diag, base, lo, hi, 1)
        capture = echo_median(diag, base, lo, hi, 2)
        probe_x = window_median(probe_diag, "probe_x_m", base, lo, hi) or 0.0
        probe_y = window_median(probe_diag, "probe_y_m", base, lo, hi) or 0.0
        sample_count = sum(1 for timestamp, _ in grid if lo <= timestamp - base <= hi)
        paired_h13_errors = []
        if h13 is not None:
            for sample_index, (timestamp, row_data) in enumerate(series):
                if sample_index % 5 or not lo <= timestamp - base <= hi:
                    continue
                try:
                    estimate = float(row_data["zc_h13_m"])
                except (KeyError, ValueError):
                    continue
                truth = window_h13_truth(B4_COMPONENTS[cell], timestamp, x=probe_x, y=probe_y)
                if truth is not None and math.isfinite(estimate):
                    paired_h13_errors.append(100.0 * (estimate / truth - 1.0))
        err_h13 = median(paired_h13_errors)
        err_hs = None if h13 is None else 100.0 * (h13 / hs - 1.0)
        err = lambda value: None if value is None else 100.0 * (value / hs - 1.0)
        samples_per_tp = None if actual is None else actual * TP1[cell]
        results.append((cell, target, actual, err_h13, err_hs, tmzc, nwaves,
                        err(h4), err(sig), err(hm0_var), err(hm0_spec), capture,
                        sample_count, samples_per_tp))
        print(f"{cell:<8}{target:>8.1f}{fmt(actual):>11}{fmt(samples_per_tp):>10}"
              f"{fmt(err_h13, True):>9}{fmt(err_hs, True):>9}{fmt(tmzc):>9}"
              f"{fmt(nwaves):>9}{fmt(err(h4), True):>9}{fmt(err(sig), True):>9}"
              f"{fmt(err(hm0_var), True):>10}{fmt(err(hm0_spec), True):>11}"
              f"{fmt(capture):>8}{sample_count:>7}")

    for cell in ("h40", "h10"):
        eligible = [row for row in results if row[0] == cell and row[2] is not None]
        passed = [row for row in eligible if row[3] is not None and abs(row[3]) < 5.0]
        if passed:
            first = min(passed, key=lambda row: row[2])
            print(f"{cell}: first observed |error vs generator H1/3|<5% = {first[2]:.2f} Hz "
                  f"(target {first[1]:.0f} Hz; single-seed estimate)")
        else:
            print(f"{cell}: no observed rate met |error vs generator H1/3|<5%")
            print("H1/3 truth uses seed-42 Ochi components, matching 300 s absolute-time windows and zc probe coordinates.")
            print("Errors vs spectral Hs are separate; single run per rate is not a statistical guarantee.")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
