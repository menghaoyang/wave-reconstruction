#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Decompose R5.6 short-crest H1/3 error into sampling / smoothing / estimator parts.

Also quantify the intrinsic window-to-window variability of the 300 s time-domain
H1/3 for each sea state and phase seed, to test whether seed-to-seed differences
are realization effects rather than estimator bias.

Usage:
  python3 tools/diagnose_r56_shortcrest.py <prefix>
"""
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
TP1 = {"h40": 10.2, "h05": 3.61}


def read_series(path):
    rows = []
    with open(path, newline="") as handle:
        for row in csv.DictReader(handle):
            try:
                rows.append((float(row["t_sec"]), row))
            except (ValueError, KeyError):
                continue
    return rows


def read_components(path):
    with open(path, newline="") as handle:
        lines = [line.rstrip("\n").split(",") for line in handle if line.strip()]
    count = sum(1 for name in lines[0] if re.fullmatch(r"field\.data\d+", name))
    values = [float(v) for v in lines[2][-count:]]
    return [tuple(values[i:i + 5]) for i in range(0, len(values), 5)]


def elevation(components, times, x, y):
    out = np.zeros(times.size, dtype=float)
    for amp, wl, period, direction, phase0 in components:
        omega = 2.0 * math.pi / period
        k = 2.0 * math.pi / wl
        theta = math.radians(direction)
        out += amp * np.sin(k * (math.cos(theta) * x + math.sin(theta) * y)
                            - omega * times + phase0)
    return out


def h13_from_series(z, dt, min_period=2.5, max_period=25.0):
    z = z - float(np.mean(z))
    crossings = np.flatnonzero((z[:-1] < 0.0) & (z[1:] >= 0.0))
    if crossings.size < 2:
        return None, 0
    alpha = -z[crossings] / (z[crossings + 1] - z[crossings] + 1e-12)
    cross_t = (crossings + alpha) * dt
    periods = np.diff(cross_t)
    heights = []
    for i, period in enumerate(periods):
        if min_period <= period <= max_period:
            seg = z[crossings[i] + 1:crossings[i + 1] + 1]
            if seg.size:
                heights.append(float(seg.max() - seg.min()))
    if not heights:
        return None, 0
    ordered = sorted(heights, reverse=True)
    return statistics.mean(ordered[:max(1, len(ordered) // 3)]), len(heights)


def median3(z):
    padded = np.pad(z, (1, 1), mode="edge")
    stacked = np.lib.stride_tricks.as_strided(
        padded, shape=(z.size, 3), strides=(padded.strides[0],) * 2)
    return np.median(stacked, axis=1)


def median(values):
    finite = [float(v) for v in values if v is not None and math.isfinite(float(v))]
    return statistics.median(finite) if finite else None


def read_echo_times(path):
    with open(path, newline="") as handle:
        lines = [line.rstrip("\n").split(",") for line in handle if line.strip()]
    out = []
    for row in lines[2:]:
        try:
            out.append(float(row[0]) / 1e9)
        except (ValueError, IndexError):
            continue
    return np.asarray(out, dtype=float)


def decompose(prefix):
    print("=== A. error decomposition (window [300,600] s, actual timestamps) ===")
    header = (f"{'cell':5s} {'seed':4s} {'Hz':>3s} "
              f"{'truth_cont':>10s} {'truth_disc':>10s} {'truth_sm':>9s} "
              f"{'estimate':>9s} {'disc%':>7s} {'smooth%':>8s} {'resid%':>7s} "
              f"{'nsm':>4s} {'ndis':>5s} {'ncont':>6s}")
    print(header)
    rows = []
    for path in sorted(glob.glob(os.path.join(ROOT, f"{prefix}_*_series.csv"))):
        m = re.search(r"_s(\d+)_(h40|h05)_f(5|10)_series\.csv$", path)
        if not m:
            continue
        seed, cell, rate = int(m.group(1)), m.group(2), int(m.group(3))
        stem = path[:-len("_series.csv")]
        series = read_series(path)
        if not series:
            continue
        base = series[0][0]
        proc_times = read_echo_times(stem + "_grid_stats.csv")
        times = proc_times[(proc_times - base >= 300) & (proc_times - base <= 600)]
        estimates = []
        for t, row in series:
            if 300 <= t - base <= 600:
                try:
                    value = float(row["zc_h13_m"])
                    if math.isfinite(value):
                        estimates.append(value)
                except (KeyError, ValueError):
                    pass
        if times.size < 50 or not estimates:
            continue
        comps = read_components(stem + "_gen_components.csv")
        probe = read_series(stem + "_zc_probe.csv")
        px = median(float(r["probe_x_m"]) for t, r in probe if 300 <= t - base <= 600)
        py = median(float(r["probe_y_m"]) for t, r in probe if 300 <= t - base <= 600)
        dt_actual = float(np.median(np.diff(times)))

        z_disc = elevation(comps, times, px, py)
        cont_t = np.arange(times[0], times[-1], 0.02)
        z_cont = elevation(comps, cont_t, px, py)

        h_cont, n_cont = h13_from_series(z_cont, 0.02)
        h_disc, n_disc = h13_from_series(z_disc, dt_actual)
        h_sm, n_sm = h13_from_series(median3(z_disc), dt_actual)
        est = statistics.median(estimates)
        disc_pct = 100.0 * (h_disc / h_cont - 1.0)
        smooth_pct = 100.0 * (h_sm / h_disc - 1.0)
        resid_pct = 100.0 * (est / h_sm - 1.0)
        rows.append((cell, seed, rate, h_cont, h_disc, h_sm, est,
                     disc_pct, smooth_pct, resid_pct,
                     dt_actual, n_cont, n_disc, n_sm))
        print(f"{cell:5s} {seed:4d} {rate:3d} {h_cont:10.4f} {h_disc:10.4f} "
              f"{h_sm:9.4f} {est:9.4f} {disc_pct:7.2f} {smooth_pct:8.2f} "
              f"{resid_pct:7.2f} {n_sm:4d} {n_disc:5d} {n_cont:6d}")

    print("\n=== B. intrinsic 300 s window variability over a 2 h synthetic span ===")
    print(f"{'cell':5s} {'seed':4s} {'mean_H13':>9s} {'std%':>7s} "
          f"{'p5%':>7s} {'p95%':>7s} {'H13/4sig_mean':>14s} {'waves/300s':>11s}")
    for path in sorted(glob.glob(os.path.join(ROOT, f"{prefix}_*_series.csv"))):
        m = re.search(r"_s(\d+)_(h40|h05)_f(5|10)_series\.csv$", path)
        if not m or m.group(3) != "5":
            continue
        seed, cell = int(m.group(1)), m.group(2)
        stem = path[:-len("_series.csv")]
        comps = read_components(stem + "_gen_components.csv")
        series = read_series(path)
        base = series[0][0]
        probe = read_series(stem + "_zc_probe.csv")
        px = median(float(r["probe_x_m"]) for t, r in probe if 300 <= t - base <= 600)
        py = median(float(r["probe_y_m"]) for t, r in probe if 300 <= t - base <= 600)
        span = np.arange(base, base + 7200.0, 0.1)
        z = elevation(comps, span, px, py)
        step = 600  # 60 s hop
        win = 3000  # 300 s at 0.1 s
        vals, sigmas, nwaves = [], [], []
        for start in range(0, span.size - win, step):
            seg = z[start:start + win]
            h, n = h13_from_series(seg, 0.1)
            if h:
                vals.append(h)
                sigmas.append(4.0 * float(np.std(seg)))
                nwaves.append(n)
        mean_v = statistics.mean(vals)
        std_pct = 100.0 * statistics.stdev(vals) / mean_v
        ordered = sorted(vals)
        p5 = 100.0 * (ordered[int(0.05 * len(ordered))] / mean_v - 1.0)
        p95 = 100.0 * (ordered[int(0.95 * len(ordered))] / mean_v - 1.0)
        ratio = statistics.mean(h / s for h, s in zip(vals, sigmas))
        print(f"{cell:5s} {seed:4d} {mean_v:9.4f} {std_pct:7.2f} "
              f"{p5:7.2f} {p95:7.2f} {ratio:14.3f} {statistics.median(nwaves):11.0f}")
    return rows


def main(argv):
    if not argv:
        print(__doc__)
        return 2
    decompose(argv[0])
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
