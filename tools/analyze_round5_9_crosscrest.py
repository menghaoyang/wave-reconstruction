#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""R5.9 B9 分析器：跨谱型（长峰/短峰）多口径精度表 + 配对差置信区间。

口径（spec §2）：
  波高 5：4σ / SIG / 上跨零点 / 集合谱 Hm0 / LSE 谱 Hm0
  周期 2：集合谱双峰、LSE 谱双峰
  浪向 3：LSE 主浪向、探针阵列、梯度（mod 180）

用法:
  python3 tools/analyze_round5_9_crosscrest.py <prefix> [--win 300 600] [--stride 30]
"""
import argparse
import csv
import glob
import math
import os
import re
import statistics
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from wave_truth import (circular_diff, dense_area_h13, dense_area_sigma4,  # noqa: E402
                        dense_probe_h13, true_dual_peaks)

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
EVAL = os.path.join(ROOT, "wave_eval")

T95 = {1: 12.706204736, 2: 4.302652730, 3: 3.182446305, 4: 2.776445105,
       5: 2.570581836, 6: 2.446911851, 7: 2.364624252, 8: 2.306004135,
       9: 2.262157163, 10: 2.228138852}

# 波高口径：SIG（/wave/params_sig）实测恒为逐帧空间偏差的 RMS（0.26 vs 真值 4.0，
# 历史 R3.7 也是 0.072 vs 0.5），不是波高口径，本轮不列入。
CALIBERS_HS = ("hs4sigma", "tdsig", "zc", "ens_hm0", "lse_hm0")
CALIBERS_DIR = ("lse", "probe", "grad")
CELL_HS = {"h40": 4.0, "h30": 3.0, "h20": 2.0, "h10": 1.0, "h05": 0.5}
GRID = {"h40": (-3.0, 3.0), "h30": (-3.0, 3.0), "h20": (-3.0, 3.0),
        "h10": (-3.0, 3.0), "h05": (-3.0, 3.0)}


def read_echo(path):
    """rostopic echo -p 文件 → [(t_grid, [values])]；%time 列同时保留。"""
    if not os.path.exists(path):
        return []
    with open(path, encoding="utf-8", errors="ignore") as fh:
        lines = [line.rstrip("\n").split(",") for line in fh if line.strip()]
    if len(lines) < 3:
        return []
    count = sum(1 for name in lines[0] if re.fullmatch(r"field\.data\d+", name))
    rows = []
    for row in lines[2:]:
        if len(row) < count + 1:
            continue
        try:
            rows.append((float(row[0]) / 1e9, [float(v) for v in row[-count:]]))
        except ValueError:
            continue
    return rows


def read_series(path):
    if not os.path.exists(path):
        return []
    out = []
    try:
        with open(path, "r", encoding="utf-8", errors="ignore") as fh:
            text = fh.read().replace("\x00", "")
        reader = csv.DictReader(text.splitlines())
        for row in reader:
            try:
                out.append((float(row["t_sec"]), row))
            except (ValueError, KeyError, TypeError):
                continue
    except (OSError, csv.Error):
        return out
    return out


def read_components(path):
    rows = read_echo(path)
    if not rows:
        return None
    values = rows[0][1]
    if len(values) % 5:
        return None
    return [tuple(float(v) for v in values[i:i + 5]) for i in range(0, len(values), 5)]


def parse_prefix(path):
    """从文件名解析 (seed, tag, rate, variant)。"""
    m = re.search(r"_s(\d+)_(h\d\d[LS])_f(\d+)_([A-Z0-9]+)_series\.csv$", os.path.basename(path))
    if not m:
        return None
    return int(m.group(1)), m.group(2), int(m.group(3)), m.group(4)


def crest_of(tag):
    return "short" if tag.endswith("S") else "long"


def sample_at(series, target, tol=2.0):
    if not series:
        return None
    t, row = min(series, key=lambda item: abs(item[0] - target))
    if abs(t - target) > tol:
        return None
    return row


def median_of(rows, key):
    vals = []
    for row in rows:
        try:
            v = float(row[key])
        except (KeyError, ValueError):
            continue
        if math.isfinite(v):
            vals.append(v)
    return statistics.median(vals) if vals else float("nan")


def echo_sim_values(rows, index, sim_lo, sim_hi, sim_t0, sim_t1):
    """回放 CSV 只有墙钟 %time。用整段墙钟跨度线性映射到仿真时间后按窗筛选。

    同一格的所有 CSV 覆盖同一录制区间（echo 与 CSV logger 同时启动），
    因此该线性映射的误差仅来自时钟漂移（可忽略）。
    """
    if not rows:
        return []
    w0, w1 = rows[0][0], rows[-1][0]
    span = w1 - w0
    out = []
    for wall, vals in rows:
        if len(vals) <= index:
            continue
        sim = sim_t0 if span <= 0 else sim_t0 + (wall - w0) / span * (sim_t1 - sim_t0)
        if sim_lo <= sim <= sim_hi and math.isfinite(vals[index]):
            out.append(vals[index])
    return out


def median_echo_window(rows, index, lo, hi, sim_t0=None, sim_t1=None):
    vals = echo_sim_values(rows, index, lo, hi, sim_t0, sim_t1)
    return statistics.median(vals) if vals else float("nan")


def ci95(values):
    vals = [v for v in values if math.isfinite(v)]
    if not vals:
        return (float("nan"), float("nan"), float("nan"), 0)
    if len(vals) == 1:
        return (vals[0], float("nan"), float("nan"), 1)
    mean = statistics.mean(vals)
    sd = statistics.stdev(vals)
    tcrit = T95.get(len(vals) - 1, T95[10])
    half = tcrit * sd / math.sqrt(len(vals))
    return mean, mean - half, mean + half, len(vals)


def analyze_cell(prefix_path, lo, hi, stride):
    parsed = parse_prefix(prefix_path)
    if parsed is None:
        return None
    seed, tag, rate, variant = parsed
    cell = tag[:3]
    crest = crest_of(tag)
    base = prefix_path[:-len("_series.csv")]

    series = read_series(prefix_path)
    comps = read_components(base + "_gen_components.csv")
    if not series or not comps:
        print(f"MISSING inputs for {os.path.basename(base)}")
        return None
    comps = [c for c in comps if c[1] > 0 and c[2] > 0]
    sim_t0, sim_t1 = float(series[0][0]), float(series[-1][0])

    lse = read_echo(base + "_lse_spectrum.csv")
    probe = read_echo(base + "_probe_dir.csv")
    grad = read_echo(base + "_grad_dir.csv")
    dual = read_echo(base + "_params_tp_dual.csv")
    grid = read_echo(base + "_probe_grid.csv")

    records = []
    target = lo + stride
    while target <= hi:
        row = sample_at(series, target)
        if row is None:
            target += stride
            continue
        x_lo, x_hi = GRID[cell]
        # ZC 融合真值：逐探针算 H1/3 再取中位，与估计器 zc_h13_m 的算子顺序一致。
        # 旧实现用“先空间中位、后 H1/3”，R5.11 已证明该算子随孔径变化，会在 h05
        # 短峰上伪造 +15~+24% 的“误差”，不能作为 ZC 的判据。
        truth_h13 = dense_probe_h13(comps, target, x_min=x_lo, x_max=x_hi,
                                    y_min=x_lo, y_max=x_hi, grid_n=5)
        truth_area_h13 = dense_area_h13(comps, target, x_min=x_lo, x_max=x_hi,
                                        y_min=x_lo, y_max=x_hi, grid_n=5)
        truth_m0 = dense_area_sigma4(comps, target, x_min=x_lo, x_max=x_hi,
                                     y_min=x_lo, y_max=x_hi, grid_n=5)
        records.append((row, truth_h13, truth_m0, truth_area_h13))
        target += stride

    if not records:
        return None

    # 真值索引：0 = 逐探针 H1/3（匹配 ZC 融合），1 = 4σ/m0，2 = 面积中位 H1/3（旧口径）
    def rel(row_key, truth_index):
        vals = []
        for row, t13, tm0, tarea in records:
            try:
                est = float(row[row_key])
            except (KeyError, ValueError):
                continue
            truth = (t13, tm0, tarea)[truth_index]
            if math.isfinite(est) and truth and truth > 0:
                vals.append(100.0 * (est / truth - 1.0))
        return statistics.median(vals) if vals else float("nan")

    hs_errors = {
        "hs4sigma": rel("hs_4sigma_ts_m", 1),
        # 时域 SIG：Hs = 4·A_sig/1.4991，1.4991 由半正态上三分位条件期望解析给出，
        # 因此它估计的是 4σ（谱矩量），真值取 m0 口径（index 1），与 R3.8 表 3 一致。
        # 旧字段 sig_hs_m 因帧内空间均值作幅度参考而失效，正口径是 hs_tdsig_m。
        "tdsig": rel("hs_tdsig_m", 1),
        "zc": rel("zc_h13_m", 0),
        "ens_hm0": median_echo_window(grid, 0, lo, hi, sim_t0, sim_t1),
    }
    ens = hs_errors.pop("ens_hm0")
    truth_m0_med = statistics.median([t for _, _, t, _ in records if t])
    hs_errors["ens_hm0"] = 100.0 * (ens / truth_m0_med - 1.0) if math.isfinite(ens) else float("nan")

    lse_hm0 = median_echo_window(lse, 2, lo, hi, sim_t0, sim_t1)
    hs_errors["lse_hm0"] = 100.0 * (lse_hm0 / truth_m0_med - 1.0) if math.isfinite(lse_hm0) else float("nan")
    # 旧面积真值下的 ZC 误差，用于量化“真值算子”本身的贡献
    hs_errors["zc_area_truth"] = rel("zc_h13_m", 2)

    tp1_true, tp2_true = true_dual_peaks(CELL_HS[cell])
    tp_ens = (median_echo_window(dual, 0, lo, hi, sim_t0, sim_t1),
              median_echo_window(dual, 1, lo, hi, sim_t0, sim_t1))
    tp_lse = (median_echo_window(lse, 8, lo, hi, sim_t0, sim_t1),
              median_echo_window(lse, 9, lo, hi, sim_t0, sim_t1))
    tp_err = {
        "ens_wind": abs(tp_ens[0] - tp1_true), "ens_swell": abs(tp_ens[1] - tp2_true),
        "lse_wind": abs(tp_lse[0] - tp1_true), "lse_swell": abs(tp_lse[1] - tp2_true),
    }

    dir_err = {
        "lse": abs(circular_diff(median_echo_window(lse, 0, lo, hi, sim_t0, sim_t1), 45.0)),
        "probe": abs(circular_diff(median_echo_window(probe, 0, lo, hi, sim_t0, sim_t1), 45.0)),
        "grad": abs(circular_diff(median_echo_window(grad, 0, lo, hi, sim_t0, sim_t1),
                                   45.0, period=180.0)),
    }
    span = hi - lo
    valid = {
        "lse": len(echo_sim_values(lse, 0, lo, hi, sim_t0, sim_t1)) / max(1.0, span / 20.0),
        "probe": len(echo_sim_values(probe, 0, lo, hi, sim_t0, sim_t1)) / max(1.0, span / 5.0),
        "grad": len(echo_sim_values(grad, 0, lo, hi, sim_t0, sim_t1)) / max(1.0, span / 5.0),
    }
    return dict(seed=seed, tag=tag, cell=cell, crest=crest, rate=rate, variant=variant,
                hs=hs_errors, tp=tp_err, dir=dir_err, valid=valid)


def print_table(rows, crest):
    sub = [r for r in rows if r["crest"] == crest]
    print(f"\n=== {crest} crest: wave height relative error (%) ===")
    print("cell  caliber      n  mean    CI_low  CI_high  pass5%")
    for cell in sorted({r["cell"] for r in sub}):
        for cal in CALIBERS_HS:
            vals = [r["hs"][cal] for r in sub if r["cell"] == cell]
            mean, lo_, hi_, n = ci95(vals)
            ok = math.isfinite(lo_) and lo_ >= -5.0 and hi_ <= 5.0
            if math.isfinite(mean):
                print(f"{cell:4s}  {cal:11s} {n:3d} {mean:7.2f} {lo_:7.2f} {hi_:8.2f}  {ok}")
    print(f"\n=== {crest} crest: period abs error (s) & direction abs error (deg) ===")
    print("cell  metric        n  mean")
    for cell in sorted({r["cell"] for r in sub}):
        for key in ("ens_wind", "ens_swell", "lse_wind", "lse_swell"):
            vals = [r["tp"][key] for r in sub if r["cell"] == cell]
            mean, _, _, n = ci95(vals)
            if math.isfinite(mean):
                print(f"{cell:4s}  Tp_{key:10s} {n:3d} {mean:6.2f}")
        for key in CALIBERS_DIR:
            vals = [r["dir"][key] for r in sub if r["cell"] == cell]
            mean, _, _, n = ci95(vals)
            if math.isfinite(mean):
                print(f"{cell:4s}  dir_{key:9s} {n:3d} {mean:6.2f}")


def print_paired(rows):
    print("\n=== short − long paired deltas (same cell & seed) ===")
    print("cell  caliber      n  mean_pp  CI_low  CI_high")
    by_key = {(r["cell"], r["crest"], r["seed"]): r for r in rows}
    for cell in sorted({r["cell"] for r in rows}):
        seeds = sorted({r["seed"] for r in rows if r["cell"] == cell})
        for cal in CALIBERS_HS:
            deltas = []
            for seed in seeds:
                a = by_key.get((cell, "short", seed))
                b = by_key.get((cell, "long", seed))
                if not a or not b:
                    continue
                va, vb = a["hs"][cal], b["hs"][cal]
                if math.isfinite(va) and math.isfinite(vb):
                    deltas.append(va - vb)
            mean, lo_, hi_, n = ci95(deltas)
            if math.isfinite(mean):
                print(f"{cell:4s}  {cal:11s} {n:3d} {mean:8.2f} {lo_:7.2f} {hi_:8.2f}")


def print_zc_truth_sensitivity(rows):
    """同一 ZC 估计，仅换真值算子时的误差差（pp）——量化真值定义带来的表观偏差。"""
    print("\n=== ZC: fused-probe truth vs area-median truth (%) ===")
    print("cell crest  fused  area   delta_pp")
    for cell in sorted({r["cell"] for r in rows}):
        for crest in ("long", "short"):
            sub = [r for r in rows if r["cell"] == cell and r["crest"] == crest]
            if not sub:
                continue
            fused = statistics.median([r["hs"]["zc"] for r in sub])
            area = statistics.median([r["hs"]["zc_area_truth"] for r in sub])
            print(f"{cell:4s} {crest:5s}  {fused:6.2f} {area:6.2f} {area - fused:8.2f}")


def print_valid(rows):
    print("\n=== direction valid rate (published / expected) ===")
    print("cell crest  lse   probe  grad")
    for cell in sorted({r["cell"] for r in rows}):
        for crest in ("long", "short"):
            sub = [r for r in rows if r["cell"] == cell and r["crest"] == crest]
            if not sub:
                continue
            agg = {k: statistics.mean([r["valid"][k] for r in sub]) for k in CALIBERS_DIR}
            print(f"{cell:4s} {crest:5s}  {agg['lse']:.2f}  {agg['probe']:.2f}  {agg['grad']:.2f}")


def main(argv):
    ap = argparse.ArgumentParser()
    ap.add_argument("prefix")
    ap.add_argument("--also", action="append", default=[],
                    help="额外的 RUN_PREFIX，可重复（用于合并两批数据）")
    ap.add_argument("--win", nargs=2, type=float, default=[300.0, 600.0])
    ap.add_argument("--stride", type=float, default=30.0)
    args = ap.parse_args(argv)

    prefixes = [args.prefix] + list(args.also)
    files = []
    for pre in prefixes:
        files.extend(glob.glob(os.path.join(EVAL, f"{pre}_*_series.csv")))
    files = sorted(set(files))
    if not files:
        print(f"no cells matched {args.prefix}")
        return 2
    rows = [r for r in (analyze_cell(f, args.win[0], args.win[1], args.stride) for f in files) if r]
    print(f"cells analyzed: {len(rows)}  window [{args.win[0]:.0f},{args.win[1]:.0f}] stride {args.stride:.0f} s")
    for crest in ("long", "short"):
        if any(r["crest"] == crest for r in rows):
            print_table(rows, crest)
    print_paired(rows)
    print_zc_truth_sensitivity(rows)
    print_valid(rows)
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
