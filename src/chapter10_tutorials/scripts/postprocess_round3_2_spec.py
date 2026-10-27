#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""R3.2 扩展精度分析（R2.9 口径）：分频段有义波高、双谱峰周期、Tm 双口径、浪向。

- 谱源 probe_grid_spectrum.csv（echo-p）：行尾数值 = [freqs×nf, S×nf]（nf 见 dim0.size）；
  窗内各行插值到公共轴后取中位谱。
- 分频段（R2.9 口径）：涌浪带 0.035–0.070 Hz、风浪带 0.070–0.30 Hz。
- 真值：Hs_total=4.0，frac2=0.35 → Hs_swell=4√0.35=2.366、Hs_wind=4√0.65=3.224；
  Tp_wind=10.2s、Tp_swell=20.4s；浪向 45°。
- 浪向：grad_dir（原始点云梯度，本轮唯一有效口径；probe_dir 全空记录为遗留）。

输出：wave_eval/r32_spec_metrics.csv + 8 图到报告目录。
"""
import csv
import glob
import math
import os
import sys

import numpy as np
import matplotlib
matplotlib.use("Agg")
import r31_plot_style  # noqa: F401  中文字体样式（须在 pyplot 之前）
import matplotlib.pyplot as plt

WIN_LO, WIN_HI = 330.0, 620.0
import glob as _g
_cands = sorted(_g.glob(os.path.join(OUTDIR if "OUTDIR" in dir() else "/home/ouc/catkin_ws/wave_eval", "r32_*_manifest.csv")), key=os.path.getmtime)
assert _cands, "无 r32_*_manifest.csv"
PFX = os.path.basename(_cands[-1])[:-len("_manifest.csv")]

OUTDIR = "/home/ouc/catkin_ws/wave_eval"
REPDIR = "/home/ouc/catkin_ws/src/docs/report/202619_round31_hole_count"
REPDIR = "/home/ouc/catkin_ws/src/docs/report/20261020_round32_hole_count"
HS_WIND_TRUE = 4.0 * math.sqrt(0.65)
HS_SWELL_TRUE = 4.0 * math.sqrt(0.35)
TP_WIND_TRUE = 10.2
TP_SWELL_TRUE = 20.4
DIR_TRUE = 45.0
F_SWELL = (0.035, 0.070)
F_WIND = (0.070, 0.30)
F_ALL = (0.03, 0.50)
COMMON = np.arange(0.03, 0.5001, 0.002)

CELLS = ["m0", "rn1", "rn2", "rn4", "rn8", "wm1", "wm2", "wm4",
         "mix11", "mix22", "mix42", "mix24", "mix44"]


def arm_of(cell):
    if cell == "m0":
        return "base"
    if cell.startswith("rn"):
        return "A"
    if cell.startswith("wm"):
        return "B"
    return "C"


def read_timing_dose(path, lo=WIN_LO, hi=WIN_HI):
    vals, t0 = [], None
    with open(path) as f:
        for line in f:
            p = line.rstrip("\n").split(",")
            if len(p) < 9:
                continue
            try:
                t = int(p[0])
                float(p[-1])
            except ValueError:
                continue
            if t0 is None:
                t0 = t
            if lo <= (t - t0) / 1e9 <= hi:
                vals.append(float(p[-1]))
    return float(np.median(vals)) if vals else float("nan")


def read_median_spectrum(path, lo=WIN_LO, hi=WIN_HI):
    """窗内各行谱插值到公共轴后逐频中位。返回 (COMMON, S_med)。"""
    stack = []
    t0 = None
    with open(path) as f:
        for line in f:
            p = line.rstrip("\n").split(",")
            if len(p) < 10:
                continue
            try:
                t = int(p[0])
                nums = [float(x) for x in p[9:]]
            except ValueError:
                continue  # 表头/字段名行
            if t0 is None:
                t0 = t
            t_rel = (t - t0) / 1e9
            if not (lo <= t_rel <= hi):
                continue
            nf = len(nums) // 2
            freqs = np.asarray(nums[:nf])
            S = np.asarray(nums[nf:2 * nf])
            if len(freqs) < 10 or freqs[-1] < COMMON[-1]:
                continue
            stack.append(np.interp(COMMON, freqs, S))
    if not stack:
        return COMMON, None
    return COMMON, np.median(np.stack(stack), axis=0)


def band_stats(freqs, S, band):
    m = (freqs >= band[0]) & (freqs <= band[1])
    f, s = freqs[m], S[m]
    df = np.diff(f)
    df = np.append(df, df[-1] if len(df) else 1e-3)
    m0 = float(np.sum(s * df))
    m1 = float(np.sum(f * s * df))
    f_pk = float(f[np.argmax(s)]) if len(s) else float("nan")
    tp = 1.0 / f_pk if f_pk > 0 else float("nan")  # 频率 → 周期
    hs = 4.0 * math.sqrt(m0) if m0 > 0 else float("nan")
    tm01 = m0 / m1 if m1 > 0 else float("nan")
    return hs, tp, tm01


def read_echo4(path, lo=WIN_HI and WIN_LO, hi=WIN_HI):
    """通用 echo-p 末4值解析。返回 [(t_rel, v0, v1, v2, v3)]。"""
    out = []
    t0 = None
    with open(path) as f:
        for line in f:
            p = line.rstrip("\n").split(",")
            if len(p) < 4:
                continue
            try:
                t = int(p[0])
                tail = [float(x) for x in p[-4:]]
            except ValueError:
                continue
            if t0 is None:
                t0 = t
            out.append(((t - t0) / 1e9, *tail))
    return [r for r in out if lo <= r[0] <= hi]


def med2(pairs):
    vals = [v for t, v in pairs]
    return float(np.median(vals)) if vals else float("nan")


def main():
    os.makedirs(REPDIR, exist_ok=True)
    rows = []
    for cell in CELLS:
        base = os.path.join(OUTDIR, "%s_%s" % (PFX, cell))
        dose = read_timing_dose(base + "_timing.csv")
        freqs, S = read_median_spectrum(base + "_probe_grid_spectrum.csv")
        if S is None:
            print("skip(无谱):", cell)
            continue
        hs_w, tp_w, _ = band_stats(freqs, S, F_WIND)
        hs_s, tp_s, _ = band_stats(freqs, S, F_SWELL)
        _, _, tm01 = band_stats(freqs, S, F_ALL)
        # Tm_zc / probe 行尾值：probe_grid 行尾5值 [Hm0,Tp,Tm_zc,n_used,n_total]
        pg = read_echo4.__wrapped__(base + "_probe_grid.csv") if False else None
        tmzc_pairs, conf_pairs, gdir_pairs = [], [], []
        with open(base + "_probe_grid.csv") as f:
            t0 = None
            for line in f:
                p = line.rstrip("\n").split(",")
                if len(p) < 5:
                    continue
                try:
                    t = int(p[0])
                    tail = [float(x) for x in p[-5:]]
                except ValueError:
                    continue
                if t0 is None:
                    t0 = t
                t_rel = (t - t0) / 1e9
                if WIN_LO <= t_rel <= WIN_HI:
                    tmzc_pairs.append((t_rel, tail[-3]))
        with open(base + "_grad_dir.csv") as f:
            t0 = None
            for line in f:
                p = line.rstrip("\n").split(",")
                if len(p) < 4:
                    continue
                try:
                    t = int(p[0])
                    tail = [float(x) for x in p[-4:]]
                except ValueError:
                    continue
                if t0 is None:
                    t0 = t
                t_rel = (t - t0) / 1e9
                if WIN_LO <= t_rel <= WIN_HI:
                    gdir_pairs.append((t_rel, tail[0]))
                    conf_pairs.append((t_rel, tail[1]))
        rows.append({
            "cell": cell, "n_random": int(cell[2]) if cell.startswith("rn") else
            (0 if not cell.startswith("mix") else int(cell[3])),
            "n_wander": int(cell[2]) if cell.startswith("wm") else
            (0 if not cell.startswith("mix") else int(cell[4])),
            "dose_points": dose,
            "hs_wind": hs_w, "hs_swell": hs_s,
            "tp_wind": tp_w, "tp_swell": tp_s, "tm01": tm01,
            "tm_zc": med2(tmzc_pairs),
            "grad_dir": med2(gdir_pairs), "grad_conf": med2(conf_pairs),
            "_arm": arm_of(cell),
        })
    # m0 自比参考
    ref = next((r for r in rows if r["cell"] == "m0"), None)
    for r in rows:
        for k, tref in (("tm01", ref["tm01"] if ref else None),):
            r[k + "_err_pct"] = (r[k] - tref) / tref * 100 if (tref and math.isfinite(r[k])) else float("nan")
        r["tm_zc_err_pct"] = (r["tm_zc"] - ref["tm_zc"]) / ref["tm_zc"] * 100 if (ref and math.isfinite(r["tm_zc"])) else float("nan")
        r["grad_dir_err"] = r["grad_dir"] - DIR_TRUE if math.isfinite(r["grad_dir"]) else float("nan")

    keys = ["cell", "n_random", "n_wander", "dose_points", "hs_wind", "hs_swell",
            "tp_wind", "tp_swell", "tm01", "tm01_err_pct", "tm_zc", "tm_zc_err_pct",
            "grad_dir", "grad_dir_err", "grad_conf"]
    with open(os.path.join(OUTDIR, "r32_spec_metrics.csv"), "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=keys)
        w.writeheader()
        for r in rows:
            w.writerow({k: r.get(k) for k in keys})

    # ── 画图 ──
    colors = {"A": "tab:blue", "B": "tab:red", "C": "tab:green", "base": "k"}

    def draw(ax, key, title, ylabel, truth=None, ref0=None, xlabel="剂量 = 每帧有效点（330–620s 中位）"):
        for r in rows:
            v = r.get(key, float("nan"))
            if not math.isfinite(v):
                continue
            ax.scatter(r["dose_points"], v, c=colors[r["_arm"]], s=52, zorder=3)
            ax.annotate(r["cell"], (r["dose_points"], v), fontsize=7,
                        xytext=(3, 3), textcoords="offset points")
        if truth is not None:
            ax.axhline(truth, color="seagreen", ls="--", lw=1, label="真值 %.2f" % truth)
        if ref0 is not None:
            ax.axhline(ref0, color="gray", ls=":", lw=1, label="m0 参考 %.2f" % ref0)
        ax.set_xlabel(xlabel)
        ax.set_ylabel(ylabel)
        ax.set_title(title, fontsize=10)
        ax.grid(alpha=0.3)
        if truth is not None or ref0 is not None:
            ax.legend(fontsize=7)

    def save(fig, name):
        fig.tight_layout()
        fig.savefig(os.path.join(REPDIR, name), dpi=140)
        plt.close(fig)

    fig, ax = plt.subplots(figsize=(7, 4.2))
    draw(ax, "hs_wind", "风浪分量有义波高 Hs_wind（带 0.070–0.30Hz）", "Hs_wind (m)", truth=HS_WIND_TRUE)
    save(fig, "fig_r32_hs_wind_vs_dose.png")

    fig, ax = plt.subplots(figsize=(7, 4.2))
    draw(ax, "hs_swell", "涌浪分量有义波高 Hs_swell（带 0.035–0.070Hz）", "Hs_swell (m)", truth=HS_SWELL_TRUE)
    save(fig, "fig_r32_hs_swell_vs_dose.png")

    fig, ax = plt.subplots(figsize=(7, 4.2))
    draw(ax, "tm_zc", "上跨零点平均周期 Tm_zc（误差 vs m0 参考线）", "Tm_zc (s)", ref0=ref["tm_zc"])
    save(fig, "fig_r32_tm_zc_vs_dose.png")

    fig, ax = plt.subplots(figsize=(7, 4.2))
    draw(ax, "tm01", "谱平均周期 Tm01（m0/m1，全带 0.03–0.5Hz）", "Tm01 (s)", ref0=ref["tm01"])
    save(fig, "fig_r32_tm01_vs_dose.png")

    fig, ax = plt.subplots(figsize=(7, 4.2))
    draw(ax, "tp_wind", "风浪谱峰周期 Tp_wind（带内 argmax）", "Tp_wind (s)", truth=TP_WIND_TRUE)
    save(fig, "fig_r32_tp_wind_vs_dose.png")

    fig, ax = plt.subplots(figsize=(7, 4.2))
    draw(ax, "tp_swell", "涌浪谱峰周期 Tp_swell（带内 argmax）", "Tp_swell (s)", truth=TP_SWELL_TRUE)
    save(fig, "fig_r32_tp_swell_vs_dose.png")

    fig, ax = plt.subplots(figsize=(7, 4.2))
    draw(ax, "grad_dir", "梯度浪向（原始点云，probe_dir 本轮无发布）", "浪向 (°)", truth=DIR_TRUE)
    save(fig, "fig_r32_graddir_vs_dose.png")

    # 2×2 总览
    fig, axes = plt.subplots(2, 2, figsize=(11, 8))
    draw(axes[0][0], "hs_wind", "Hs_wind vs 剂量", "Hs_wind (m)", truth=HS_WIND_TRUE)
    draw(axes[0][1], "hs_swell", "Hs_swell vs 剂量", "Hs_swell (m)", truth=HS_SWELL_TRUE)
    draw(axes[1][0], "tp_wind", "Tp_wind vs 剂量", "Tp_wind (s)", truth=TP_WIND_TRUE)
    draw(axes[1][1], "tp_swell", "Tp_swell vs 剂量", "Tp_swell (s)", truth=TP_SWELL_TRUE)
    fig.suptitle("R3.2 分频段波高与双谱峰周期（剂量-响应）", fontsize=12)
    save(fig, "fig_r32_spec_overview_2x2.png")

    print("SPEC 分析完成：%d 格" % len(rows))
    for r in rows:
        print("%-6s dose=%5.1f Hs_w=%.2f Hs_s=%.2f Tp_w=%5.2f Tp_s=%5.2f "
              "Tm01=%5.2f(%+.1f%%) Tmzc=%5.2f(%+.1f%%) gdir=%5.1f conf=%.2f"
              % (r["cell"], r["dose_points"], r["hs_wind"], r["hs_swell"],
                 r["tp_wind"], r["tp_swell"], r["tm01"], r["tm01_err_pct"],
                 r["tm_zc"], r["tm_zc_err_pct"], r["grad_dir"], r["grad_conf"]))


if __name__ == "__main__":
    main()
