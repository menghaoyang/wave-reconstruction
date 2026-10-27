#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""R3.2 四口径有义波高对比：时域4σ / 时域SIG / 集合谱Hm0 / ZC H1/3（+ 分谱峰两分量）。"""
import csv
import math
import os

import numpy as np
import matplotlib
matplotlib.use("Agg")
import r31_plot_style  # noqa: F401  中文字体样式（须在 pyplot 之前）
import matplotlib.pyplot as plt

P = "/home/ouc/catkin_ws/wave_eval"
import glob as _g
_cands = sorted(_g.glob(os.path.join(OUTDIR if "OUTDIR" in dir() else "/home/ouc/catkin_ws/wave_eval", "r32_*_manifest.csv")), key=os.path.getmtime)
assert _cands, "无 r32_*_manifest.csv"
PFX = os.path.basename(_cands[-1])[:-len("_manifest.csv")]

OUT = "/home/ouc/catkin_ws/wave_eval"
REPDIR = "/home/ouc/catkin_ws/src/docs/report/20261020_round32_hole_count"
LO, HI = 330.0, 620.0
CELLS = ["m0", "rn1", "rn2", "rn4", "rn8", "wm1", "wm2", "wm4",
         "mix11", "mix22", "mix42", "mix24", "mix44"]
COLORS = {"A": "tab:blue", "B": "tab:red", "C": "tab:green", "base": "k"}


def arm_of(c):
    return "base" if c == "m0" else ("A" if c.startswith("rn") else ("B" if c.startswith("wm") else "C"))


def win_med_series(path, key, lo=LO, hi=HI):
    vals, t0 = [], None
    with open(path, newline="") as f:
        for x in csv.DictReader(f):
            try:
                t = float(x["t_sec"])
                v = float(x[key])
            except (ValueError, KeyError):
                continue
            if t0 is None:
                t0 = t
            if lo <= t - t0 <= hi and math.isfinite(v):
                vals.append(v)
    return (float(np.median(vals)) if vals else float("nan")), len(vals)


def win_med_echo5(path, idx, lo=LO, hi=HI):
    vals, t0 = [], None
    with open(path) as f:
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
            if lo <= (t - t0) / 1e9 <= hi:
                vals.append(tail[idx])
    return (float(np.median(vals)) if vals else float("nan")), len(vals)


rows = []
for c in CELLS:
    base = os.path.join(P, "%s_%s" % (PFX, c))
    a, _ = win_med_series(base + "_series.csv", "hs_4sigma_ts_m")
    b, _ = win_med_series(base + "_series.csv", "hs_tdsig_m")
    d, _ = win_med_echo5(base + "_probe_grid.csv", 0)   # 集合谱 Hm0
    e, _ = win_med_series(base + "_series.csv", "zc_h13_m")
    rows.append({"cell": c, "four_sigma": a, "tdsig": b, "spec_hm0": d, "zc_h13": e,
                 "_arm": arm_of(c)})

with open(os.path.join(OUT, "r32_four_hs_metrics.csv"), "w", newline="") as f:
    w = csv.DictWriter(f, fieldnames=["cell", "four_sigma", "tdsig", "spec_hm0", "zc_h13"])
    w.writeheader()
    for r in rows:
        w.writerow({k: r.get(k) for k in ("cell", "four_sigma", "tdsig", "spec_hm0", "zc_h13")})

m0 = rows[0]
# m0 基线偏差（真值 4.0）
print("m0 四口径（真值 4.0m）：4σ_ts %.3f(%.1f%%) tdsig %.3f(%.1f%%) 谱Hm0 %.3f(%.1f%%) zc_h13 %.3f(%.1f%%)"
      % (m0["four_sigma"], (m0["four_sigma"]/4-1)*100, m0["tdsig"], (m0["tdsig"]/4-1)*100,
         m0["spec_hm0"], (m0["spec_hm0"]/4-1)*100, m0["zc_h13"], (m0["zc_h13"]/4-1)*100))

# ── 图 A：四口径误差% vs 剂量 ──
dose = {}
with open(os.path.join(OUT, "r32_dose_metrics.csv"), newline="") as f:
    for r in csv.DictReader(f):
        dose[r["cell"]] = float(r["dose_points"])

fig, axes = plt.subplots(2, 2, figsize=(11, 7.5), sharex=True)
panels = [("four_sigma", "时域 4σ（hs_4sigma_ts_m）", 4.0),
          ("tdsig", "时域 SIG（hs_tdsig_m，上尾+半正态换算）", 4.0),
          ("spec_hm0", "集合谱 Hm0（probe_grid 谱积分）", 4.0),
          ("zc_h13", "ZC H1/3（逐波上跨零点 top-1/3 均值）", 4.0)]
for ax, (key, title, truth) in zip(axes.flat, panels):
    for r in rows:
        v = r[key]
        if not math.isfinite(v):
            continue
        ax.scatter(dose[r["cell"]], v, c=COLORS[r["_arm"]], s=52, zorder=3)
        ax.annotate(r["cell"], (dose[r["cell"]], v), fontsize=7, xytext=(3, 3),
                    textcoords="offset points")
    ax.axhline(truth, color="seagreen", ls="--", lw=1.2, label="真值 4.0 m")
    ax.axhline(m0[key], color="gray", ls=":", lw=1, label="m0 = %.2f（基线 %.0f%%）" % (m0[key], (m0[key]/4-1)*100))
    ax.set_title(title, fontsize=10)
    ax.grid(alpha=0.3)
    ax.legend(fontsize=7, loc="lower right")
axes[1][0].set_xlabel("剂量 = 每帧有效点（330–620s 中位）")
axes[1][1].set_xlabel("剂量 = 每帧有效点（330–620s 中位）")
fig.suptitle("R3.2 四口径有义波高 vs 剂量（真值 Hs=4.0m）", fontsize=12)
fig.tight_layout()
fig.savefig(os.path.join(REPDIR, "fig_r32_four_hs_vs_dose.png"), dpi=140)
plt.close(fig)
print("saved fig_r32_four_hs_vs_dose.png")

# ── 图 B：净伤害四口径对比（按格分组条形）──
fig, ax = plt.subplots(figsize=(10, 4.5))
x = np.arange(1, len(CELLS))  # 除 m0
w = 0.2
labels = [c for c in CELLS if c != "m0"]
for i, (key, lab) in enumerate((("four_sigma", "时域4σ"), ("tdsig", "时域SIG"),
                                ("spec_hm0", "集合谱Hm0"), ("zc_h13", "ZC H1/3"))):
    ys = [(r[key] - m0[key]) / 4.0 * 100 for r in rows[1:]]
    ax.bar(x + (i - 1.5) * w, ys, w, label=lab)
ax.set_xticks(x)
ax.set_xticklabels(labels)
ax.axhline(0, color="k", lw=0.8)
ax.axhline(-10, color="orange", ls="--", lw=1, label="可用界 −10pt")
ax.set_xlabel("格")
ax.set_ylabel("净伤害 vs m0（pt，同口径基线相减）")
ax.set_title("四口径有义波高的净伤害对比（同口径相减消除基线偏移）")
ax.grid(alpha=0.3, axis="y")
ax.legend(fontsize=8, ncol=5)
fig.tight_layout()
fig.savefig(os.path.join(REPDIR, "fig_r32_four_hs_net_hurt.png"), dpi=140)
plt.close(fig)
print("saved fig_r32_four_hs_net_hurt.png")

# 数值表
print("\n净伤害（pt，同口径相减）：")
print("%-6s %8s %8s %8s %8s" % ("cell", "4σ_ts", "tdsig", "谱Hm0", "zc_h13"))
for r in rows[1:]:
    print("%-6s %8.1f %8.1f %8.1f %8.1f" % (
        r["cell"], (r["four_sigma"]-m0["four_sigma"])/4*100,
        (r["tdsig"]-m0["tdsig"])/4*100,
        (r["spec_hm0"]-m0["spec_hm0"])/4*100,
        (r["zc_h13"]-m0["zc_h13"])/4*100))
