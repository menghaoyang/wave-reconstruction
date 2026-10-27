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
_cands = sorted(_g.glob(os.path.join(OUTDIR if "OUTDIR" in dir() else "/home/ouc/catkin_ws/wave_eval", "r34_*_manifest.csv")), key=os.path.getmtime)
assert _cands, "无 r34_*_manifest.csv"
PFX = os.path.basename(_cands[-1])[:-len("_manifest.csv")]

OUT = "/home/ouc/catkin_ws/wave_eval"
REPDIR = "/home/ouc/catkin_ws/src/docs/report/20261022_round34_hssweep_probe1"
LO, HI = 330.0, 620.0
CELLS = ["h40", "h30", "h20", "h10", "h05"]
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

with open(os.path.join(OUT, "r34_four_hs_metrics.csv"), "w", newline="") as f:
    w = csv.DictWriter(f, fieldnames=["cell", "four_sigma", "tdsig", "spec_hm0", "zc_h13"])
    w.writeheader()
    for r in rows:
        w.writerow({k: r.get(k) for k in ("cell", "four_sigma", "tdsig", "spec_hm0", "zc_h13")})

HS_OF = {"h40": 4.0, "h30": 3.0, "h20": 2.0, "h10": 1.0, "h05": 0.5}


def err_pct(v, hs):
    return (v - hs) / hs * 100.0 if math.isfinite(v) else float("nan")


print("逐格四口径（误差% 相对真值）：")
print("%-6s %6s %14s %14s %14s %14s" % ("cell", "Hs", "4σ_ts", "tdsig", "谱Hm0", "zc_h13"))
for r in rows:
    hs = HS_OF[r["cell"]]
    print("%-6s %6.1f %7.3f(%+5.1f) %7.3f(%+5.1f) %7.3f(%+5.1f) %7.3f(%+5.1f)" % (
        r["cell"], hs,
        r["four_sigma"], err_pct(r["four_sigma"], hs),
        r["tdsig"], err_pct(r["tdsig"], hs),
        r["spec_hm0"], err_pct(r["spec_hm0"], hs),
        r["zc_h13"], err_pct(r["zc_h13"], hs)))

# ── 图 A：四口径误差% vs 真值 Hs（R3.4 核心曲线）──
fig, axes = plt.subplots(2, 2, figsize=(11, 7.5), sharex=True)
panels = [("four_sigma", "时域 4σ（hs_4sigma_ts_m）"),
          ("tdsig", "时域 SIG（hs_tdsig_m）"),
          ("spec_hm0", "集合谱 Hm0（probe_grid 谱积分）"),
          ("zc_h13", "ZC H1/3（上跨零点 top-1/3）")]
hs_list = [HS_OF[c] for c in CELLS]
for ax, (key, title) in zip(axes.flat, panels):
    ys = [err_pct(r[key], HS_OF[r["cell"]]) for r in rows]
    ax.plot(hs_list, ys, "o-", lw=1.5, zorder=3)
    for x_, y_, r_ in zip(hs_list, ys, rows):
        if math.isfinite(y_):
            ax.annotate(r_["cell"], (x_, y_), fontsize=7, xytext=(3, 4),
                        textcoords="offset points")
    ax.axhline(0, color="seagreen", ls="--", lw=1.2)
    ax.set_title(title, fontsize=10)
    ax.set_ylabel("误差 %")
    ax.grid(alpha=0.3)
for ax in axes[1]:
    ax.set_xlabel("真值 Hs (m)")
fig.suptitle("R3.4 四口径有义波高误差 vs 真值 Hs（2×2 视场 / 单探针，绝对误差并列见 CSV）", fontsize=11)
fig.tight_layout()
fig.savefig(os.path.join(REPDIR, "fig_r34_four_hs_vs_dose.png"), dpi=140)
plt.close(fig)
print("saved fig_r34_four_hs_vs_dose.png")

# ── 图 B：四口径误差% 按格分组条形 ──
fig, ax = plt.subplots(figsize=(10, 4.5))
x = np.arange(len(CELLS))
w = 0.2
for i, (key, lab) in enumerate((("four_sigma", "时域4σ"), ("tdsig", "时域SIG"),
                                ("spec_hm0", "集合谱Hm0"), ("zc_h13", "ZC H1/3"))):
    ys = [err_pct(r[key], HS_OF[r["cell"]]) for r in rows]
    ys = [y if math.isfinite(y) else 0.0 for y in ys]
    ax.bar(x + (i - 1.5) * w, ys, w, label=lab)
ax.set_xticks(x)
ax.set_xticklabels(["%s(Hs=%.1f)" % (c, HS_OF[c]) for c in CELLS], fontsize=8)
ax.axhline(0, color="k", lw=0.8)
ax.axhline(-10, color="orange", ls="--", lw=1, label="−10% 参考线")
ax.set_ylabel("误差 %（相对真值）")
ax.set_title("R3.4 四口径有义波高误差 vs 海况（分组条形）")
ax.grid(alpha=0.3, axis="y")
ax.legend(fontsize=8, ncol=5)
fig.tight_layout()
fig.savefig(os.path.join(REPDIR, "fig_r34_four_hs_net_hurt.png"), dpi=140)
plt.close(fig)
print("saved fig_r34_four_hs_net_hurt.png")

