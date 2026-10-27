#!/usr/bin/env python3
"""双谱峰识别 + 梯度浪向可行性分析（R2.8/R2.9/R2.10）。

双峰：在窗内中位集合谱上分频段取峰（涌浪带 0.035~0.070 Hz、风浪带 0.070~0.30 Hz），
与生成端分量表对照（风浪簇 5.9~13.7s、涌浪簇 17.7~22.7s；名义 Tp1=10.2、Tp2=20.4）。
梯度：grad_dir 时间序列（真值 45/90°）——回答“梯度浪向能识别出浪向吗”。
"""
import csv
import glob
import os
import sys

import numpy as np
import matplotlib
matplotlib.use("Agg")
from matplotlib import font_manager
import matplotlib.pyplot as plt

_REG = {f.name for f in font_manager.fontManager.ttflist}
for _zh in ("Noto Sans CJK SC", "Noto Sans CJK JP", "WenQuanYi Micro Hei"):
    if _zh in _REG:
        plt.rcParams["font.sans-serif"] = [_zh, "DejaVu Sans"]
        plt.rcParams["axes.unicode_minus"] = False
        break

EV = "/home/ouc/catkin_ws/wave_eval"
OUT = "/home/ouc/catkin_ws/src/docs/report/20261018_round29_holes"
WIN_LO, WIN_HI = 330.0, 620.0
TP1, TP2 = 10.2, 20.4
SWELL_BAND = (0.035, 0.070)
WIND_BAND = (0.070, 0.30)

# 生成端分量（seed=42 等能量，与实验一致）
COMP_F = np.array([0.0440, 0.0501, 0.0566, 0.0731, 0.0885, 0.0961, 0.1058,
                   0.1159, 0.1303, 0.1694])
SWELL_COMP = COMP_F[:3]
WIND_COMP = COMP_F[3:]

ROUNDS = {
    "R2.8": ("r28_20261017_014126", [("g0", 5.0), ("g0", 45.0), ("g0", 90.0),
                                     ("g1", 5.0), ("g1", 45.0), ("g1", 90.0),
                                     ("g2", 5.0), ("g2", 45.0), ("g2", 90.0)]),
    "R2.9": ("r29_20261018_171924", [("m0", 5.0), ("m0", 45.0), ("m0", 90.0),
                                     ("m1", 5.0), ("m1", 45.0), ("m1", 90.0),
                                     ("m2", 5.0), ("m2", 45.0), ("m2", 90.0),
                                     ("m3", 5.0), ("m3", 45.0), ("m3", 90.0)]),
    "R2.10": ("r210_20261019_102711", [("m0", 5.0), ("m0", 45.0), ("m0", 90.0),
                                       ("m1", 5.0), ("m1", 45.0), ("m1", 90.0),
                                       ("m2", 5.0), ("m2", 45.0), ("m2", 90.0)]),
}


def spectrum_rows(path):
    raw = list(csv.reader(open(path)))
    li = next((i for i, r in enumerate(raw)
               if any("freq_hz_then_S" in c for c in r)), None)
    if li is None:
        return []
    t0, out = None, []
    for r in raw[li:]:
        try:
            t = float(r[0])
            nf = int(r[3])
        except (ValueError, IndexError):
            continue
        if t > 1e11:
            t /= 1e9
        if t0 is None:
            t0 = t
        rel = t - t0
        if not (WIN_LO <= rel < WIN_HI):
            continue
        try:
            vals = [float(x) for x in r[9:9 + 2 * nf]]
        except (ValueError, IndexError):
            continue
        if len(vals) < 2 * nf:
            continue
        out.append((np.array(vals[:nf]), np.array(vals[nf:2 * nf])))
    return out


def median_spectrum(path):
    rows = spectrum_rows(path)
    if not rows:
        return None, None, 0
    df = float(np.median(np.diff(rows[0][0])))
    fcom = np.arange(df, 1.0 + df / 2, df)
    Smat = np.zeros((len(rows), len(fcom)))
    for i, (ff, SS) in enumerate(rows):
        Smat[i] = np.interp(fcom, ff, SS, left=0.0, right=0.0)
    return fcom, np.nanmedian(Smat, axis=0), len(rows)


def band_peak(f, S, band):
    m = (f >= band[0]) & (f <= band[1])
    if not m.any() or S[m].max() <= 0:
        return float("nan")
    i = np.flatnonzero(m)[int(np.argmax(S[m]))]
    return 1.0 / f[i]


def grad_series(path, lo=WIN_LO, hi=WIN_HI):
    if not os.path.exists(path):
        return []
    raw = list(csv.reader(open(path)))
    li = next((i for i, r in enumerate(raw) if r and r[0][0:1].isdigit()), None)
    if li is None:
        return []
    t0, out = None, []
    for r in raw[li:]:
        try:
            t = float(r[0])
        except ValueError:
            continue
        if t > 1e11:
            t /= 1e9
        if t0 is None:
            t0 = t
        rel = t - t0
        if not (lo <= rel < hi):
            continue
        try:
            out.append((rel, float(r[9]), float(r[10]), float(r[11])))
        except (ValueError, IndexError):
            continue
    return out


def main():
    metrics = []
    sample_spec = {}
    for rid, (prefix, cells) in ROUNDS.items():
        suffix = "_c9" if rid == "R2.10" else ""
        for mode, d in cells:
            cell = f"{prefix}_{mode}_d{int(d)}{suffix}"
            f, S, nrows = median_spectrum(f"{EV}/{cell}_probe_grid_spectrum.csv")
            if S is None:
                print(f"  {rid} {mode} d{int(d)}: 无谱数据")
                continue
            f_sw = band_peak(f, S, SWELL_BAND)
            f_wi = band_peak(f, S, WIND_BAND)
            t_sw = f_sw if np.isfinite(f_sw) and f_sw > 0 else float("nan")
            t_wi = f_wi if np.isfinite(f_wi) and f_wi > 0 else float("nan")
            metrics.append(dict(round=rid, mode=mode, dir=d, cell=cell,
                                t_pk_swell=t_sw, t_pk_wind=t_wi, n_spec=nrows))
            if rid in ("R2.9", "R2.10") and mode == "m0" and d == 45.0:
                sample_spec[(rid, mode)] = (f, S)
            print(f"  {rid} {mode} d{int(d):>3}: 涌浪峰={t_sw:6.2f}s (真20.4) "
                  f"风浪峰={t_wi:6.2f}s (真10.2) n={nrows}")

    # ---- 图 1：双峰识别散点（measured vs nominal）----
    fig, ax = plt.subplots(figsize=(7.6, 6.4))
    colors = {"R2.8": "#2ca02c", "R2.9": "#1f77b4", "R2.10": "#d62728"}
    for rid in ROUNDS:
        rm = [m for m in metrics if m["round"] == rid]
        ax.scatter([TP1] * len(rm), [m["t_pk_wind"] for m in rm], 34,
                   marker="o", color=colors[rid], alpha=0.75,
                   label=f"{rid} 风浪峰" if rid == "R2.8" else None)
        ax.scatter([TP2] * len(rm), [m["t_pk_swell"] for m in rm], 34,
                   marker="s", color=colors[rid], alpha=0.75,
                   label=f"{rid} 涌浪峰" if rid == "R2.8" else None)
    ax.plot([0, 30], [0, 30], "k--", lw=1, label="理想线")
    ax.axvline(TP1, color="#ff7f0e", ls=":", lw=1.2)
    ax.axvline(TP2, color="#ff7f0e", ls="-.", lw=1.2)
    ax.text(TP1 + 0.3, 2.5, f"Tp1={TP1}s", fontsize=9, color="#ff7f0e")
    ax.text(TP2 + 0.3, 2.5, f"Tp2={TP2}s", fontsize=9, color="#ff7f0e")
    ax.set_xlabel("名义峰周期 (s)"); ax.set_ylabel("识别峰周期 (s)")
    ax.set_title("双谱峰识别：分频段取峰 vs 名义双峰（30 格）")
    ax.grid(alpha=0.3); ax.legend(fontsize=8)
    fig.tight_layout()
    p1 = os.path.join(OUT, "fig_dualpeak_scatter.png")
    fig.savefig(p1, dpi=125); plt.close(fig)
    print("saved:", p1)

    # ---- 图 2：样本谱形 + 分量线 + 峰标记（R2.9/R2.10 m0_d45）----
    fig, axes = plt.subplots(1, 2, figsize=(15, 4.8))
    for ax, (rid, mode) in zip(axes, [("R2.9", "m0"), ("R2.10", "m0")]):
        f, S = sample_spec.get((rid, mode), (None, None))
        if f is None:
            continue
        cell_key = [k for k in ROUNDS if k == rid]
        m0 = [m for m in metrics if m["round"] == rid and m["mode"] == "m0" and m["dir"] == 45.0][0]
        ax.plot(f, S, lw=1.2, color="#1f77b4")
        for cf in WIND_COMP:
            ax.axvline(cf, color="#ff7f0e", lw=0.7, alpha=0.6)
        for cf in SWELL_COMP:
            ax.axvline(cf, color="#2ca02c", lw=0.7, alpha=0.6)
        for ff, mk, lb in ((m0["t_pk_wind"], "o", "风浪带峰"),
                           (m0["t_pk_swell"], "s", "涌浪带峰")):
            if np.isfinite(ff):
                fi = 1.0 / ff
                ax.plot([fi], [S[np.argmin(np.abs(f - fi))]], mk, ms=9,
                        color="crimson", zorder=5,
                        label=lb if ax is axes[0] else None)
        ax.axvspan(0.035, 0.070, color="#2ca02c", alpha=0.06)
        ax.axvspan(0.070, 0.30, color="#ff7f0e", alpha=0.06)
        ax.set_xlim(0, 0.45)
        ax.set_xlabel("频率 (Hz)"); ax.set_ylabel("S(f) (m²s)")
        ax.set_title(f"{rid} m0 d45 窗内中位集合谱（竖线=生成端10分量；红点=分频段识别峰）")
        ax.grid(alpha=0.3); ax.legend(fontsize=8)
    fig.tight_layout()
    p2 = os.path.join(OUT, "fig_dualpeak_spectrum.png")
    fig.savefig(p2, dpi=125); plt.close(fig)
    print("saved:", p2)

    # ---- 图 3：梯度浪向可行性（时间序列）----
    fig, axes = plt.subplots(2, 2, figsize=(14, 7))
    cases = [("R2.9", "m0", 45.0, "_"), ("R2.9", "m0", 90.0, "_"),
             ("R2.10", "m0", 45.0, "_c9"), ("R2.10", "m0", 90.0, "_c9")]
    for ax, (rid, mode, d, sfx) in zip(axes.ravel(), cases):
        prefix = ROUNDS[rid][0]
        s = grad_series(f"{EV}/{prefix}_{mode}_d{int(d)}{sfx}_grad_dir.csv")
        if s:
            rel = [x[0] for x in s]; dv = [x[1] for x in s]
            ax.plot(rel, dv, lw=1.0, color="#1f77b4")
        ax.axhline(d, color="r", ls="--", lw=1.2, label=f"真值 {d:.0f}°")
        ax.axhline(d + 180 if d + 180 < 180 else d, color="g", ls=":", lw=0.8)
        ax.set_ylim(-2, 100)
        ax.set_xlabel("时间 (s)"); ax.set_ylabel("梯度浪向 (°, 0~180)")
        ax.set_title(f"{rid} m0 d{int(d)}（窗内 n={len(s)}）")
        ax.grid(alpha=0.3); ax.legend(fontsize=8, loc="upper right")
    fig.suptitle("梯度浪向可行性：真值 45°/90° 下输出恒 ~0-1°（锁死网格 x 轴，9m 与 29m 域均无法识别）",
                 fontsize=12)
    fig.tight_layout(rect=(0, 0, 1, 0.94))
    p3 = os.path.join(OUT, "fig_graddir_feasibility.png")
    fig.savefig(p3, dpi=125); plt.close(fig)
    print("saved:", p3)

    # 汇总统计
    import collections
    ok_w = sum(1 for m in metrics if np.isfinite(m["t_pk_wind"]))
    ok_s = sum(1 for m in metrics if np.isfinite(m["t_pk_swell"]))
    print(f"\n识别率：风浪带峰 {ok_w}/{len(metrics)}  涌浪带峰 {ok_s}/{len(metrics)}")
    wind_e = [m["t_pk_wind"] - TP1 for m in metrics if np.isfinite(m["t_pk_wind"])]
    swell_e = [m["t_pk_swell"] - TP2 for m in metrics if np.isfinite(m["t_pk_swell"])]
    print(f"风浪峰误差: 中位 {np.median(wind_e):+.2f}s  范围 {min(wind_e):+.2f}~{max(wind_e):+.2f}s")
    print(f"涌浪峰误差: 中位 {np.median(swell_e):+.2f}s  范围 {min(swell_e):+.2f}~{max(swell_e):+.2f}s")
    outcsv = os.path.join(OUT, "dualpeak_metrics.csv")
    import json
    with open(outcsv, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(metrics[0].keys()), extrasaction="ignore")
        w.writeheader(); w.writerows(metrics)
    print("csv:", outcsv)


if __name__ == "__main__":
    main()
