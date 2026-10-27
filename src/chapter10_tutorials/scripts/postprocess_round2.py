#!/usr/bin/env python3
"""第2轮连续实验后处理：50×50m 波场、10 工况（Hs4.0/0.5 × 浪向5/45/90/135/175）。

输入：wave_eval/round2_<ts>_*.csv；输出：out_dir/ 下四张图 + seastate_stats.csv。
"""

import csv
import json
import math
import os
import sys

import numpy as np

import matplotlib

matplotlib.use("Agg")
from matplotlib import font_manager
import matplotlib.pyplot as plt

_REG = {f.name for f in font_manager.fontManager.ttflist}
for _zh in ("Noto Sans CJK SC", "Noto Sans CJK JP", "WenQuanYi Micro Hei", "AR PL UMing CN"):
    if _zh in _REG:
        plt.rcParams["font.sans-serif"] = [_zh, "DejaVu Sans"]
        plt.rcParams["axes.unicode_minus"] = False
        break

HS = [4.0, 0.5] * 5
DIRS = [5, 45, 90, 135, 175] * 2
DUR, TRANS = 600.0, 60.0
SKIP = 180.0  # 每段跳过的收敛时间
SEG = [(k * (DUR + TRANS), k * (DUR + TRANS) + DUR, HS[k], DIRS[k]) for k in range(10)]


def load_series(p):
    return list(csv.DictReader(open(p)))


def load_echo(p, nvals):
    out = []
    for r in csv.reader(open(p)):
        if len(r) < nvals + 4:
            continue
        try:
            t = float(r[0]) / 1e9
            vals = [float(v) for v in r[-nvals:]]
        except ValueError:
            continue
        out.append((t,) + tuple(vals))
    return out


def f(row, k):
    v = row.get(k, "")
    try:
        x = float(v)
        return x if x == x else float("nan")
    except (TypeError, ValueError):
        return float("nan")


def stats_of(vals, ref):
    v = np.asarray([x for x in vals if np.isfinite(x)])
    r = np.asarray([ref[i] for i, x in enumerate(vals) if np.isfinite(x)])
    if v.size == 0:
        return float("nan"), float("nan"), 0.0
    err = v - r
    return float(v.mean()), float(np.sqrt((err ** 2).mean())), float(v.size)


def wrap180(d):
    return (d + 180.0) % 360.0 - 180.0


def main():
    ev = "/home/ouc/catkin_ws/wave_eval"
    out = "/home/ouc/catkin_ws/src/docs/report/20261011_round2_50m_seastate"
    os.makedirs(out, exist_ok=True)
    pre = "round2_20261011_165213"
    series = load_series(f"{ev}/{pre}_series.csv")
    zc = load_echo(f"{ev}/{pre}_zc_probe.csv", 25)
    grid = load_echo(f"{ev}/{pre}_probe_grid.csv", 5)  # t,Hm0,Tp,Tm,n_used,n_total
    pd_ = load_echo(f"{ev}/{pre}_probe_dir.csv", 7)  # t,dir,taux,tauy,corrx,corry,bx,by
    gd = load_echo(f"{ev}/{pre}_grad_dir.csv", 4)  # t,dir0_180,conf,n,win
    sig = load_echo(f"{ev}/{pre}_params_sig.csv", 4)  # t,Hs_sig,A_sig,tide,npts

    t0 = float(series[0]["t_sec"])
    S = {k: np.array([f(r, k) for r in series]) for k in series[0].keys()}
    ts = np.array([float(r["t_sec"]) for r in series]) - t0

    def seg_mask(lo, hi):
        return (ts >= lo + SKIP) & (ts < hi)

    rows = []
    for lo, hi, hs, dr in SEG:
        m = seg_mask(lo, hi)
        tp_true = 5.1 * math.sqrt(hs)
        zcm = [x for x in zc if lo + SKIP <= x[0] - t0 < hi]
        gm = [x for x in grid if lo + SKIP <= x[0] - t0 < hi]
        pm = [x for x in pd_ if lo + SKIP <= x[0] - t0 < hi]
        gdm = [x for x in gd if lo + SKIP <= x[0] - t0 < hi]
        sg = [x for x in sig if lo + SKIP <= x[0] - t0 < hi]
        r = {
            "seg": f"Hs{hs:.1f}@{dr}deg", "hs_true": hs, "dir_true": dr, "tp_true": tp_true,
            "grid_hm0": float(np.mean([x[1] for x in gm])) if gm else float("nan"),
            "zc_hm0": float(np.nanmean(S["zc_hm0_m"][m])),
            "zc_h13": float(np.nanmean(S["zc_h13_m"][m])),
            "sig_hs": float(np.nanmean(S["sig_hs_m"][m])),
            "grid_tp": float(np.mean([x[2] for x in gm])) if gm else float("nan"),
            "grid_tm": float(np.mean([x[3] for x in gm])) if gm else float("nan"),
            "zc_tp": float(np.nanmean(S["tp_zc_s"][m])),
            "probe_dir": float(np.mean([x[1] for x in pm])) if pm else float("nan"),
            "probe_n": len(pm),
            "grad_dir": float(np.mean([x[1] for x in gdm])) if gdm else float("nan"),
            "grad_conf": float(np.mean([x[2] for x in gdm])) if gdm else float("nan"),
            "tide": float(np.mean([x[3] for x in sg])) if sg else float("nan"),
            "npts": float(np.mean([x[4] for x in sg])) if sg else float("nan"),
        }
        r["grid_hm0_err_pct"] = abs(r["grid_hm0"] - hs) / hs * 100
        r["zc_hm0_err_pct"] = abs(r["zc_hm0"] - hs) / hs * 100
        r["sig_hs_err_pct"] = abs(r["sig_hs"] - hs) / hs * 100
        r["zc_h13_err_pct"] = abs(r["zc_h13"] - hs) / hs * 100
        r["grid_tp_err_s"] = r["grid_tp"] - tp_true
        r["zc_tp_err_s"] = r["zc_tp"] - tp_true
        r["probe_dir_err"] = wrap180(r["probe_dir"] - dr) if np.isfinite(r["probe_dir"]) else float("nan")
        r["grad_dir_err"] = wrap180(r["grad_dir"] - (dr % 180.0)) if np.isfinite(r["grad_dir"]) else float("nan")
        rows.append(r)

    with open(f"{out}/seastate_stats.csv", "w", newline="") as fp:
        w = csv.DictWriter(fp, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)
    json.dump(rows, open(f"{out}/stats.json", "w"), indent=1)

    # ---- 图 1：波高 ----
    fig, ax = plt.subplots(figsize=(12, 5.5))
    total = 10 * (DUR + TRANS)
    xs = np.linspace(0, total, 2400)
    def stair(x):
        k = min(int(x // (DUR + TRANS)), 9)
        return HS[k]
    ax.plot(xs, [stair(x) for x in xs], color="k", lw=2.2, label="真值 Hs")
    ax.plot(ts, S["grid_hm0_m"] if "grid_hm0_m" in S else np.full_like(ts, np.nan), lw=0)  # placeholder
    ax.plot(ts, S["zc_hm0_m"], color="tab:green", lw=1.1, label="ZC Hm0(集合谱融入)")
    ax.plot(ts, S["zc_h13_m"], color="tab:orange", lw=1.0, ls="-.", label="ZC H1/3")
    ax.plot(ts, S["sig_hs_m"], color="tab:purple", lw=0.9, ls=":", label="SIG Hs")
    gt = np.array([x[0] - t0 for x in grid]); gv = np.array([x[1] for x in grid])
    gm2 = gt < total
    ax.plot(gt[gm2], gv[gm2], color="tab:red", lw=1.1, ls="--", label="集合谱 Hm0")
    for lo, hi, hs, dr in SEG:
        ax.axvline(lo, color="0.75", lw=0.6, ls="--")
        ax.axvspan(hi, hi + TRANS, color="0.9")
        ax.text(lo + DUR / 2, 4.35, f"{hs:.1f}m\n{dr}°", ha="center", fontsize=7.5, color="0.3")
    ax.set_xlabel("t (s)"); ax.set_ylabel("Hs (m)")
    ax.set_title("第2轮 波高：真值 vs 重建端各方法（50×50 m 等能量 JONSWAP）")
    ax.legend(fontsize=8, ncol=2); ax.grid(alpha=0.3)
    fig.tight_layout(); fig.savefig(f"{out}/r2_hs.png", dpi=130); plt.close(fig)

    # ---- 图 2：周期 ----
    fig, ax = plt.subplots(figsize=(12, 4.6))
    ax.plot(xs, [5.1 * math.sqrt(stair(x)) for x in xs], color="k", lw=2.0, label="真值 Tp=5.1√Hs")
    gtp = np.array([x[2] for x in grid]); gtm = np.array([x[3] for x in grid])
    ax.plot(gt[gm2], gtp[gm2], color="tab:red", lw=1.1, label="集合谱 Tp")
    ax.plot(gt[gm2], gtm[gm2], color="tab:brown", lw=1.0, ls="--", label="集合谱 Tm(零上跨)")
    ax.plot(ts, S["tp_zc_s"], color="tab:green", lw=0.9, alpha=0.7, label="ZC Tp(谱)")
    for lo, hi, hs, dr in SEG:
        ax.axvline(lo, color="0.75", lw=0.6, ls="--")
        ax.axvspan(hi, hi + TRANS, color="0.9")
    ax.set_xlabel("t (s)"); ax.set_ylabel("T (s)")
    ax.set_title("第2轮 周期：Tp 真值 vs 集合谱/ZC")
    ax.legend(fontsize=8, ncol=2); ax.grid(alpha=0.3)
    fig.tight_layout(); fig.savefig(f"{out}/r2_tp.png", dpi=130); plt.close(fig)

    # ---- 图 3：浪向 ----
    fig, ax = plt.subplots(figsize=(12, 4.4))
    ax.plot(xs, [DIRS[min(int(x // (DUR + TRANS)), 9)] for x in xs], color="k", lw=2.0, label="真值浪向")
    pt = np.array([x[0] - t0 for x in pd_]); pv = np.array([x[1] for x in pd_])
    pm2 = pt < total
    ax.plot(pt[pm2], pv[pm2], "o-", ms=2.5, lw=0.9, color="tab:blue", label="探针阵列测向")
    dt_ = np.array([x[0] - t0 for x in gd]); dv = np.array([x[1] for x in gd])
    dm2 = dt_ < total
    ax.plot(dt_[dm2], dv[dm2], "o-", ms=2, lw=0.7, color="tab:gray", alpha=0.7, label="梯度帧(0~180°)")
    for lo, hi, hs, dr in SEG:
        ax.axvline(lo, color="0.75", lw=0.6, ls="--")
        ax.axvspan(hi, hi + TRANS, color="0.9")
        ax.text(lo + DUR / 2, 186, f"{dr}°", ha="center", fontsize=7.5, color="0.3")
    ax.set_xlabel("t (s)"); ax.set_ylabel("dir (deg)")
    ax.set_title("第2轮 浪向：真值 vs 探针阵列/梯度帧")
    ax.legend(fontsize=8, ncol=2); ax.grid(alpha=0.3)
    fig.tight_layout(); fig.savefig(f"{out}/r2_dir.png", dpi=130); plt.close(fig)

    # ---- 图 4：潮位 + 探针健康 + 点数代理 ----
    fig, axes = plt.subplots(3, 1, figsize=(12, 7), sharex=True)
    st = np.array([x[0] - t0 for x in sig]); sv = np.array([x[3] for x in sig])
    sm2 = st < total
    axes[0].plot(st[sm2], sv[sm2], color="c", lw=1.0)
    axes[0].set_ylabel("潮位 (m)"); axes[0].set_title("潮位（真值 0，无潮位变化）")
    axes[0].grid(alpha=0.3)
    nu = np.array([x[4] for x in grid])
    axes[1].plot(gt[gm2], nu[gm2], color="tab:blue", lw=1.0)
    axes[1].set_ylabel("有效探针 /49"); axes[1].set_title("全域探针网格健康度")
    axes[1].set_ylim(0, 55); axes[1].grid(alpha=0.3)
    npts = np.array([x[4] for x in sig])
    axes[2].plot(st[sm2], npts[sm2], color="0.4", lw=0.8)
    axes[2].set_ylabel("SIG 聚合点数"); axes[2].set_xlabel("t (s)")
    axes[2].set_title("点云量代理（SIG n_points）")
    axes[2].grid(alpha=0.3)
    for a in axes:
        for lo, hi, hs, dr in SEG:
            a.axvline(lo, color="0.75", lw=0.6, ls="--")
    fig.tight_layout(); fig.savefig(f"{out}/r2_health.png", dpi=130); plt.close(fig)

    print("输出:", out)
    for r in rows:
        print(
            f"{r['seg']:>12s} Hm0grid={r['grid_hm0']:.3f}({r['grid_hm0_err_pct']:4.1f}%) "
            f"ZCHm0={r['zc_hm0']:.3f}({r['zc_hm0_err_pct']:4.1f}%) "
            f"H13={r['zc_h13']:.3f}({r['zc_h13_err_pct']:4.1f}%) SIG={r['sig_hs']:.3f}({r['sig_hs_err_pct']:4.1f}%) | "
            f"Tp={r['grid_tp']:.2f}(e{r['grid_tp_err_s']:+.2f}) Tm={r['grid_tm']:.2f} | "
            f"dir探针={r['probe_dir']:.1f}(e{r['probe_dir_err']:+.1f},n{r['probe_n']}) "
            f"梯度={r['grad_dir']:.1f}(e{r['grad_dir_err']:+.1f}) | tide={r['tide']:+.3f}"
        )


if __name__ == "__main__":
    main()
