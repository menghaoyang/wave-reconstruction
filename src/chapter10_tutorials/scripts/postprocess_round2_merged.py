#!/usr/bin/env python3
"""第2轮合并后处理：Round2.1(Hs0.5×5向) + Round2.2(Hs4.0×5向) = 10 工况。

输入：wave_eval/round21_20261011_205023_*.csv 与 round22_20261011_221406_*.csv
输出：out_dir/ 下 merged_{hs,tp,dir,health}.png + merged_seastate_stats.csv + merged_stats.json
"""

import csv
import json
import math
import os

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

ROUNDS = [
    {"pre": "round21_20261011_205023", "hs": 0.5},
    {"pre": "round22_20261011_221406", "hs": 4.0},
]
DIRS = [5, 45, 90, 135, 175]
DUR, TRANS, SKIP = 600.0, 60.0, 180.0
GAP = 120.0  # 两轮绘图间隔
EV = "/home/ouc/catkin_ws/wave_eval"
OUT = "/home/ouc/catkin_ws/src/docs/report/20261011_round2_50m_seastate"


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
    try:
        x = float(row.get(k, ""))
        return x if x == x else float("nan")
    except (TypeError, ValueError):
        return float("nan")


def wrap180(d):
    return (d + 180.0) % 360.0 - 180.0


def main():
    os.makedirs(OUT, exist_ok=True)
    rounds = []
    for spec in ROUNDS:
        pre = spec["pre"]
        series = load_series(f"{EV}/{pre}_series.csv")
        zc = load_echo(f"{EV}/{pre}_zc_probe.csv", 25)
        grid = load_echo(f"{EV}/{pre}_probe_grid.csv", 5)
        pd_ = load_echo(f"{EV}/{pre}_probe_dir.csv", 7)
        gd = load_echo(f"{EV}/{pre}_grad_dir.csv", 4)
        sig = load_echo(f"{EV}/{pre}_params_sig.csv", 4)
        t0 = float(series[0]["t_sec"])
        S = {k: np.array([f(r, k) for r in series]) for k in series[0].keys()}
        ts = np.array([float(r["t_sec"]) for r in series]) - t0
        rounds.append(dict(pre=pre, hs=spec["hs"], t0=t0, S=S, ts=ts, zc=zc,
                           grid=grid, pd=pd_, gd=gd, sig=sig))
    # 绘图偏移：round0 -> 0, round1 -> 5*660+GAP
    off = [0.0]
    for i in range(1, len(rounds)):
        off.append(off[i - 1] + 5 * (DUR + TRANS) + GAP)

    rows = []
    for rd, of in zip(rounds, off):
        t0, S, ts = rd["t0"], rd["S"], rd["ts"]
        for k, dr in enumerate(DIRS):
            lo, hi = k * (DUR + TRANS), k * (DUR + TRANS) + DUR
            hs = rd["hs"]
            m = (ts >= lo + SKIP) & (ts < hi)
            zcm = [x for x in rd["zc"] if lo + SKIP <= x[0] - t0 < hi]
            gm = [x for x in rd["grid"] if lo + SKIP <= x[0] - t0 < hi]
            pm = [x for x in rd["pd"] if lo + SKIP <= x[0] - t0 < hi]
            gdm = [x for x in rd["gd"] if lo + SKIP <= x[0] - t0 < hi]
            sg = [x for x in rd["sig"] if lo + SKIP <= x[0] - t0 < hi]
            tp_true = 5.1 * math.sqrt(hs)
            r = {
                "round": rd["pre"].split("_")[0], "seg": f"Hs{hs:.1f}@{dr}deg",
                "hs_true": hs, "dir_true": dr, "tp_true": tp_true,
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
            for key in ("grid_hm0", "zc_hm0", "sig_hs", "zc_h13"):
                r[key + "_err_pct"] = abs(r[key] - hs) / hs * 100
            r["grid_tp_err_s"] = r["grid_tp"] - tp_true
            r["zc_tp_err_s"] = r["zc_tp"] - tp_true
            r["probe_dir_err"] = wrap180(r["probe_dir"] - dr) if np.isfinite(r["probe_dir"]) else float("nan")
            r["grad_dir_err"] = wrap180(r["grad_dir"] - (dr % 180.0)) if np.isfinite(r["grad_dir"]) else float("nan")
            rows.append(r)

    with open(f"{OUT}/merged_seastate_stats.csv", "w", newline="") as fp:
        w = csv.DictWriter(fp, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)
    json.dump(rows, open(f"{OUT}/merged_stats.json", "w"), indent=1)

    def segs():
        for rd, of in zip(rounds, off):
            for k, dr in enumerate(DIRS):
                lo = of + k * (DUR + TRANS)
                yield lo, lo + DUR, rd["hs"], dr

    # ---- 图 1：波高 ----
    fig, ax = plt.subplots(figsize=(13, 5.5))
    for lo, _, hs, dr in segs():
        ax.hlines(hs, lo, lo + DUR, color="k", lw=2.4)
    for rd, of in zip(rounds, off):
        ax.plot(rd["ts"] + of, rd["S"]["zc_hm0_m"], color="tab:green", lw=1.0, label="ZC Hm0(集合谱融入)")
        ax.plot(rd["ts"] + of, rd["S"]["zc_h13_m"], color="tab:orange", lw=0.9, ls="-.", label="ZC H1/3")
        ax.plot(rd["ts"] + of, rd["S"]["sig_hs_m"], color="tab:purple", lw=0.8, ls=":", label="SIG Hs")
        gt = np.array([x[0] - rd["t0"] for x in rd["grid"]]) + of
        gv = np.array([x[1] for x in rd["grid"]])
        ax.plot(gt, gv, color="tab:red", lw=1.0, ls="--", label="集合谱 Hm0")
    for lo, hi, hs, dr in segs():
        ax.axvline(lo, color="0.75", lw=0.6, ls="--")
        ax.axvspan(hi, hi + TRANS, color="0.9")
        ax.text(lo + DUR / 2, 4.35, f"{hs:.1f}m\n{dr}°", ha="center", fontsize=7, color="0.3")
    ax.axvspan(off[1] - GAP, off[1], color="0.82")
    ax.text(off[1] - GAP / 2, 2.1, "轮间间隔", rotation=90, va="center", fontsize=8, color="0.35")
    h, l = ax.get_legend_handles_labels()
    ax.legend(dict(zip(l, h)).values(), dict(zip(l, h)).keys(), fontsize=8, ncol=2)
    ax.set_xlabel("t (s)"); ax.set_ylabel("Hs (m)")
    ax.set_title("第2轮(合并) 波高：Hs0.5×5向(R2.1) + Hs4.0×5向(R2.2)，50×50m 等能量 JONSWAP")
    ax.grid(alpha=0.3)
    fig.tight_layout(); fig.savefig(f"{OUT}/merged_hs.png", dpi=130); plt.close(fig)

    # ---- 图 2：周期 ----
    fig, ax = plt.subplots(figsize=(13, 4.6))
    for lo, _, hs, dr in segs():
        ax.hlines(5.1 * math.sqrt(hs), lo, lo + DUR, color="k", lw=2.2)
    for rd, of in zip(rounds, off):
        gt = np.array([x[0] - rd["t0"] for x in rd["grid"]]) + of
        ax.plot(gt, np.array([x[2] for x in rd["grid"]]), color="tab:red", lw=1.0, label="集合谱 Tp")
        ax.plot(gt, np.array([x[3] for x in rd["grid"]]), color="tab:brown", lw=0.9, ls="--", label="集合谱 Tm(零上跨)")
        ax.plot(rd["ts"] + of, rd["S"]["tp_zc_s"], color="tab:green", lw=0.8, alpha=0.7, label="ZC Tp(谱)")
    for lo, hi, hs, dr in segs():
        ax.axvline(lo, color="0.75", lw=0.6, ls="--")
        ax.axvspan(hi, hi + TRANS, color="0.9")
    ax.axvspan(off[1] - GAP, off[1], color="0.82")
    h, l = ax.get_legend_handles_labels()
    ax.legend(dict(zip(l, h)).values(), dict(zip(l, h)).keys(), fontsize=8, ncol=3)
    ax.set_xlabel("t (s)"); ax.set_ylabel("T (s)")
    ax.set_title("第2轮(合并) 周期：Tp 真值 5.1√Hs vs 集合谱/ZC")
    ax.grid(alpha=0.3)
    fig.tight_layout(); fig.savefig(f"{OUT}/merged_tp.png", dpi=130); plt.close(fig)

    # ---- 图 3：浪向 ----
    fig, ax = plt.subplots(figsize=(13, 4.4))
    for lo, _, hs, dr in segs():
        ax.hlines(dr, lo, lo + DUR, color="k", lw=2.2)
    for rd, of in zip(rounds, off):
        pt = np.array([x[0] - rd["t0"] for x in rd["pd"]]) + of
        ax.plot(pt, np.array([x[1] for x in rd["pd"]]), "o-", ms=2.5, lw=0.9, color="tab:blue", label="探针阵列测向")
        dt_ = np.array([x[0] - rd["t0"] for x in rd["gd"]]) + of
        ax.plot(dt_, np.array([x[1] for x in rd["gd"]]), "o-", ms=2, lw=0.6, color="tab:gray", alpha=0.7, label="梯度帧(0~180°)")
    for lo, hi, hs, dr in segs():
        ax.axvline(lo, color="0.75", lw=0.6, ls="--")
        ax.axvspan(hi, hi + TRANS, color="0.9")
        ax.text(lo + DUR / 2, 186, f"{dr}°", ha="center", fontsize=7, color="0.3")
    ax.axvspan(off[1] - GAP, off[1], color="0.82")
    h, l = ax.get_legend_handles_labels()
    ax.legend(dict(zip(l, h)).values(), dict(zip(l, h)).keys(), fontsize=8, ncol=2)
    ax.set_xlabel("t (s)"); ax.set_ylabel("dir (deg)")
    ax.set_title("第2轮(合并) 浪向：真值 vs 探针阵列/梯度帧")
    ax.grid(alpha=0.3)
    fig.tight_layout(); fig.savefig(f"{OUT}/merged_dir.png", dpi=130); plt.close(fig)

    # ---- 图 4：潮位 + 探针健康 + 点数 ----
    fig, axes = plt.subplots(3, 1, figsize=(13, 7.5), sharex=True)
    for rd, of in zip(rounds, off):
        st = np.array([x[0] - rd["t0"] for x in rd["sig"]]) + of
        axes[0].plot(st, np.array([x[3] for x in rd["sig"]]), color="c", lw=0.9)
        gt = np.array([x[0] - rd["t0"] for x in rd["grid"]]) + of
        axes[1].plot(gt, np.array([x[4] for x in rd["grid"]]), color="tab:blue", lw=0.9)
        axes[2].plot(st, np.array([x[4] for x in rd["sig"]]), color="0.4", lw=0.7)
    axes[0].set_ylabel("潮位 (m)"); axes[0].set_title("潮位（真值 0）")
    axes[1].set_ylabel("有效探针 /144"); axes[1].set_title("全域探针网格健康度(12×12)")
    axes[1].set_ylim(0, 150)
    axes[2].set_ylabel("SIG 聚合点数"); axes[2].set_xlabel("t (s)")
    axes[2].set_title("点云量代理（SIG n_points）")
    for a in axes:
        a.grid(alpha=0.3)
        for lo, hi, hs, dr in segs():
            a.axvline(lo, color="0.75", lw=0.5, ls="--")
        a.axvspan(off[1] - GAP, off[1], color="0.82")
    fig.tight_layout(); fig.savefig(f"{OUT}/merged_health.png", dpi=130); plt.close(fig)

    print("输出:", OUT)
    for r in rows:
        print(
            f"{r['seg']:>12s} Hm0grid={r['grid_hm0']:.3f}({r['grid_hm0_err_pct']:4.1f}%) "
            f"ZCHm0={r['zc_hm0']:.3f}({r['zc_hm0_err_pct']:4.1f}%) "
            f"H13={r['zc_h13']:.3f}({r['zc_h13_err_pct']:4.1f}%) SIG={r['sig_hs']:.3f}({r['sig_hs_err_pct']:4.1f}%) | "
            f"Tp={r['grid_tp']:.2f}(e{r['grid_tp_err_s']:+.2f}) Tm={r['grid_tm']:.2f} | "
            f"dir探针={r['probe_dir']:.1f}(e{r['probe_dir_err']:+.1f},n{r['probe_n']}) "
            f"梯度={r['grad_dir']:.1f}(e{r['grad_dir_err']:+.1f})"
        )


if __name__ == "__main__":
    main()
