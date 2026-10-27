#!/usr/bin/env python3
"""第2.5轮（双峰双 JONSWAP 谱）后处理。

生成端谱型：S(ω) = S_J(ω; Hs√(1-w), Tp1) + S_J(ω; Hs√w, Tp2)
            Tp2 = 1.35·Tp1, w = 0.35（涌浪能量占比），总能量守恒 ∫S dω = Hs²/16

两组（与 2.3/2.4 一一对应）：
  A 组（对应 2.3）：Hs = 0.5×5向 → 4.0×5向，10 段
  B 组（对应 2.4）：Hs = 1.0/2.0/3.0 × 5向，15 段

理论真值（关键差异）：
  Hm0 = Hs          （能量守恒，实测 4√m0 误差 0.00%）
  Tp  = Tp1 = 5.1√Hs（主峰仍是风浪峰：JONSWAP 峰窄而高，65% 能量即主导谱峰）
  k_eff/k_p = 1.5268（双峰，从实际离散分量解析计算；单峰为 1.747）
    —— 姿态理论必须用 k_eff，用谱峰近似 k_p 会低估约 35%

用法：
  ROUND=a PREFIX=round25a_xxx python3 scripts/postprocess_round25.py
  ROUND=b PREFIX=round25b_xxx python3 scripts/postprocess_round25.py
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

EV = "/home/ouc/catkin_ws/wave_eval"
SRC = "/home/ouc/catkin_ws/src/chapter10_tutorials/src"

ROUND = os.environ.get("ROUND", "b").lower()
G = 9.81
TP_RATIO = 1.35
FRAC2 = 0.35

if ROUND == "a":
    HS_LIST = [0.5] * 5 + [4.0] * 5
    DIR_LIST = [5, 45, 90, 135, 175] * 2
    DEFAULT_PREFIX = "round25a_20261013_084934"
    OUT = "/home/ouc/catkin_ws/src/docs/report/20261013_round25_dual_peak/A_2.3配置"
    TAG = "2.5A"
elif ROUND == "b":
    HS_LIST = [1.0] * 5 + [2.0] * 5 + [3.0] * 5
    DIR_LIST = [5, 45, 90, 135, 175] * 3
    DEFAULT_PREFIX = "round25b_20261013_084934"
    OUT = "/home/ouc/catkin_ws/src/docs/report/20261013_round25_dual_peak/B_2.4配置"
    TAG = "2.5B"
else:
    print("ROUND 须为 a 或 b")
    sys.exit(1)

OUT = os.environ.get("OUT", OUT)
PREFIX = os.environ.get("PREFIX", DEFAULT_PREFIX)
N_SEG = len(HS_LIST)

DUR, TRANS, SKIP = 600.0, 60.0, 300.0
CYC = DUR + TRANS


# ── 双峰谱理论值 ──────────────────────────────────────────────
def bimodal_components(hs, tp1):
    """调用生成端函数复现实际离散分量（频率确定性，与 seed 无关）。"""
    if SRC not in sys.path:
        sys.path.insert(0, SRC)
    from wave_irregular_publisher_portable import generate_jonswap_components
    return generate_jonswap_components(
        hs, tp1, 0.0, 10, 0.5, 3.0, 3.3, 42,
        equal_energy=True, dir_spread_deg=0.0, dir_n_sub=3,
        tp2=tp1 * TP_RATIO, frac2=FRAC2,
    )


def effective_wavenumber(hs, tp1):
    """双峰谱的有效波数 k_eff 与谱峰波数 k_p。

    波面斜率由谱的高阶矩决定：k_eff = sqrt(ΣE_i k_i² / ΣE_i)（用实际离散分量）。
    等能量离散下 k_eff/k_p = 1.5268 恒定（与 Hs 无关）。
    """
    comps = bimodal_components(hs, tp1)
    a = np.array([c[0] for c in comps], float)
    p = np.array([c[2] for c in comps], float)
    k = (2.0 * np.pi / p) ** 2 / G
    e = 0.5 * a ** 2
    k_eff = float(np.sqrt(np.sum(e * k ** 2) / np.sum(e)))
    k_p = (2.0 * math.pi / tp1) ** 2 / G
    return k_eff, k_p


def wrap180(d):
    return (d + 180.0) % 360.0 - 180.0


def load_echo(path, nvals):
    out = []
    if not os.path.exists(path):
        return np.empty((0, 1 + nvals))
    with open(path) as f:
        rows = list(csv.reader(f))
    for r in rows:
        if len(r) < nvals + 4:
            continue
        try:
            t = float(r[0]) / 1e9
            vals = [float(v) for v in r[-nvals:]]
        except ValueError:
            continue
        out.append([t] + vals)
    return np.array(out) if out else np.empty((0, 1 + nvals))


def load_csvlogger(path):
    if not os.path.exists(path):
        return []
    with open(path) as f:
        return list(csv.DictReader(f))


def stats_win(arr, lo, hi, t0, col):
    if arr.size == 0:
        return np.empty(0)
    m = (arr[:, 0] - t0 >= lo) & (arr[:, 0] - t0 < hi)
    v = arr[m, col]
    return v[np.isfinite(v)]


def main():
    os.makedirs(OUT, exist_ok=True)
    scsv = f"{EV}/{PREFIX}_series.csv"
    zrows = load_csvlogger(f"{EV}/{PREFIX}_zc_probe.csv")
    if not os.path.exists(scsv) or not zrows:
        print("缺数据：", scsv)
        return 1
    ser = load_csvlogger(scsv)
    t0 = float(ser[0]["t_sec"])
    S = {k: np.array([float(r[k]) if r[k] not in ("", "nan") else np.nan for r in ser])
         for k in ser[0].keys()}
    ts = np.array([float(r["t_sec"]) for r in ser]) - t0

    zt = np.array([float(r["t_sec"]) for r in zrows])
    if zt.size and zt[0] > 1e9:
        zt = zt - t0
    zcol = {k: np.array([float(r[k]) if r.get(k, "") not in ("", "nan") else np.nan
                         for r in zrows]) for k in zrows[0].keys()}

    grid = load_echo(f"{EV}/{PREFIX}_probe_grid.csv", 5)      # Hm0,Tp_spec,Tm_zc,n_used,n_total
    pdir = load_echo(f"{EV}/{PREFIX}_probe_dir.csv", 7)       # dir,taux,tauy,corrx,corry,bx,by
    gdir = load_echo(f"{EV}/{PREFIX}_grad_dir.csv", 4)        # dir0_180,conf,n,win
    sig = load_echo(f"{EV}/{PREFIX}_params_sig.csv", 4)       # Hs_sig,A_sig,tide,npts
    gstat = load_echo(f"{EV}/{PREFIX}_grid_stats.csv", 6)     # res,fill,mean,area,total,used
    tim = load_echo(f"{EV}/{PREFIX}_timing.csv", 8)           # analyze,total,...
    rot = load_echo(f"{EV}/{PREFIX}_rot_angles.csv", 3)       # roll,pitch,yaw
    hev = load_echo(f"{EV}/{PREFIX}_heave.csv", 1)            # heave

    T_END = N_SEG * CYC

    def clip2(a):
        return a[(a[:, 0] - t0) < T_END] if a.size else a

    grid, pdir, gdir, sig, gstat, tim, rot, hev = map(
        clip2, (grid, pdir, gdir, sig, gstat, tim, rot, hev))
    m_ser = ts < T_END
    ts = ts[m_ser]
    for _k in S:
        S[_k] = S[_k][m_ser]
    m_zc = zt < T_END
    zt = zt[m_zc]
    for _k in zcol:
        zcol[_k] = zcol[_k][m_zc]

    rows, pose_rows = [], []
    for k in range(N_SEG):
        lo, hi = k * CYC + SKIP, k * CYC + DUR
        hs_true, dir_true = HS_LIST[k], DIR_LIST[k]
        tp1_true = 5.1 * math.sqrt(hs_true)      # 主峰（风浪）= Tp 真值
        tp2_true = tp1_true * TP_RATIO           # 次峰（涌浪）
        k_eff, k_p = effective_wavenumber(hs_true, tp1_true)

        def gv(col_name):
            v = zcol.get(col_name)
            if v is None:
                return float("nan")
            mm = (zt >= lo) & (zt < hi)
            vv = v[mm]
            vv = vv[np.isfinite(vv)]
            return float(np.mean(vv)) if vv.size else float("nan")

        g_hm0 = stats_win(grid, lo, hi, t0, 1)
        g_tp = stats_win(grid, lo, hi, t0, 2)
        g_tm = stats_win(grid, lo, hi, t0, 3)
        g_used = stats_win(grid, lo, hi, t0, 4)
        p_dir = stats_win(pdir, lo, hi, t0, 1)
        g_dir = stats_win(gdir, lo, hi, t0, 1)
        s_hs = stats_win(sig, lo, hi, t0, 1)
        s_tide = stats_win(sig, lo, hi, t0, 3)
        s_npts = stats_win(sig, lo, hi, t0, 4)

        r_roll = stats_win(rot, lo, hi, t0, 1)
        r_pitch = stats_win(rot, lo, hi, t0, 2)
        h_hev = stats_win(hev, lo, hi, t0, 1)

        def rms(v):
            return float(np.sqrt(np.mean((v - np.mean(v)) ** 2))) if v.size > 3 else float("nan")

        r = {
            "seg": k + 1, "label": f"Hs{hs_true:.1f}@{dir_true}deg",
            "hs_true": hs_true, "dir_true": dir_true,
            "tp1_true": tp1_true, "tp2_true": tp2_true,
            "k_eff": k_eff, "k_p": k_p, "k_eff_over_kp": k_eff / k_p,
            "grid_hm0": float(np.mean(g_hm0)) if g_hm0.size else float("nan"),
            "zc_hm0": gv("fused_hm0_spec_m"),
            "zc_h13": gv("fused_h13_m"),
            "sig_hs": float(np.mean(s_hs)) if s_hs.size else float("nan"),
            "grid_tp": float(np.mean(g_tp)) if g_tp.size else float("nan"),
            "grid_tm": float(np.mean(g_tm)) if g_tm.size else float("nan"),
            "zc_tp_spec": gv("fused_tp_spec_s"),
            "zc_tp_zc": gv("fused_tp_zc_s"),
            "probe_dir": float(np.mean(p_dir)) if p_dir.size else float("nan"),
            "grad_dir": float(np.mean(g_dir)) if g_dir.size else float("nan"),
            "tide": float(np.mean(s_tide)) if s_tide.size else float("nan"),
            "npts": float(np.mean(s_npts)) if s_npts.size else float("nan"),
            "probes_used": float(np.mean(g_used)) if g_used.size else float("nan"),
        }
        for key in ("grid_hm0", "zc_hm0", "zc_h13", "sig_hs"):
            r[key + "_err"] = abs(r[key] - hs_true) / hs_true * 100 if np.isfinite(r[key]) else float("nan")
        r["grid_tp_err"] = r["grid_tp"] - tp1_true if np.isfinite(r["grid_tp"]) else float("nan")
        r["zc_tp_err"] = r["zc_tp_spec"] - tp1_true if np.isfinite(r["zc_tp_spec"]) else float("nan")
        r["probe_dir_err"] = wrap180(r["probe_dir"] - dir_true) if np.isfinite(r["probe_dir"]) else float("nan")
        r["grad_dir_err"] = wrap180(r["grad_dir"] - (dir_true % 180.0)) if np.isfinite(r["grad_dir"]) else float("nan")
        r["n_samples"] = int(((ts >= lo) & (ts < hi)).sum())
        rows.append(r)

        pr = {
            "seg": k + 1, "label": r["label"], "hs_true": hs_true, "dir_true": dir_true,
            "roll_rms_deg": rms(r_roll), "pitch_rms_deg": rms(r_pitch), "heave_rms_m": rms(h_hev),
            "heave_rms_th": hs_true / 4.0,
            # 双峰：用 k_eff（有效波数），非谱峰 k_p
            "pitch_rms_th_deg": math.degrees((hs_true / 4.0) * k_eff * abs(math.cos(math.radians(dir_true)))),
            "roll_rms_th_deg": math.degrees((hs_true / 4.0) * k_eff * abs(math.sin(math.radians(dir_true)))),
            # 谱峰近似（对照，预期偏低 ~35%）
            "pitch_rms_peak_deg": math.degrees((hs_true / 4.0) * k_p * abs(math.cos(math.radians(dir_true)))),
            "roll_rms_peak_deg": math.degrees((hs_true / 4.0) * k_p * abs(math.sin(math.radians(dir_true)))),
            "k_eff_over_kp": k_eff / k_p,
            "n_pose": int(r_roll.size),
        }
        pr["heave_rel_err_pct"] = ((pr["heave_rms_m"] - pr["heave_rms_th"]) / pr["heave_rms_th"] * 100
                                   if np.isfinite(pr["heave_rms_m"]) else float("nan"))
        pose_rows.append(pr)

    with open(f"{OUT}/seastate_stats.csv", "w", newline="") as fp:
        w = csv.DictWriter(fp, fieldnames=list(rows[0].keys()))
        w.writeheader(); w.writerows(rows)
    json.dump(rows, open(f"{OUT}/stats.json", "w"), indent=1)
    with open(f"{OUT}/pose_stats.csv", "w", newline="") as fp:
        w = csv.DictWriter(fp, fieldnames=list(pose_rows[0].keys()))
        w.writeheader(); w.writerows(pose_rows)
    json.dump(pose_rows, open(f"{OUT}/pose_stats.json", "w"), indent=1)

    perf = {}
    if tim.size:
        raw = np.diff(tim[:, 0])
        mid = (tim[:-1, 0] + tim[1:, 0]) / 2.0 - t0
        ok = (raw > 0) & (raw < 60)
        m = ok & (mid < (N_SEG // 2 if N_SEG > 10 else 5) * CYC)
        perf["frame_rate_low"] = float(1.0 / np.median(raw[m])) if m.sum() > 3 else None
        m2 = ok & (mid >= (N_SEG // 2 if N_SEG > 10 else 5) * CYC)
        perf["frame_rate_high"] = float(1.0 / np.median(raw[m2])) if m2.sum() > 3 else None
        perf["analyze_ms_median"] = float(np.median(tim[:, 1]))
        perf["total_ms_median"] = float(np.median(tim[:, 2]))
        perf["n_frames"] = int(tim.shape[0])
    if gstat.size:
        gg = gstat[np.isfinite(gstat[:, 3])]
        if gg.size:
            perf["fill_ratio_median"] = float(np.median(gg[:, 2]))
            perf["used_points_median"] = float(np.median(gg[:, 6]))
    json.dump(perf, open(f"{OUT}/perf.json", "w"), indent=1)

    total = N_SEG * CYC

    def deco(ax, y_text=None):
        for k in range(N_SEG):
            lo = k * CYC
            ax.axvline(lo, color="0.8", lw=0.5, ls="--")
            ax.axvspan(lo + DUR, lo + CYC, color="0.92")
            if y_text is not None:
                ax.text(lo + DUR / 2, y_text, f"{HS_LIST[k]:.1f}m\n{DIR_LIST[k]}°",
                        ha="center", fontsize=6.5, color="0.35")
        ax.set_xlim(0, total); ax.grid(alpha=0.3)

    # 图 1：波高
    ymax = max(HS_LIST) * 1.35
    fig, ax = plt.subplots(figsize=(15, 5.2))
    for k in range(N_SEG):
        lo = k * CYC
        ax.hlines(HS_LIST[k], lo, lo + DUR, color="k", lw=2.2)
    ax.plot(ts, S["gen_hs_m"], color="0.6", lw=0.8, ls=":", label="生成端 gen_hs")
    gt = grid[:, 0] - t0 if grid.size else np.array([])
    if grid.size:
        ax.plot(gt, grid[:, 1], color="tab:red", lw=1.0, label="集合谱 Hm0")
    ax.plot(zt, zcol.get("fused_hm0_spec_m", np.array([])), color="tab:blue", lw=1.0, label="ZC Hm0")
    ax.plot(zt, zcol.get("fused_h13_m", np.array([])), color="tab:green", lw=1.0, label="ZC H1/3(零上跨)")
    st = sig[:, 0] - t0 if sig.size else np.array([])
    if sig.size:
        ax.plot(st, sig[:, 1], color="tab:purple", lw=0.9, ls="--", label="SIG Hs")
    deco(ax, ymax * 0.93)
    ax.set_ylim(0, ymax)
    ax.set_xlabel("t (s)"); ax.set_ylabel("Hs (m)")
    ax.set_title(f"第{TAG}轮（双峰双 JONSWAP，Tp2=1.35·Tp1, 涌浪 35%）波高：真值 vs 各方法")
    ax.legend(fontsize=8, ncol=3)
    fig.tight_layout(); fig.savefig(f"{OUT}/r25_hs.png", dpi=130); plt.close(fig)

    # 图 2：周期
    fig, ax = plt.subplots(figsize=(15, 4.6))
    for k in range(N_SEG):
        lo = k * CYC
        ax.hlines(5.1 * math.sqrt(HS_LIST[k]), lo, lo + DUR, color="k", lw=2.0, label="真值 Tp1(主峰)" if k == 0 else None)
        ax.hlines(5.1 * math.sqrt(HS_LIST[k]) * TP_RATIO, lo, lo + DUR, color="0.55", lw=1.4, ls=":", label="真值 Tp2(涌浪峰)" if k == 0 else None)
    if grid.size:
        ax.plot(gt, grid[:, 2], color="tab:red", lw=1.0, label="集合谱 Tp")
        ax.plot(gt, grid[:, 3], color="tab:brown", lw=0.9, ls="--", label="集合谱 Tm")
    ax.plot(zt, zcol.get("fused_tp_spec_s", np.array([])), color="tab:blue", lw=1.0, label="ZC Tp(谱)")
    deco(ax)
    ax.set_xlabel("t (s)"); ax.set_ylabel("T (s)")
    ax.set_title(f"第{TAG}轮（双峰）周期：真值 vs 集合谱 / ZC（谱峰应锁定风浪主峰 Tp1）")
    ax.legend(fontsize=8, ncol=3)
    fig.tight_layout(); fig.savefig(f"{OUT}/r25_tp.png", dpi=130); plt.close(fig)

    # 图 3：波向
    fig, ax = plt.subplots(figsize=(15, 4.2))
    for k in range(N_SEG):
        lo = k * CYC
        ax.hlines(DIR_LIST[k], lo, lo + DUR, color="k", lw=2.0)
    if pdir.size:
        ax.plot(pdir[:, 0] - t0, pdir[:, 1], "o-", ms=2.5, lw=0.9, color="tab:blue", label="探针阵列")
    if gdir.size:
        ax.plot(gdir[:, 0] - t0, gdir[:, 1], "o-", ms=2, lw=0.7, color="tab:gray", alpha=0.75, label="梯度张量(0~180°)")
    deco(ax, 192)
    ax.set_ylim(-10, 200)
    ax.set_xlabel("t (s)"); ax.set_ylabel("dir (deg)")
    ax.set_title(f"第{TAG}轮（双峰）浪向：真值 vs 探针阵列 / 梯度张量")
    ax.legend(fontsize=8, ncol=2)
    fig.tight_layout(); fig.savefig(f"{OUT}/r25_dir.png", dpi=130); plt.close(fig)

    # 图 4：姿态时程
    fig, axes = plt.subplots(3, 1, figsize=(15, 8.0), sharex=True)
    rt = rot[:, 0] - t0 if rot.size else np.array([])
    ht = hev[:, 0] - t0 if hev.size else np.array([])
    for k in range(N_SEG):
        lo = k * CYC
        for ax, key in ((axes[0], "roll_rms_th_deg"), (axes[1], "pitch_rms_th_deg"), (axes[2], "heave_rms_th")):
            th = pose_rows[k][key]
            ax.hlines([th, -th], lo, lo + DUR, color="k", lw=1.2, ls="--")
    if rot.size:
        axes[0].plot(rt, rot[:, 1], color="tab:red", lw=0.7, label="roll 实测")
        axes[1].plot(rt, rot[:, 2], color="tab:blue", lw=0.7, label="pitch 实测")
    if hev.size:
        axes[2].plot(ht, hev[:, 1], color="tab:green", lw=0.7, label="heave 实测")
    axes[0].plot([], [], "k--", lw=1.4, label="理论 ±rms")
    axes[0].set_ylabel("横摇 (deg)")
    axes[0].set_title(f"第{TAG}轮（双峰）波致姿态：实测 vs 理论 rms"
                      f"（heave=Hs/4；roll/pitch=(Hs/4)·k_eff·{{sin,cos}}θ，k_eff/k_p=1.527）")
    axes[1].set_ylabel("纵摇 (deg)"); axes[2].set_ylabel("垂荡 (m)"); axes[2].set_xlabel("t (s)")
    lims = [(max(1.5, np.nanmax([p["roll_rms_th_deg"] for p in pose_rows]) * 3.2)),
            (max(1.5, np.nanmax([p["pitch_rms_th_deg"] for p in pose_rows]) * 3.2)),
            (max(1.0, np.nanmax([p["heave_rms_th"] for p in pose_rows]) * 2.6))]
    for a, l in zip(axes, lims):
        deco(a); a.legend(fontsize=7, loc="upper right"); a.set_ylim(-l, l)
    fig.tight_layout(); fig.savefig(f"{OUT}/r25_pose.png", dpi=130); plt.close(fig)

    # 图 5：姿态 rms 对比
    fig, axes = plt.subplots(3, 1, figsize=(13, 7.8), sharex=True)
    xs = np.arange(1, N_SEG + 1)
    lab = [r["label"] for r in pose_rows]
    for ax, km, kt, kp, ylab in (
            (axes[0], "roll_rms_deg", "roll_rms_th_deg", "roll_rms_peak_deg", "横摇 rms (deg)"),
            (axes[1], "pitch_rms_deg", "pitch_rms_th_deg", "pitch_rms_peak_deg", "纵摇 rms (deg)"),
            (axes[2], "heave_rms_m", "heave_rms_th", None, "垂荡 rms (m)")):
        ax.bar(xs - 0.26, [p[km] for p in pose_rows], width=0.26, label="实测", color="tab:blue")
        ax.bar(xs, [p[kt] for p in pose_rows], width=0.26, label="理论(k_eff 有效波数)", color="tab:orange")
        if kp:
            ax.bar(xs + 0.26, [p[kp] for p in pose_rows], width=0.26, label="理论(k_p 谱峰近似)", color="0.75")
        ax.set_ylabel(ylab); ax.grid(alpha=0.3, axis="y"); ax.legend(fontsize=7)
    axes[2].set_xticks(xs); axes[2].set_xticklabels(lab, rotation=60, fontsize=7)
    axes[0].set_title(f"第{TAG}轮（双峰）姿态 rms：实测 vs k_eff 理论 vs 谱峰近似（双峰 k_eff/k_p=1.527）")
    fig.tight_layout(); fig.savefig(f"{OUT}/r25_pose_rms.png", dpi=130); plt.close(fig)

    # 图 6：健康与性能
    fig, axes = plt.subplots(3, 1, figsize=(15, 7.4), sharex=True)
    if sig.size:
        axes[0].plot(st, sig[:, 3], color="c", lw=0.9)
    axes[0].set_ylabel("潮位 (m)"); axes[0].set_title("潮位（真值 0）")
    if gstat.size:
        axes[1].plot(gstat[:, 0] - t0, gstat[:, 6], color="tab:blue", lw=0.8, label="网格有效点数")
        axes[1].plot(gstat[:, 0] - t0, gstat[:, 5], color="0.6", lw=0.6, ls=":", label="总点数")
        axes[1].legend(fontsize=7)
    axes[1].set_ylabel("点数"); axes[1].set_title("点云/网格点数")
    if tim.size:
        axes[2].plot(tim[:, 0] - t0, tim[:, 2], color="0.35", lw=0.6, label="B 段 total_ms")
        axes[2].plot(tim[:, 0] - t0, tim[:, 1], color="tab:orange", lw=0.6, label="analyze_ms")
        axes[2].legend(fontsize=7)
    axes[2].set_ylabel("B 段耗时 (ms)"); axes[2].set_xlabel("t (s)")
    axes[2].set_title("重建节点 B 段单帧耗时")
    for a in axes:
        deco(a)
    fig.tight_layout(); fig.savefig(f"{OUT}/r25_health.png", dpi=130); plt.close(fig)

    # 控制台汇总
    print(f"输出: {OUT}")
    print(f"双峰谱：Tp2/Tp1={TP_RATIO}  涌浪能量占比={FRAC2}  k_eff/k_p={rows[0]['k_eff_over_kp']:.4f}")
    print()
    print(f"{'工况':>14s} {'集合谱Hm0':>10s} {'err':>7s} {'ZC Hm0':>9s} {'err':>7s} "
          f"{'ZC H13':>8s} {'err':>7s} {'SIG':>7s} {'err':>7s} | {'Tp_grid':>8s} {'err':>6s} "
          f"{'Tp_zc':>7s} | {'dir':>7s} {'err':>6s}")
    for r in rows:
        print(f"{r['label']:>14s} {r['grid_hm0']:10.3f} {r['grid_hm0_err']:6.1f}% {r['zc_hm0']:9.3f} {r['zc_hm0_err']:6.1f}% "
              f"{r['zc_h13']:8.3f} {r['zc_h13_err']:6.1f}% {r['sig_hs']:7.3f} {r['sig_hs_err']:6.1f}% | "
              f"{r['grid_tp']:8.2f} {r['grid_tp_err']:6.2f} {r['zc_tp_spec']:7.2f} | {r['probe_dir']:7.1f} {r['probe_dir_err']:6.1f}")

    def amean(vals):
        v = [x for x in vals if np.isfinite(x)]
        return float(np.mean(v)) if v else float("nan")

    print()
    print("均值：集合谱Hm0 %.2f%%  ZC Hm0 %.2f%%  ZC H1/3 %.2f%%  SIG %.2f%%  |  Tp %.2f s  |  方向 %.2f°" % (
        amean([r["grid_hm0_err"] for r in rows]), amean([r["zc_hm0_err"] for r in rows]),
        amean([r["zc_h13_err"] for r in rows]), amean([r["sig_hs_err"] for r in rows]),
        amean([abs(r["grid_tp_err"]) for r in rows]), amean([abs(r["probe_dir_err"]) for r in rows])))

    print()
    print("姿态（理论用 k_eff）：")
    print(f"{'工况':>14s} {'roll实测':>9s} {'roll理论':>9s} {'比':>6s} | "
          f"{'pitch实测':>10s} {'pitch理论':>10s} {'比':>6s} | {'heave实测':>10s} {'heave理论':>10s} {'比':>6s}")
    for p in pose_rows:
        rr = p["roll_rms_deg"] / p["roll_rms_th_deg"] if p["roll_rms_th_deg"] > 1e-6 else float("nan")
        pr_ = p["pitch_rms_deg"] / p["pitch_rms_th_deg"] if p["pitch_rms_th_deg"] > 1e-6 else float("nan")
        hr = p["heave_rms_m"] / p["heave_rms_th"] if p["heave_rms_th"] > 1e-6 else float("nan")
        print(f"{p['label']:>14s} {p['roll_rms_deg']:9.3f} {p['roll_rms_th_deg']:9.3f} {rr:6.2f} | "
              f"{p['pitch_rms_deg']:10.3f} {p['pitch_rms_th_deg']:10.3f} {pr_:6.2f} | "
              f"{p['heave_rms_m']:10.3f} {p['heave_rms_th']:10.3f} {hr:6.2f}")
    print("性能:", json.dumps(perf, indent=1))
    return 0


if __name__ == "__main__":
    sys.exit(main())
