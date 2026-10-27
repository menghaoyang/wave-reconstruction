#!/usr/bin/env python3
"""海况调度闭环评估后处理：多方法(FFT/ZC)波高/周期/浪向曲线 + 分段误差统计。

输入：wave_eval 目录下 <prefix>_samples.csv（评估端逐样本误差）、<prefix>_zc_probe.csv（ZC 融合结果）。
真值：按调度表(Hs 序列 + 段长 + 过渡长)解析重建；H1/3 真值用生成器同源算法离线复算。
输出：<out_dir>/ 下的曲线 PNG、seastate_stats.csv 与 stats.json。

用法：
  python3 postprocess_seastate_eval.py --prefix wave_eval \
      --schedule 0.5,1.0,2.0,3.0,4.0 --state-dur 900 --trans-dur 60 \
      --out-dir /home/ouc/catkin_ws/wave_eval/report_jonswap70
"""

import argparse
import csv
import json
import math
import os
import sys

import numpy as np

import matplotlib

matplotlib.use("Agg")
from matplotlib import font_manager  # noqa: E402
import matplotlib.pyplot as plt  # noqa: E402

# 老版本 matplotlib 只注册 Noto CJK 的 JP 子字体，且 findfont 不抛异常，
# 因此必须从已注册族名中实际存在的里挑，避免静默回退 DejaVu 造成乱码
_registered = {f.name for f in font_manager.fontManager.ttflist}
for _zh in ("Noto Sans CJK SC", "Noto Sans CJK JP", "WenQuanYi Micro Hei",
            "AR PL UMing CN", "AR PL UKai CN"):
    if _zh in _registered:
        plt.rcParams["font.sans-serif"] = [_zh, "DejaVu Sans"]
        plt.rcParams["axes.unicode_minus"] = False
        break

_THIS_DIR = os.path.dirname(os.path.abspath(__file__))
_PKG_SRC = os.path.join(_THIS_DIR, "..", "src")
if _PKG_SRC not in sys.path:
    sys.path.insert(0, _PKG_SRC)

from wave_irregular_publisher_portable import (  # noqa: E402
    compute_time_domain_h13,
    generate_jonswap_components,
)


def gen_hs_tp(t: float, hs_list, dur: float, trans: float):
    n = len(hs_list)
    cycle = dur + trans
    total = n * dur + (n - 1) * trans
    if t >= total:
        hs = hs_list[-1]
    else:
        k = min(int(t // cycle), n - 1)
        t_in = t - k * cycle
        if t_in < dur or k + 1 >= n:
            hs = hs_list[k]
        else:
            a = (t_in - dur) / trans
            hs = hs_list[k] * (1.0 - a) + hs_list[k + 1] * a
    return hs, 5.1 * math.sqrt(hs)


def h13_truth(hs: float, phase_random_seed: int = None) -> float:
    tp = 5.1 * math.sqrt(hs)
    comps = generate_jonswap_components(hs, tp, 0.0, 10, seed=42)
    return compute_time_domain_h13(comps, 600.0, 0.05)


def load_samples(path):
    t, h_err, t_err, dir_err = [], [], [], []
    with open(path) as f:
        for row in csv.reader(f):
            if not row or row[0] == "t_sec":
                continue
            try:
                t.append(float(row[0]))
                h_err.append(float(row[2]))
                t_err.append(float(row[3]))
                dir_err.append(float(row[1]))
            except (ValueError, IndexError):
                continue
    return np.array(t), np.array(h_err), np.array(t_err), np.array(dir_err)


def load_zc(path):
    fused = {}
    with open(path) as f:
        reader = csv.reader(f)
        header = next(reader, None)
        if header is None:
            return {k: np.array([]) for k in ("t", "h13", "hm0", "tp_zc", "tp_spec")}
        idx = {name: header.index(name) for name in
               ("fused_h13_m", "fused_hm0_spec_m", "fused_tp_zc_s", "fused_tp_spec_s")}
        for row in reader:
            if len(row) <= max(idx.values()):
                continue
            try:
                t = float(row[0])
            except ValueError:
                continue
            fused[t] = tuple(_nan(row[idx[k]]) for k in
                             ("fused_h13_m", "fused_hm0_spec_m", "fused_tp_zc_s", "fused_tp_spec_s"))
    if not fused:
        return {k: np.array([]) for k in ("t", "h13", "hm0", "tp_zc", "tp_spec")}
    ts = sorted(fused)
    arr = np.array([fused[t] for t in ts])
    return {"t": np.array(ts), "h13": arr[:, 0], "hm0": arr[:, 1],
            "tp_zc": arr[:, 2], "tp_spec": arr[:, 3]}


def _nan(v):
    try:
        x = float(v)
        return x if x == x else float("nan")
    except ValueError:
        return float("nan")


def _stats(vals, ref):
    vals = np.asarray(vals)
    ref = np.asarray(ref)
    ok = np.isfinite(vals)
    v, r = vals[ok], ref[ok]
    if v.size == 0:
        return {"n": 0, "est_mean": float("nan"), "bias": float("nan"),
                "rmse": float("nan"), "rel_pct": float("nan"), "nan_pct": 100.0}
    err = v - r
    rel = np.abs(err) / np.maximum(np.abs(r), 1e-9) * 100.0
    return {"n": int(v.size), "est_mean": float(v.mean()),
            "bias": float(err.mean()),
            "rmse": float(np.sqrt((err ** 2).mean())),
            "rel_pct": float(np.abs(err).mean() / max(abs(r.mean()), 1e-9) * 100.0),
            "nan_pct": float((~ok).mean() * 100.0)}


def downsample(x, y, n=1800):
    if len(x) <= n:
        return x, y
    idx = np.linspace(0, len(x) - 1, n).astype(int)
    return x[idx], y[idx]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--eval-dir", default="/home/ouc/catkin_ws/wave_eval")
    ap.add_argument("--prefix", default="wave_eval")
    ap.add_argument("--schedule", default="0.5,1.0,2.0,3.0,4.0")
    ap.add_argument("--state-dur", type=float, default=900.0)
    ap.add_argument("--trans-dur", type=float, default=60.0)
    ap.add_argument("--fft-skip", type=float, default=120.0, help="每段 FFT 统计跳过的收敛时间")
    ap.add_argument("--zc-skip", type=float, default=360.0, help="每段 ZC 统计跳过的窗口刷新时间")
    ap.add_argument("--plot-end", type=float, default=None, help="曲线横轴截止(相对t0秒)，默认调度总长+300")
    ap.add_argument("--out-dir", default=None)
    args = ap.parse_args()

    hs_list = [float(x) for x in args.schedule.split(",")]
    dur, trans = args.state_dur, args.trans_dur
    total = len(hs_list) * dur + (len(hs_list) - 1) * trans
    out_dir = args.out_dir or os.path.join(args.eval_dir, f"report_{args.prefix}")
    os.makedirs(out_dir, exist_ok=True)

    samples_path = os.path.join(args.eval_dir, f"{args.prefix}_samples.csv")
    zc_path = os.path.join(args.eval_dir, f"{args.prefix}_zc_probe.csv")
    t, h_err, t_err, dir_err = load_samples(samples_path)
    zc = load_zc(zc_path)
    t0 = t[0]

    # 真值与 FFT 估计重建（est = gen + err）
    gen_hs = np.array([gen_hs_tp(x - t0, hs_list, dur, trans)[0] for x in t])
    gen_tp = np.array([gen_hs_tp(x - t0, hs_list, dur, trans)[1] for x in t])
    fft_hs = gen_hs + h_err
    fft_tp = gen_tp + t_err
    fft_dir = 0.0 + dir_err

    h13_truth_map = {hs: h13_truth(hs) for hs in hs_list}

    # 分段统计（含调度结束后的终态长时段）
    states = []
    for k, hs in enumerate(hs_list):
        s = k * (dur + trans)
        states.append((k, hs, s, s + dur))
    states.append((len(hs_list), hs_list[-1], total, float(t[-1] - t0)))

    rows = []
    for k, hs, s0, s1 in states:
        tag = f"state_{k}(Hs={hs:.1f})" if k < len(hs_list) else f"final长时(Hs={hs_list[-1]:.1f})"
        seg_fft = (t - t0 >= s0 + args.fft_skip) & (t - t0 < s1)
        seg_zc = (zc["t"] - t0 >= s0 + args.zc_skip) & (zc["t"] - t0 < s1)
        m_fft_h = _stats(fft_hs[seg_fft], gen_hs[seg_fft])
        m_fft_t = _stats(fft_tp[seg_fft], gen_tp[seg_fft])
        m_fft_d = _stats(fft_dir[seg_fft], np.zeros(seg_fft.sum()))
        m_zc_h13 = _stats(zc["h13"][seg_zc], np.full(seg_zc.sum(), hs))
        m_zc_hm0 = _stats(zc["hm0"][seg_zc], np.full(seg_zc.sum(), hs))
        m_zc_tp = _stats(zc["tp_spec"][seg_zc], np.full(seg_zc.sum(), 5.1 * math.sqrt(hs)))
        rows.append({
            "segment": tag, "t_range_s": f"{s0:.0f}-{s1:.0f}",
            "gen_hs_spec_m": hs, "gen_h13_truth_m": h13_truth_map.get(hs, float("nan")),
            "gen_tp_s": 5.1 * math.sqrt(hs),
            "fft_hs_mean": m_fft_h["est_mean"], "fft_hs_rel_pct": m_fft_h["rel_pct"],
            "fft_hs_nan_pct": m_fft_h["nan_pct"],
            "fft_tp_mean": m_fft_t["est_mean"], "fft_tp_rmse": m_fft_t["rmse"],
            "fft_tp_nan_pct": m_fft_t["nan_pct"],
            "fft_dir_bias_deg": m_fft_d["bias"],
            "zc_h13_mean": m_zc_h13["est_mean"], "zc_h13_rel_pct_vs_spec": m_zc_h13["rel_pct"],
            "zc_hm0_mean": m_zc_hm0["est_mean"], "zc_hm0_rel_pct": m_zc_hm0["rel_pct"],
            "zc_tp_spec_mean": m_zc_tp["est_mean"], "zc_tp_rmse": m_zc_tp["rmse"],
            "zc_tp_nan_pct": m_zc_tp["nan_pct"],
        })

    stats_csv = os.path.join(out_dir, "seastate_stats.csv")
    with open(stats_csv, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)
    with open(os.path.join(out_dir, "stats.json"), "w") as f:
        json.dump(rows, f, indent=1, ensure_ascii=False)

    # ---- 曲线 ----
    plot_end = args.plot_end or (total + 300.0)
    m_fft_plot = (t - t0) < plot_end
    m_zc_plot = (zc["t"] - t0) < plot_end
    gen_hs_line = np.array([gen_hs_tp(x, hs_list, dur, trans)[0] for x in np.linspace(0, plot_end, 2000)])
    xs = np.linspace(0, plot_end, 2000)

    def shade(ax):
        for k in range(len(hs_list) + 1):
            b = k * (dur + trans)
            ax.axvline(b, color="0.7", lw=0.6, ls="--")
        for k in range(len(hs_list) - 1):
            b = k * (dur + trans) + dur
            ax.axvspan(b, b + trans, color="0.85", alpha=0.5)
        for k, hs in enumerate(hs_list):
            ax.text(k * (dur + trans) + dur / 2, 0.97, f"Hs={hs:.1f}",
                    transform=ax.get_xaxis_transform(), ha="center", va="top", fontsize=8, color="0.35")

    def gen_h13_line(x):
        # 过渡期用两端平台 H1/3 真值线性插值（H1/3 随 Hs 近似线性）
        n = len(hs_list)
        cycle = dur + trans
        k = min(int(x // cycle), n - 1)
        t_in = x - k * cycle
        if t_in < dur or k + 1 >= n:
            return h13_truth_map[hs_list[k]]
        a = (t_in - dur) / trans
        return h13_truth_map[hs_list[k]] * (1 - a) + h13_truth_map[hs_list[k + 1]] * a

    fig, ax = plt.subplots(figsize=(11, 5))
    shade(ax)
    ax.plot(xs, gen_hs_line, color="tab:blue", lw=2.0, label="生成端谱 Hs (真值)")
    ax.plot(xs, [gen_h13_line(x) for x in xs],
            color="tab:cyan", lw=1.2, ls=":", label="生成端 H1/3 真值(离线复算)")
    px, py = downsample(t[m_fft_plot] - t0, fft_hs[m_fft_plot])
    ax.plot(px, py, color="0.35", lw=1.1, ls="--", label="重建端 FFT Hs")
    px, py = downsample(zc["t"][m_zc_plot] - t0, zc["h13"][m_zc_plot])
    ax.plot(px, py, color="tab:orange", lw=1.1, ls="-.", label="重建端 ZC H1/3(融合)")
    px, py = downsample(zc["t"][m_zc_plot] - t0, zc["hm0"][m_zc_plot])
    ax.plot(px, py, color="tab:green", lw=1.1, ls="-", label="重建端 ZC Hm0(融合)")
    ax.set_xlabel("t (s)"); ax.set_ylabel("Hs (m)"); ax.set_title("波高：生成端真值 vs 重建端各方法")
    ax.legend(fontsize=8, loc="upper left"); ax.grid(alpha=0.3)
    fig.tight_layout(); fig.savefig(os.path.join(out_dir, "hs_curves.png"), dpi=130); plt.close(fig)

    fig, ax = plt.subplots(figsize=(11, 4.2))
    shade(ax)
    ax.plot(xs, [gen_hs_tp(x, hs_list, dur, trans)[1] for x in xs],
            color="tab:blue", lw=2.0, label="生成端 Tp (真值)")
    px, py = downsample(t[m_fft_plot] - t0, fft_tp[m_fft_plot])
    ax.plot(px, py, color="0.35", lw=1.1, ls="--", label="重建端 FFT Tp")
    px, py = downsample(zc["t"][m_zc_plot] - t0, zc["tp_spec"][m_zc_plot])
    ax.plot(px, py, color="tab:green", lw=1.1, ls="-", label="重建端 ZC Tp(谱)")
    px, py = downsample(zc["t"][m_zc_plot] - t0, zc["tp_zc"][m_zc_plot])
    ax.plot(px, py, color="tab:orange", lw=1.0, ls=":", label="重建端 ZC Tp(零上跨)")
    ax.set_xlabel("t (s)"); ax.set_ylabel("Tp (s)"); ax.set_title("谱峰周期：生成端真值 vs 重建端各方法")
    ax.legend(fontsize=8, loc="upper left"); ax.grid(alpha=0.3)
    fig.tight_layout(); fig.savefig(os.path.join(out_dir, "tp_curves.png"), dpi=130); plt.close(fig)

    fig, ax = plt.subplots(figsize=(11, 3.6))
    shade(ax)
    px, py = downsample(t[m_fft_plot] - t0, fft_dir[m_fft_plot])
    ax.plot(px, py, color="tab:red", lw=1.1, label="重建端 FFT 浪向")
    ax.axhline(0.0, color="tab:blue", lw=2.0, label="生成端浪向 (0°)")
    ax.set_xlabel("t (s)"); ax.set_ylabel("dir (deg)"); ax.set_title("浪向：生成端真值 vs 重建端 FFT")
    ax.legend(fontsize=8, loc="upper left"); ax.grid(alpha=0.3)
    fig.tight_layout(); fig.savefig(os.path.join(out_dir, "dir_curves.png"), dpi=130); plt.close(fig)

    seg_names = [r["segment"] for r in rows if not r["segment"].startswith("final")]
    fig, ax = plt.subplots(figsize=(9, 4.2))
    x = np.arange(len(seg_names))
    ax.bar(x - 0.2, [r["fft_hs_rel_pct"] for r in rows[:len(seg_names)]], 0.4, label="FFT")
    ax.bar(x + 0.0, [r["zc_h13_rel_pct_vs_spec"] for r in rows[:len(seg_names)]], 0.4, label="ZC H1/3")
    ax.bar(x + 0.4, [r["zc_hm0_rel_pct"] for r in rows[:len(seg_names)]], 0.4, label="ZC Hm0")
    ax.set_xticks(x); ax.set_xticklabels(seg_names, fontsize=8)
    ax.set_ylabel("|ΔHs|/Hs_gen (%)"); ax.set_title("波高平均相对误差（按海况段）")
    ax.legend(); ax.grid(alpha=0.3, axis="y")
    fig.tight_layout(); fig.savefig(os.path.join(out_dir, "hs_err_by_state.png"), dpi=130); plt.close(fig)

    print(f"输出目录: {out_dir}")
    for r in rows:
        print(f"{r['segment']}: FFT Hs rel={r['fft_hs_rel_pct']:.1f}% Tp nan={r['fft_tp_nan_pct']:.0f}% "
              f"dir bias={r['fft_dir_bias_deg']:.2f}° | ZC H13 rel={r['zc_h13_rel_pct_vs_spec']:.1f}% "
              f"Hm0 rel={r['zc_hm0_rel_pct']:.1f}% Tp rmse={r['zc_tp_rmse']:.2f}s")


if __name__ == "__main__":
    main()
