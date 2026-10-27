#!/usr/bin/env python3
"""第 2.7 轮后处理：A→C 跨机 / 拟合域极缩（L=20、12 m）/ 样本外外推验证。

本轮两个核心问题：
  1. 把拟合域推到 L=20、12 m（Hs=4.0 ⇒ L/λp1 = 0.123、0.074，**越出** R2.6 的
     验证范围 [0.185, 2.46]），各估计量还成立吗？
  2. 弃用"两个事后系数修正"（k_ap 孔径反卷积、c_int 口径标定表）后，**时域**
     解法（时域 4σ、时域 SIG）能否独立达到同等精度？

估计量口径（实现见 src/wave_reconstruction_method_probe_grid.py）：
  ★时域 4σ  : Hs = 4σ，σ = 探针 η(t) 时间标准差中值。恒等式 Hs=4√m0，零系数。
  ★时域 SIG : Hs = 4·A_sig/1.4991，A_sig = 探针 η(t) 的 |η| top-1/3 均值。
              1.4991 = E[top-1/3|N(0,σ²)|]/σ，**半正态解析常数**（非标定）。
  [对照] 空间 4σ    : 单帧全域 RMS × 4（受孔径几何抑制，域依赖强）
  [对照] SIG 2·A_sig: 单帧全域 |z−z̄| top-1/3 × 2（口径错 −25% + 孔径抑制）
  [对照] k_ap 反卷积 : 4σ / k_ap（零拟合参数，但需谱+测向+包围盒）
  [对照] c_int 口径表: H1/3 / c_int(Hs)（表由 R2.6 真值标定，实测不可迁移）
"""
import csv
import glob
import json
import math
import os
import sys

import numpy as np

_SRC = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "src")
if _SRC not in sys.path:
    sys.path.insert(0, _SRC)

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
OUT = os.environ.get("OUT", "/home/ouc/catkin_ws/src/docs/report/20261016_round27_domain_extreme")
G = 9.81
HS_TRUE = 4.0
# 分析窗：探针滑窗 300 s 填满后取后段（避开未收敛区与收尾段）
WIN_LO, WIN_HI = 330.0, 620.0
COND_DIR = {"c1": 5.0, "c2": 45.0, "c3": 90.0}
# 实测孔径（A 机生成 S×S 方域居中；留 1 m 边缘保护 ⇒ Lx≈S-0.4）
DOMAIN_APERTURE = {20: (19.6, 20.0), 12: (11.6, 12.0)}


def lam_p1(hs=HS_TRUE):
    """风浪主峰波长 λp1 = g·Tp1²/2π，Tp1 = 5.1√Hs。"""
    return G * (5.1 * math.sqrt(hs)) ** 2 / (2.0 * math.pi)


def detect_prefix():
    p = os.environ.get("PREFIX", "")
    if p:
        return p
    c = sorted(glob.glob(f"{EV}/r27_*_manifest.csv"))
    if c:
        return os.path.basename(c[-1]).replace("_manifest.csv", "")
    c = sorted(glob.glob(f"{EV}/r27_*_c1_L20_series.csv"))
    return os.path.basename(c[-1]).split("_c1_L20_series.csv")[0] if c else ""


def read_series(path):
    if not os.path.exists(path):
        return []
    with open(path) as f:
        return list(csv.DictReader(f))


def win_med(rows, key, lo=WIN_LO, hi=WIN_HI):
    """分析窗内的中位（跳过空/NaN/缺列）。"""
    if not rows:
        return float("nan")
    try:
        t0 = float(rows[0]["t_sec"])
    except (ValueError, KeyError):
        return float("nan")
    v = []
    for r in rows:
        try:
            if not (lo <= float(r["t_sec"]) - t0 < hi):
                continue
            f = float(r[key])
        except (ValueError, KeyError, TypeError):
            continue
        if np.isfinite(f):
            v.append(f)
    return float(np.median(v)) if v else float("nan")


def k_ap_theory(hs, Lx, Ly, theta_deg, fmin=0.01, fmax=2.0):
    """由解析 Ochi 双峰谱算 k_ap（零参数），用于与实测孔径修正量对照。"""
    from wave_irregular_publisher_portable import ochi_hubble_bimodal_spectrum
    t1 = 5.1 * math.sqrt(hs)
    w1, w2 = 2.0 * math.pi / t1, 2.0 * math.pi / (2.0 * t1)
    om = np.linspace(0.5 * min(w1, w2), 3.0 * w1, 4000)
    fr = om / (2.0 * math.pi)
    Sf = np.array([ochi_hubble_bimodal_spectrum(o, hs, t1, 2.0 * t1, 0.35, 1.5, 3.0)
                   / (2.0 * math.pi) for o in om])
    m = (fr >= fmin) & (fr <= fmax) & (Sf > 0)
    f, s = fr[m], Sf[m]
    if f.size < 4:
        return float("nan")
    df = float(f[1] - f[0])
    e = s * df
    lam = G / (2.0 * math.pi * f ** 2)
    th = math.radians(theta_deg)

    def sn(x):
        return 1.0 if abs(x) < 1e-12 else math.sin(x) / x

    a = np.pi * Lx * math.cos(th) / lam
    b = np.pi * Ly * math.sin(th) / lam
    sup = 1.0 - np.array([sn(v) for v in a]) ** 2 * np.array([sn(v) for v in b]) ** 2
    return math.sqrt(max(float((e * sup).sum() / e.sum()), 1e-9))


def read_echo_tail(path, nvals, lo=WIN_LO, hi=WIN_HI):
    """读 rosbag echo -p 风格文件的行尾 nvals 列，返回分析窗内各列中位。

    坑：`field.layout.dim0.label` 的文本自带逗号（如 "Hs_apod_m,Hs_raw_m,..."），
    使首行元数据字段数不定，故一律按**行尾**取值，不用固定列索引。
    """
    if not os.path.exists(path):
        return None
    rows = []
    with open(path) as f:
        for r in csv.reader(f):
            if len(r) < nvals + 1 or not r[0] or not r[0][0].isdigit():
                continue
            try:
                t = float(r[0]) / 1e9
                v = [float(x) for x in r[-nvals:]]
            except (ValueError, IndexError):
                continue
            rows.append((t, v))
    if not rows:
        return None
    t0 = rows[0][0]
    sel = [v for t, v in rows if lo <= t - t0 < hi]
    if not sel:
        return None
    arr = np.array(sel, dtype=float)
    return [float(np.median(arr[:, i])) for i in range(nvals)]


def collect(pref):
    rows = []
    lam = lam_p1()
    for cid, dtrue in COND_DIR.items():
        for L in (20, 12):
            r = read_series(f"{EV}/{pref}_{cid}_L{L}_series.csv")
            if not r:
                continue

            def g(k):
                return win_med(r, k)

            rec = {
                "cid": cid, "dir_true": dtrue, "L": L,
                "L_over_lam": L / lam, "lam_p1": lam, "n_rows": len(r),
                # —— 本质解法（零标定常数）——
                "td4s": g("hs_4sigma_ts_m"),
                "tdsig": g("hs_tdsig_m"),
                # —— 对照：旧口径 ——
                "sig": g("sig_hs_m"),
                "sp4s": g("hs_4sigma_m"),
                "zc": g("zc_h13_m"),
                "apod": g("hs_apod_m"),
                "zccal": g("hs_zc_cal_m"),
                "hm0": g("recon_hs_m"),
            }
            # k_ap 与实测孔径从 params_hs_apod 直接读（series.csv 不含 k_ap 列）
            # 字段序: [Hs_apod_m, Hs_raw_m, k_ap, sigma_m, domain_x_m, domain_y_m]
            ap = read_echo_tail(f"{EV}/{pref}_{cid}_L{L}_params_hs_apod.csv", 6)
            if ap:
                rec["apod_msg"] = ap[0]
                rec["k_ap_meas"] = ap[2]
                rec["sigma_apod"] = ap[3]
                rec["Lx_meas"] = ap[4]
                rec["Ly_meas"] = ap[5]
            else:
                rec["apod_msg"] = float("nan")
                rec["k_ap_meas"] = float("nan")
                rec["sigma_apod"] = float("nan")
                rec["Lx_meas"] = DOMAIN_APERTURE[L][0]
                rec["Ly_meas"] = DOMAIN_APERTURE[L][1]
            rec["k_ap_theory"] = k_ap_theory(
                HS_TRUE, rec["Lx_meas"], rec["Ly_meas"], dtrue)
            rec["aperture_area"] = rec["Lx_meas"] * rec["Ly_meas"]
            # 时域 SIG 自洽性：Hs_tdsig / Hs_4σ_ts 应 ≈ 1（两者同源同窗）
            rec["tdsig_selfcheck"] = (rec["tdsig"] / rec["td4s"]) if (
                np.isfinite(rec["tdsig"]) and np.isfinite(rec["td4s"]) and rec["td4s"] > 0
            ) else float("nan")
            for k in ("td4s", "tdsig", "sig", "sp4s", "zc", "apod", "zccal", "hm0"):
                v = rec.get(k, float("nan"))
                rec[f"{k}_err"] = (v / HS_TRUE - 1.0) * 100.0 if np.isfinite(v) else float("nan")
            rows.append(rec)
    return rows


SPECS = [
    ("td4s_err", "★时域 4σ", False),
    ("tdsig_err", "★时域 SIG", False),
    ("zc_err", "ZC H1/3（参考）", True),
]


def main():
    pref = detect_prefix()
    if not pref:
        print("未找到 r27 数据")
        return 1
    os.makedirs(OUT, exist_ok=True)
    rows = collect(pref)
    if not rows:
        print(f"未找到 {pref} 的数据（可能仍在运行）")
        return 1

    print("=" * 102)
    print(f"第 2.7 轮：A→C 跨机 / 拟合域极缩    前缀={pref}    格数={len(rows)}")
    print(f"真值 Hs={HS_TRUE} m，λp1={lam_p1():.1f} m；分析窗 [{WIN_LO:.0f},{WIN_HI:.0f}] s")
    print("=" * 102)
    print()
    print("相对误差 %（正 = 高估）")
    print(f"{'dir':>4s} {'L':>3s} {'L/λp1':>7s} {'n':>4s} | {'★时域4σ':>9s} {'★时域SIG':>9s} | "
          f"{'ZC H1/3':>8s}")
    for r in sorted(rows, key=lambda x: (x["dir_true"], -x["L"])):
        print(f"{r['dir_true']:>4.0f} {r['L']:>3d} {r['L_over_lam']:>7.3f} {r['n_rows']:>4d} | "
              f"{r['td4s_err']:>+8.2f}% {r['tdsig_err']:>+8.2f}% | "
              f"{r['zc_err']:>+7.1f}%")

    print()
    print("=" * 102)
    print("|误差| 汇总（6 格）—— 时域口径 vs 参考口径")
    print("=" * 102)
    print(f"{'口径':<16s} {'中位':>8s} {'最大':>8s} {'≤5%':>8s} {'≤10%':>8s} {'需标定常数':>11s}")
    summary = {}
    for k, lab, needcal in SPECS:
        v = np.array([abs(r[k]) for r in rows if np.isfinite(r.get(k, np.nan))])
        if v.size == 0:
            continue
        summary[k] = {"median": float(np.median(v)), "max": float(v.max()),
                      "n_le5": int((v <= 5).sum()), "n_le10": int((v <= 10).sum()),
                      "n": int(v.size), "needs_calibration": bool(needcal)}
        print(f"{lab:<16s} {np.median(v):>7.2f}% {v.max():>7.2f}% "
              f"{(v<=5).sum():>3d}/{v.size:<4d} {(v<=10).sum():>3d}/{v.size:<4d} "
              f"{'是' if needcal else '否':>11s}")

    print()
    print("=" * 102)
    print("域依赖：L 20 → 12 m 的误差变化（逐工况）")
    print("=" * 102)
    print(f"{'口径':<16s} " + " ".join(f"{d:>8.0f}°" for d in COND_DIR.values())
          + f"{'均值':>10s}")
    for k, lab, _ in SPECS:
        ds = []
        for cid in COND_DIR:
            a = [r for r in rows if r["cid"] == cid and r["L"] == 20]
            b = [r for r in rows if r["cid"] == cid and r["L"] == 12]
            if a and b and np.isfinite(a[0].get(k, np.nan)) and np.isfinite(b[0].get(k, np.nan)):
                ds.append(b[0][k] - a[0][k])
        if ds:
            print(f"{lab:<16s} " + " ".join(f"{d:>+7.2f}%" for d in ds)
                  + f"{np.mean(ds):>+9.2f}%")

    print()
    print("=" * 102)
    print("时域 SIG 自洽性：Hs_tdsig / Hs_4σ_ts 应恒为 1.000（两者同源同窗）")
    print("=" * 102)
    for r in sorted(rows, key=lambda x: (x["dir_true"], -x["L"])):
        v = r["tdsig_selfcheck"]
        if np.isfinite(v):
            print(f"  {r['dir_true']:>4.0f}° L{r['L']:>3d}: 比值 {v:.4f}  （偏差 {(v-1)*100:+.2f}%）")

    # ---- 图 1：估计量误差 ----
    labels = [l for _, l, _ in SPECS]
    keys = [k for k, _, _ in SPECS]
    fig, axes = plt.subplots(1, 2, figsize=(15, 5.4))
    cmap = plt.get_cmap("viridis")
    x = np.arange(len(labels))
    for r in sorted(rows, key=lambda v: (v["dir_true"], -v["L"])):
        y = [abs(r.get(k, float("nan"))) for k in keys]
        if not np.isfinite(y).any():
            continue
        axes[0].plot(x, y, "o-", ms=4.5, lw=1.2,
                     color=cmap((r["dir_true"] / 90.0) * 0.85),
                     alpha=0.95 if r["L"] == 20 else 0.55,
                     ls="-" if r["L"] == 20 else "--",
                     label=f"{r['dir_true']:.0f}°/L{r['L']}m")
    axes[0].axhline(5, color="r", ls=":", lw=1.3, label="5% 线")
    axes[0].set_yscale("log")
    axes[0].set_xticks(x)
    axes[0].set_xticklabels(labels, rotation=22, ha="right", fontsize=8.5)
    axes[0].set_ylabel("|相对误差| %（对数轴）")
    axes[0].set_title("各估计量误差：L=20 m（实线） vs L=12 m（虚线）\n"
                      "前两项为本质解法（零标定常数）")
    axes[0].grid(alpha=0.3, axis="y")
    axes[0].legend(fontsize=7.5, ncol=2)

    parts, plabs = [], []
    for k, lab, _ in SPECS:
        v = np.array([r[k] for r in rows if np.isfinite(r.get(k, np.nan))])
        if v.size:
            parts.append(v)
            plabs.append(lab)
    if parts:
        bp = axes[1].boxplot(parts, labels=plabs, showfliers=True, patch_artist=True)
        for i, b in enumerate(bp["boxes"]):
            b.set_facecolor(cmap(i / max(1, len(parts) - 1) * 0.7))
            b.set_alpha(0.6)
    axes[1].axhline(0, color="k", lw=1.0)
    for y in (5, -5):
        axes[1].axhline(y, color="r", ls=":", lw=1.3)
    axes[1].set_ylabel("相对误差 %")
    axes[1].set_title("时域口径（前两项）与参考口径 ZC H1/3")
    axes[1].grid(alpha=0.3, axis="y")
    fig.tight_layout()
    fig.savefig(f"{OUT}/r27_estimators.png", dpi=130)
    plt.close(fig)

    with open(f"{OUT}/r27_stats.json", "w") as f:
        json.dump({"prefix": pref, "hs_true": HS_TRUE, "lam_p1": lam_p1(),
                   "rows": rows, "summary": summary}, f, indent=1, ensure_ascii=False)
    cols = ["cid", "dir_true", "L", "L_over_lam", "lam_p1", "n_rows",
            "td4s", "td4s_err", "tdsig", "tdsig_err", "tdsig_selfcheck",
            "apod", "apod_err", "zccal", "zccal_err", "zc", "zc_err",
            "sp4s", "sp4s_err", "sig", "sig_err", "hm0", "hm0_err",
            "k_ap_meas", "k_ap_theory", "sigma_apod",
            "Lx_meas", "Ly_meas", "aperture_area", "apod_msg"]
    with open(f"{OUT}/r27_stats.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=cols, extrasaction="ignore")
        w.writeheader()
        w.writerows(rows)
    print()
    print(f"产物目录: {OUT}/")
    return 0


if __name__ == "__main__":
    sys.exit(main())
