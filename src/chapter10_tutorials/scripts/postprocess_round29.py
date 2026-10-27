#!/usr/bin/env python3
"""第 2.9 轮后处理：稀疏域（9 m，1 点/m²）+ 局部空白注入。

核心问题：生成端在拟合域内制造 r=1.5 m 的数据缺失圆，比较三种形态
  g0 : 无空白（对照）
  g1 : 随机空白（每帧随机位置）
  g2 : 游走空白（中心随机游走）
对拟合精度（时域 4σ / 时域 SIG / ZC H1/3）的影响，并分离
"稀疏本身"（g0 vs R2.7）与"缺失形态"（g1/g2 vs g0）两个因素。

附加监控：grid_stats 的 used_points（空白/稀疏下探针有效点是否崩溃）。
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
OUT = os.environ.get("OUT", "/home/ouc/catkin_ws/src/docs/report/20261018_round29_holes")
G = 9.81
HS_TRUE = 4.0
WIN_LO, WIN_HI = 330.0, 620.0
MODE_LABEL = {"m0": "无空白", "m1": "随机1Hz", "m2": "游走1m/s", "m3": "双洞"}
MODE_LS = {"m0": "-", "m1": "--", "m2": ":", "m3": "-."}
DIRS = (5.0, 45.0, 90.0)


def lam_p1(hs=HS_TRUE):
    return G * (5.1 * math.sqrt(hs)) ** 2 / (2.0 * math.pi)


def detect_prefix():
    p = os.environ.get("PREFIX", "")
    if p:
        return p
    c = sorted(glob.glob(f"{EV}/r29_*_manifest.csv"))
    if c:
        return os.path.basename(c[-1]).replace("_manifest.csv", "")
    return ""


def read_manifest(pref):
    path = f"{EV}/{pref}_manifest.csv"
    if not os.path.exists(path):
        return []
    out = []
    for r in csv.DictReader(open(path)):
        try:
            out.append({"idx": int(r["idx"]), "mode": r["mode"],
                        "hs": float(r["hs"]), "dir": float(r["dir"]),
                        "prefix": r["prefix"]})
        except (KeyError, ValueError):
            continue
    return out


def read_series(path):
    if not os.path.exists(path):
        return []
    with open(path) as f:
        return list(csv.DictReader(f))


def win_med(rows, key, lo=WIN_LO, hi=WIN_HI):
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


def read_grid_used(path, lo=WIN_LO, hi=WIN_HI):
    """grid_stats.csv 行尾 used_points（末列）在窗内的中位。"""
    if not os.path.exists(path):
        return float("nan")
    rows = []
    with open(path) as f:
        for r in csv.reader(f):
            if len(r) < 2 or not r[0] or not r[0][0].isdigit():
                continue
            try:
                t = float(r[0]) / 1e9
                used = float(r[-1])
            except (ValueError, IndexError):
                continue
            rows.append((t, used))
    if not rows:
        return float("nan")
    t0 = rows[0][0]
    v = [u for t, u in rows if lo <= t - t0 < hi]
    return float(np.median(v)) if v else float("nan")


def read_echo_tail(path, nvals, lo=WIN_LO, hi=WIN_HI):
    """rosbag echo -p 风格文件：label 含逗号 ⇒ 一律按行尾 nvals 列取值。

    probe_grid.csv 行尾 5 列 = [Hm0_m, Tp_spec_s, Tm_zc_s, n_used, n_total]。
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


def collect(pref, manifest):
    rows = []
    lam = lam_p1()
    for m in manifest:
        sp = f"{EV}/{m['prefix']}_series.csv"
        r = read_series(sp)
        if not r:
            continue

        def g(k):
            return win_med(r, k)

        rec = {
            "mode": m["mode"], "dir_true": m["dir"], "prefix": m["prefix"],
            "n_rows": len(r),
            "td4s": g("hs_4sigma_ts_m"),
            "tdsig": g("hs_tdsig_m"),
            "zc": g("zc_h13_m"),
            "hm0": g("recon_hs_m"),
            "used_points": read_grid_used(f"{EV}/{m['prefix']}_grid_stats.csv"),
        }
        # 集合谱（R2.5 口径）：144 探针 η(t) → 120 s Hann 周期图集合平均 → 4√m0
        pg = read_echo_tail(f"{EV}/{m['prefix']}_probe_grid.csv", 5)
        if pg:
            rec["grid_hm0"] = pg[0]
            rec["grid_tp"] = pg[1]
            rec["grid_n_used"] = pg[3]
        else:
            rec["grid_hm0"] = float("nan")
            rec["grid_tp"] = float("nan")
            rec["grid_n_used"] = float("nan")
        rec["tdsig_selfcheck"] = (rec["tdsig"] / rec["td4s"]) if (
            np.isfinite(rec["tdsig"]) and np.isfinite(rec["td4s"]) and rec["td4s"] > 0
        ) else float("nan")
        for k in ("td4s", "tdsig", "zc", "hm0", "grid_hm0"):
            v = rec.get(k, float("nan"))
            rec[f"{k}_err"] = (v / HS_TRUE - 1.0) * 100.0 if np.isfinite(v) else float("nan")
        rows.append(rec)
    return rows


SPECS = [
    ("td4s_err", "★时域 4σ", False),
    ("tdsig_err", "★时域 SIG", False),
    ("grid_hm0_err", "★集合谱 Hm0", False),
    ("zc_err", "ZC H1/3（参考）", True),
]
MODES = ("m0", "m1", "m2", "m3")


def main():
    pref = detect_prefix()
    if not pref:
        print("未找到 r29 数据")
        return 1
    os.makedirs(OUT, exist_ok=True)
    manifest = read_manifest(pref)
    if not manifest:
        print(f"未找到 manifest：{pref}")
        return 1
    rows = collect(pref, manifest)
    if not rows:
        print(f"未找到 {pref} 的数据（可能仍在运行）")
        return 1

    print("=" * 102)
    print(f"第 2.9 轮：稀疏域 9 m / 1 点/m² / 空白注入（1Hz 刷新 + 1 m/s 游走 + 双洞）    前缀={pref}    格数={len(rows)}")
    print(f"真值 Hs={HS_TRUE} m，λp1={lam_p1():.1f} m；分析窗 [{WIN_LO:.0f},{WIN_HI:.0f}] s")
    print("=" * 102)
    print()
    print("相对误差 %（正 = 高估）")
    print(f"{'模式':<6s} {'浪向':>4s} {'n':>4s} {'探针点':>6s} {'谱探针':>6s} | "
          f"{'★时域4σ':>9s} {'★时域SIG':>9s} {'★集合谱Hm0':>10s} | {'ZC H1/3':>8s}")
    for r in sorted(rows, key=lambda x: (x["mode"], x["dir_true"])):
        up = r["used_points"]
        ups = f"{up:.0f}" if np.isfinite(up) else "nan"
        gn = r.get("grid_n_used", float("nan"))
        gns = f"{gn:.0f}" if np.isfinite(gn) else "nan"
        print(f"{r['mode']:<6s} {r['dir_true']:>4.0f} {r['n_rows']:>4d} {ups:>6s} {gns:>6s} | "
              f"{r['td4s_err']:>+8.2f}% {r['tdsig_err']:>+8.2f}% "
              f"{r['grid_hm0_err']:>+9.2f}% | {r['zc_err']:>+7.1f}%")

    # 按模式汇总
    print()
    print("=" * 102)
    print("按空白模式汇总 |误差|（每模式 3 浪向）")
    print("=" * 102)
    summary = {}
    for mode in MODES:
        sub = [r for r in rows if r["mode"] == mode]
        if not sub:
            continue
        print(f"--- {mode}（{MODE_LABEL[mode]}）---")
        summary[mode] = {}
        for k, lab, _ in SPECS:
            v = np.array([abs(r[k]) for r in sub if np.isfinite(r.get(k, np.nan))])
            if v.size == 0:
                continue
            summary[mode][k] = {"median": float(np.median(v)), "max": float(v.max()),
                                "n_le5": int((v <= 5).sum()), "n": int(v.size)}
            print(f"  {lab:<16s} 中位 {np.median(v):>6.2f}%   最大 {v.max():>6.2f}%   "
                  f"≤5%: {(v <= 5).sum()}/{v.size}")

    # 模式效应：g1-g0、g2-g0（同浪向配对差 = 空白引入的额外误差）
    print()
    print("=" * 102)
    print("空白效应（同浪向配对：模式误差 − m0 误差；正=负值方向为低估加深）")
    print("=" * 102)
    effects = {}
    base = {r["dir_true"]: r for r in rows if r["mode"] == "m0"}
    for mode in ("m1", "m2", "m3"):
        ds = {k: [] for k, _, _ in SPECS}
        detail = []
        for r in rows:
            if r["mode"] != mode or r["dir_true"] not in base:
                continue
            b = base[r["dir_true"]]
            parts = []
            for k, lab, _ in SPECS:
                if np.isfinite(r.get(k, np.nan)) and np.isfinite(b.get(k, np.nan)):
                    d = r[k] - b[k]
                    ds[k].append(d)
                    parts.append(f"{lab.split('（')[0]}{d:+.2f}%")
            detail.append(f"{r['dir_true']:.0f}°: " + "  ".join(parts))
        effects[mode] = {k: float(np.mean(v)) if v else float("nan") for k, v in ds.items()}
        print(f"--- {mode}（{MODE_LABEL[mode]}）− g0 ---")
        for line in detail:
            print("  " + line)
        print("  均值: " + "  ".join(
            f"{lab.split('（')[0]}{effects[mode][k]:+.2f}%" for k, lab, _ in SPECS))

    print()
    print("=" * 102)
    print("时域 SIG 自洽性（Hs_tdsig / Hs_4σ_ts ≈ 1）")
    print("=" * 102)
    for r in sorted(rows, key=lambda x: (x["mode"], x["dir_true"])):
        v = r["tdsig_selfcheck"]
        if np.isfinite(v):
            print(f"  {r['mode']} {r['dir_true']:>4.0f}°: 比值 {v:.4f}  （偏差 {(v-1)*100:+.2f}%）")

    # ---- 图 ----
    fig, axes = plt.subplots(1, 2, figsize=(15, 5.4))
    cmap = plt.get_cmap("viridis")
    labels = [l for _, l, _ in SPECS]
    keys = [k for k, _, _ in SPECS]
    x = np.arange(len(labels))
    for r in sorted(rows, key=lambda v: (v["mode"], v["dir_true"])):
        y = [abs(r.get(k, float("nan"))) for k in keys]
        if not np.isfinite(y).any():
            continue
        ci = DIRS.index(r["dir_true"]) / max(1, len(DIRS) - 1) * 0.85
        axes[0].plot(x, y, "o-", ms=4.5, lw=1.2, color=cmap(ci),
                     ls=MODE_LS[r["mode"]],
                     label=f"{r['mode']} {r['dir_true']:.0f}°")
    axes[0].axhline(5, color="r", ls=":", lw=1.3, label="5% 线")
    axes[0].set_yscale("log")
    axes[0].set_xticks(x)
    axes[0].set_xticklabels(labels, rotation=18, ha="right", fontsize=9)
    axes[0].set_ylabel("|相对误差| %（对数轴）")
    axes[0].set_title("各估计量误差：g0 实线 / g1 虚线 / g2 点线\n"
                      "（色=浪向；前三项口径横轴）")
    axes[0].grid(alpha=0.3, axis="y")
    axes[0].legend(fontsize=7.5, ncol=3)

    # 右图：模式×浪向的 td4s 误差柱状
    wid = 0.25
    for mi, mode in enumerate(MODES):
        vals, xs = [], []
        for di, d in enumerate(DIRS):
            rr = [r for r in rows if r["mode"] == mode and r["dir_true"] == d]
            if rr and np.isfinite(rr[0]["td4s_err"]):
                vals.append(rr[0]["td4s_err"])
                xs.append(di + (mi - 1) * wid)
        if vals:
            axes[1].bar(xs, vals, width=wid * 0.9, label=mode,
                        color=cmap(mi / 2 * 0.8), alpha=0.8)
    axes[1].axhline(0, color="k", lw=1.0)
    for yv in (5, -5):
        axes[1].axhline(yv, color="r", ls=":", lw=1.3)
    axes[1].set_xticks(range(len(DIRS)))
    axes[1].set_xticklabels([f"{d:.0f}°" for d in DIRS])
    axes[1].set_ylabel("时域 4σ 相对误差 %")
    axes[1].set_title("时域 4σ：空白模式对比（红虚线=±5%）")
    axes[1].grid(alpha=0.3, axis="y")
    axes[1].legend(fontsize=8)
    fig.tight_layout()
    fig.savefig(f"{OUT}/r29_estimators.png", dpi=130)
    plt.close(fig)

    with open(f"{OUT}/r29_stats.json", "w") as f:
        json.dump({"prefix": pref, "hs_true": HS_TRUE, "lam_p1": lam_p1(),
                   "rows": rows, "summary": summary, "effects": effects},
                  f, indent=1, ensure_ascii=False)
    cols = ["mode", "dir_true", "prefix", "n_rows", "used_points",
            "td4s", "td4s_err", "tdsig", "tdsig_err", "tdsig_selfcheck",
            "grid_hm0", "grid_hm0_err", "grid_tp", "grid_n_used",
            "zc", "zc_err", "hm0", "hm0_err"]
    with open(f"{OUT}/r29_stats.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=cols, extrasaction="ignore")
        w.writeheader()
        w.writerows(rows)
    print()
    print(f"产物目录: {OUT}/")
    return 0


if __name__ == "__main__":
    sys.exit(main())
