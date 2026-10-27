#!/usr/bin/env python3
"""第 2.10 轮后处理：延伸场（29×9 m，1 点/m²）+ 局部空白注入。

在 R2.9（9×9 m 紧凑域）基础上：
  - 主臂 c9：拟合域 9×9 m（延伸区被裁剪）→ 与 R2.9 直接对照"延伸是否改变伤害"
  - 探索臂 c29：不裁剪（拟合 29×9 m，d45）→ 洞被干净翼带稀释后的效应
  - 点云对比：m0/m1/m2（d45 c9）快照俯视对比（同相位，同种子 ⇒ 波场相同，仅洞不同）

产物：r210_stats.csv / r210_stats.json / r210_estimators.png / r210_cloud_compare.png
"""
import ast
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
OUT = os.environ.get(
    "OUT",
    "/home/ouc/catkin_ws/src/docs/report/20261019_round210_holes_ext")
R29_PREFIX = os.environ.get("R29_PREFIX", "r29_20261018_171924")
G = 9.81
HS_TRUE = 4.0
WIN_LO, WIN_HI = 330.0, 620.0
MODE_LABEL = {"m0": "无空白", "m1": "随机1Hz", "m2": "游走1m/s"}
MODE_LS = {"m0": "-", "m1": "--", "m2": ":"}
DIRS = (5.0, 45.0, 90.0)


def lam_p1(hs=HS_TRUE):
    return G * (5.1 * math.sqrt(hs)) ** 2 / (2.0 * math.pi)


def detect_prefix():
    p = os.environ.get("PREFIX", "")
    if p:
        return p
    c = sorted(glob.glob(f"{EV}/r210_*_manifest.csv"))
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
            out.append({"idx": int(r["idx"]),
                        "arm": r.get("arm", "c9"),
                        "mode": r["mode"],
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
    for m in manifest:
        sp = f"{EV}/{m['prefix']}_series.csv"
        r = read_series(sp)
        if not r:
            continue

        def g(k):
            return win_med(r, k)

        rec = {
            "arm": m.get("arm", "c9"),
            "mode": m["mode"], "dir_true": m["dir"], "prefix": m["prefix"],
            "n_rows": len(r),
            "td4s": g("hs_4sigma_ts_m"),
            "tdsig": g("hs_tdsig_m"),
            "zc": g("zc_h13_m"),
            "hm0": g("recon_hs_m"),
            "used_points": read_grid_used(f"{EV}/{m['prefix']}_grid_stats.csv"),
        }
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


def paired_effects(rows, modes=("m1", "m2")):
    """返回 {mode: {key: [同浪向配对差…]}}（arm 内部配对）。"""
    effects = {}
    for mode in modes:
        base = {r["dir_true"]: r for r in rows if r["mode"] == "m0"}
        ds = {k: [] for k, _, _ in SPECS}
        for r in rows:
            if r["mode"] != mode or r["dir_true"] not in base:
                continue
            b = base[r["dir_true"]]
            for k, _, _ in SPECS:
                if np.isfinite(r.get(k, np.nan)) and np.isfinite(b.get(k, np.nan)):
                    ds[k].append(r[k] - b[k])
        effects[mode] = {k: float(np.mean(v)) if v else float("nan")
                         for k, v in ds.items()}
    return effects


def print_block(title, rows, effects):
    print("=" * 104)
    print(title)
    print("=" * 104)
    print(f"{'模式':<6} {'浪向':>4} {'n':>4} {'探针点':>6} {'谱探针':>6} | "
          f"{'★时域4σ':>9} {'★时域SIG':>9} {'★集合谱Hm0':>10} | {'ZC H1/3':>8}")
    for r in sorted(rows, key=lambda x: (x["mode"], x["dir_true"])):
        up = r["used_points"]
        ups = f"{up:.0f}" if np.isfinite(up) else "nan"
        gn = r.get("grid_n_used", float("nan"))
        gns = f"{gn:.0f}" if np.isfinite(gn) else "nan"
        print(f"{r['mode']:<6} {r['dir_true']:>4.0f} {r['n_rows']:>4} {ups:>6} {gns:>6} | "
              f"{r['td4s_err']:>+8.2f}% {r['tdsig_err']:>+8.2f}% "
              f"{r['grid_hm0_err']:>+9.2f}% | {r['zc_err']:>+7.1f}%")
    print()
    for mode in ("m1", "m2"):
        if mode not in effects:
            continue
        e = effects[mode]
        print(f"--- {mode}（{MODE_LABEL[mode]}）− m0 均值: " + "  ".join(
            f"{lab.split('（')[0]}{e[k]:+.2f}%" for k, lab, _ in SPECS))


def load_r29_rows():
    man = read_manifest(R29_PREFIX)
    if not man:
        return []
    return collect(R29_PREFIX, man)


def main():
    pref = detect_prefix()
    if not pref:
        print("未找到 r210 数据")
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

    rows_c9 = [r for r in rows if r.get("arm", "c9") == "c9"]
    rows_c29 = [r for r in rows if r.get("arm") == "c29"]

    print("=" * 104)
    print(f"第 2.10 轮：延伸场 29×9 m / 1 点/m² / 空白注入（1Hz 随机 + 1 m/s 游走，中心约束 9×9）"
          f"    前缀={pref}    格数={len(rows)}")
    print(f"真值 Hs={HS_TRUE} m，λp1={lam_p1():.1f} m；分析窗 [{WIN_LO:.0f},{WIN_HI:.0f}] s")
    print("=" * 104)
    print()

    eff_c9 = paired_effects(rows_c9)
    print_block("主臂 c9（拟合域 9×9 m，延伸区被裁剪）——相对误差 %", rows_c9, eff_c9)

    eff_c29 = {}
    if rows_c29:
        print()
        eff_c29 = paired_effects(rows_c29)
        print_block("探索臂 c29（不裁剪，拟合 29×9 m，仅 45°）——相对误差 %", rows_c29, eff_c29)

    # ---- R2.9 基线对照 ----
    r29 = load_r29_rows()
    print()
    print("=" * 104)
    print(f"跨轮对照：R2.9（9×9 紧凑域，{R29_PREFIX}） vs R2.10-c9（延伸场+9×9 拟合）")
    print("空白配对效应均值 %（模式 − m0；负 = 低估加深）")
    print("=" * 104)
    eff29 = paired_effects(r29) if r29 else {}
    for mode in ("m1", "m2"):
        e_new = eff_c9.get(mode, {})
        e_old = eff29.get(mode, {})
        print(f"--- {mode}（{MODE_LABEL[mode]}）---")
        print(f"    {'口径':<14} {'R2.9(9m)':>10} {'R2.10-c9(29m生成)':>18} {'变化':>8}")
        for k, lab, _ in SPECS:
            vo, vn = e_old.get(k, float("nan")), e_new.get(k, float("nan"))
            dv = (vn - vo) if (np.isfinite(vo) and np.isfinite(vn)) else float("nan")
            print(f"    {lab:<14} {vo:>+9.2f}% {vn:>+17.2f}% {dv:>+7.2f}pt")

    # ---- 时域 SIG 自洽性 ----
    print()
    print("时域 SIG 自洽性（Hs_tdsig / Hs_4σ_ts ≈ 1）")
    for r in sorted(rows, key=lambda x: (x["arm"], x["mode"], x["dir_true"])):
        v = r["tdsig_selfcheck"]
        if np.isfinite(v):
            print(f"  [{r.get('arm','c9')}] {r['mode']} {r['dir_true']:>4.0f}°: "
                  f"比值 {v:.4f}  （偏差 {(v-1)*100:+.2f}%）")

    # ---- 图 1：估计量误差 ----
    fig, axes = plt.subplots(1, 2, figsize=(15, 5.4))
    cmap = plt.get_cmap("viridis")
    labels = [l for _, l, _ in SPECS]
    keys = [k for k, _, _ in SPECS]
    x = np.arange(len(labels))
    for r in sorted(rows_c9, key=lambda v: (v["mode"], v["dir_true"])):
        y = [abs(r.get(k, float("nan"))) for k in keys]
        if not np.isfinite(y).any():
            continue
        ci = DIRS.index(r["dir_true"]) / max(1, len(DIRS) - 1) * 0.85
        axes[0].plot(x, y, "o-", ms=4.5, lw=1.2, color=cmap(ci),
                     ls=MODE_LS.get(r["mode"], "-"),
                     label=f"{r['mode']} {r['dir_true']:.0f}°")
    axes[0].axhline(5, color="r", ls=":", lw=1.3, label="5% 线")
    axes[0].set_yscale("log")
    axes[0].set_xticks(x)
    axes[0].set_xticklabels(labels, rotation=18, ha="right", fontsize=9)
    axes[0].set_ylabel("|相对误差| %（对数轴）")
    axes[0].set_title("主臂 c9：各估计量误差（实线=m0 / 虚线=m1 / 点线=m2）")
    axes[0].grid(alpha=0.3, axis="y")
    axes[0].legend(fontsize=7.5, ncol=3)

    if r29:
        # 右图：R2.9 vs R2.10 的配对效应柱状
        wid = 0.35
        for mi, (lab, eff) in enumerate((("R2.9 (9m 域)", eff29),
                                         ("R2.10-c9 (29m 生成)", eff_c9))):
            for ki, k in enumerate([k for k, _, _ in SPECS][:3]):
                vals = [abs(eff.get(m, {}).get(k, float("nan"))) for m in ("m1", "m2")]
                xs = np.arange(2) + (mi - 0.5) * wid + 0
                axes[1].bar(xs + (ki - 1) * 0.0, vals, width=wid * 0.85,
                            label=f"{lab}", alpha=0.5 + 0.4 * mi,
                            color=cmap(0.2 + 0.5 * mi))
                break  # 只画时域 4σ，避免过密
    axes[1].set_xticks(range(2))
    axes[1].set_xticklabels(["m1 随机1Hz", "m2 游走1m/s"])
    axes[1].set_ylabel("|时域4σ 配对效应| %")
    axes[1].set_title("空白伤害：R2.9 vs R2.10 延伸场（时域4σ）")
    axes[1].grid(alpha=0.3, axis="y")
    axes[1].legend(fontsize=8)
    fig.tight_layout()
    fig.savefig(f"{OUT}/r210_estimators.png", dpi=130)
    plt.close(fig)

    # ---- 图 2：点云对比（d45 c9，同相位快照） ----
    try:
        snaps = {}
        for mode in ("m0", "m1", "m2"):
            fs = sorted(glob.glob(f"{EV}/{pref}_{mode}_d45_c9_snaps/snap_*.npz"))
            if len(fs) > 8:
                snaps[mode] = fs
        if len(snaps) == 3:
            idxs = [6, 14]
            fig2, axes2 = plt.subplots(len(idxs), 3, figsize=(15, 5.2 * len(idxs) / 2))
            axes2 = np.atleast_2d(axes2)
            vmin, vmax = -HS_TRUE * 0.9, HS_TRUE * 0.9
            for row_i, si in enumerate(idxs):
                for col_i, mode in enumerate(("m0", "m1", "m2")):
                    ax = axes2[row_i][col_i]
                    d = np.load(snaps[mode][si])
                    xx, yy, zz = d["x"], d["y"], d["z"]
                    sc = ax.scatter(xx, yy, c=zz, s=14, cmap="RdBu_r",
                                    vmin=vmin, vmax=vmax)
                    ax.add_patch(plt.Circle((0, 0), 4.5, fill=False,
                                            color="k", ls="--", lw=1.0))
                    ax.set_xlim(-15.2, 15.2)
                    ax.set_ylim(-5.2, 5.2)
                    ax.set_aspect("equal")
                    ax.set_title(f"{MODE_LABEL[mode]}（{mode}）  t={float(d['t']):.0f}s  "
                                 f"n={xx.size}", fontsize=10)
                    ax.set_xlabel("x (m)")
                    ax.set_ylabel("y (m)")
                    if row_i == 0 and col_i == 2:
                        pass
            fig2.colorbar(sc, ax=axes2.ravel().tolist(), shrink=0.8,
                          label="波面高程 z (m)")
            fig2.suptitle("点云对比（d45，同相位：同种子同调度 ⇒ 波场相同，仅空白不同；"
                          "虚线圆=9×9 拟合域，两侧 10 m 为延伸区）", fontsize=12)
            fig2.savefig(f"{OUT}/r210_cloud_compare.png", dpi=130,
                         bbox_inches="tight")
            plt.close(fig2)
            print(f"\n点云对比图: {OUT}/r210_cloud_compare.png（快照 idx {idxs}）")
        else:
            print("\n（快照不足 3 模式，跳过点云对比图）")
    except Exception as exc:  # noqa: BLE001
        print(f"点云对比图失败: {exc}")

    # ---- 落盘 ----
    with open(f"{OUT}/r210_stats.json", "w") as f:
        json.dump({"prefix": pref, "hs_true": HS_TRUE, "lam_p1": lam_p1(),
                   "rows": rows, "effects_c9": eff_c9, "effects_c29": eff_c29,
                   "effects_r29": eff29},
                  f, indent=1, ensure_ascii=False, default=float)
    cols = ["arm", "mode", "dir_true", "prefix", "n_rows", "used_points",
            "td4s", "td4s_err", "tdsig", "tdsig_err", "tdsig_selfcheck",
            "grid_hm0", "grid_hm0_err", "grid_tp", "grid_n_used",
            "zc", "zc_err", "hm0", "hm0_err"]
    with open(f"{OUT}/r210_stats.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=cols, extrasaction="ignore")
        w.writeheader()
        w.writerows(rows)
    print()
    print(f"产物目录: {OUT}/")
    return 0


if __name__ == "__main__":
    sys.exit(main())
