#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""R3.2 后处理：空白数量-精度剂量响应指标与四图。

用法：
  python3 postprocess_round3_1.py              # 处理 wave_eval/ 最新 r34_* 轮
  python3 postprocess_round3_1.py --selftest   # 合成 fixture 离线自检
"""
import csv
import glob
import math
import os
import sys

import numpy as np

import matplotlib
matplotlib.use("Agg")
import r31_plot_style  # noqa: F401  中文字体样式（须在 pyplot 之前）
import matplotlib.pyplot as plt

WIN_LO, WIN_HI = 330.0, 620.0
HS_TRUE = 4.0
HS_KEY = "hs_4sigma_ts_m"  # 时域 4σ（R2.9/2.10 主口径；analyze_grid_enable=false 下空间 4σ 列为空）

# 实现
def detect_prefix(outdir):
    cands = sorted(glob.glob(os.path.join(outdir, "r34_*_manifest.csv")), key=os.path.getmtime)
    assert cands, "wave_eval 下无 r34_*_manifest.csv"
    return os.path.basename(cands[-1])[: -len("_manifest.csv")]


def read_manifest(path):
    with open(path, newline="") as f:
        return list(csv.DictReader(f))


def _med_in_win(rows, key, lo, hi):
    """窗内中位。时间列相对化到首个有效行为 0（series/probe_grid 的 t 列可能是 UNIX 秒/纳秒）。"""
    raw = []
    for x in rows:
        try:
            t = float(x.get("t_sec", x.get("t", "nan")))
            v = float(x.get(key, "nan"))
        except (TypeError, ValueError):
            continue
        if math.isfinite(v):
            raw.append((t, v))
    if not raw:
        return float("nan")
    t0 = raw[0][0]
    vals = [v for t, v in raw if lo <= (t - t0) <= hi]
    return float(np.median(vals)) if vals else float("nan")


def read_series_med(path, key, lo, hi):
    with open(path, newline="") as f:
        return _med_in_win(csv.DictReader(f), key, lo, hi)


def read_probe_grid(path, lo, hi):
    """echo -p 风格：行尾 5 值 = [Hm0_m, Tp_spec_s, Tm_zc_s, n_probes_used, n_probes_total]。"""
    tm_raw, pu_raw = [], []
    t0 = None
    with open(path) as f:
        for line in f:
            p = line.rstrip("\n").split(",")
            if len(p) < 5:
                continue
            try:
                t = float(p[0])
                tail = [float(x) for x in p[-5:]]
            except ValueError:
                continue  # 表头/字段名行
            if t0 is None:
                t0 = t
            if t > 1e11:
                t_s = (t - t0) / 1e9
            else:
                t_s = t - t0
            tm_raw.append((t_s, tail[-3]))
            pu_raw.append((t_s, tail[-2]))
    def med(pairs):
        vals = [v for t, v in pairs if lo <= t <= hi and math.isfinite(v)]
        return float(np.median(vals)) if vals else float("nan")
    return med(tm_raw), med(pu_raw)


def read_timing_total(path, lo, hi):
    """echo -p 风格 timing.csv：每行末 8 列为 data0..7，末列 = total_points。

    时间 = 首列 %time 纳秒，相对化到首个有效行为 0。
    """
    vals, ts = [], []
    t0 = None
    with open(path) as f:
        for line in f:
            p = line.rstrip("\n").split(",")
            if len(p) < 9:
                continue
            try:
                t_ns = int(p[0])
                tail = [float(x) for x in p[-8:]]
            except ValueError:
                continue  # 字段名行/坏行
            if t0 is None:
                t0 = t_ns
            t = (t_ns - t0) / 1e9
            if lo <= t <= hi:
                vals.append(tail[-1])
                ts.append(t)
    return float(np.median(vals)) if vals else float("nan")


def collect(manifest_path, outdir, lo=WIN_LO, hi=WIN_HI, hs_true=HS_TRUE, report_dir=None):
    prefix = os.path.basename(manifest_path)[: -len("_manifest.csv")]
    mrows = read_manifest(manifest_path)
    rows = []
    for m in mrows:
        cell = m["cell"]
        base = os.path.join(outdir, "%s_%s" % (prefix, cell))
        hs_med = read_series_med(base + "_series.csv", HS_KEY, lo, hi)
        tm_med, probes_med = read_probe_grid(base + "_probe_grid.csv", lo, hi)
        # R3.2 修复：dose 主轴改 manifest 名义剩（timing_total_points 在重空洞格
        # 会给出 >36 的荒谬值，如 rn8=44、mix24=52，超全场 36 点上限，不可用）
        dose = float(m["hs"])  # R3.4：Hs 扫描——剂量轴 = 真值 Hs
        dose_timing = read_timing_total(base + "_timing.csv", lo, hi)
        n_series = 0
        n_timing = 0
        _s_ts = []
        with open(base + "_series.csv", newline="") as f:
            for x in csv.DictReader(f):
                try:
                    _s_ts.append(float(x.get("t_sec", "nan")))
                except ValueError:
                    continue
        if _s_ts:
            _s_t0 = _s_ts[0]
            n_series = sum(1 for t in _s_ts if lo <= (t - _s_t0) <= hi)
        with open(base + "_timing.csv") as f:
            t0 = None
            for line in f:
                p = line.rstrip("\n").split(",")
                if len(p) < 9:
                    continue
                try:
                    t_ns = int(p[0])
                    float(p[-1])
                except ValueError:
                    continue
                if t0 is None:
                    t0 = t_ns
                if lo <= (t_ns - t0) / 1e9 <= hi:
                    n_timing += 1
        rows.append({
            "cell": cell,
            "n_random": int(m["n_random"]),
            "n_wander": int(m["n_wander"]),
            "dose_points": dose,
            "dose_timing": dose_timing,
            "t_hs4sigma_med": hs_med,
            # R3.4：Hs 扫描——真值逐格取 manifest hs（原 HS_TRUE=4.0 钉死会得出 −50~−88% 假误差）
            "err_pct": (hs_med - dose) / dose * 100.0 if (math.isfinite(hs_med) and dose > 0) else float("nan"),
            "tm_zc_med": tm_med,
            "probes_alive_med": probes_med,
            "pub_rate": (n_series / n_timing) if n_timing > 0 else float("nan"),
            "dose_src": "manifest_hs",
            "_arm": arm_of(cell),
        })
    # Tm 参考 = m0 自身中位（R2.9 口径：ZC 平均周期自比）
    tm_ref = next((r["tm_zc_med"] for r in rows if r["cell"] == "m0"), float("nan"))
    for r in rows:
        r["tm_err_pct"] = (r["tm_zc_med"] - tm_ref) / tm_ref * 100.0 if math.isfinite(r["tm_zc_med"]) and math.isfinite(tm_ref) and tm_ref != 0 else float("nan")

    out_csv = os.path.join(outdir, "r34_dose_metrics.csv")
    keys = ["cell", "n_random", "n_wander", "dose_points", "dose_timing", "t_hs4sigma_med", "err_pct",
            "tm_zc_med", "tm_err_pct", "probes_alive_med", "pub_rate", "dose_src"]
    with open(out_csv, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=keys)
        w.writeheader()
        for r in rows:
            w.writerow({k: r[k] for k in keys})
    if report_dir:
        make_plots(rows, report_dir)
    return rows


def _scatter_err(ax, rows, key, ylabel):
    colors = {"A": "tab:blue", "B": "tab:red", "C": "tab:green", "base": "k"}
    for r in rows:
        if not math.isfinite(r.get(key, float("nan"))):
            continue
        ax.scatter(r["dose_points"], r[key], c=colors[r["_arm"]], s=48, zorder=3)
        ax.annotate(r["cell"], (r["dose_points"], r[key]), fontsize=7,
                    xytext=(3, 3), textcoords="offset points")
    ax.set_xlabel("真值 Hs (m)")
    ax.set_ylabel(ylabel)
    ax.grid(alpha=0.3)


def make_plots(rows, report_dir):
    base = os.path.join(report_dir, "fig_r34")
    # ① Hs 误差 vs 剂量
    fig, ax = plt.subplots(figsize=(7, 4.5))
    _scatter_err(ax, rows, "err_pct", "Hs(4sigma) err vs true 4.0m [%]")
    ax.set_title("R3.2 Hs error vs effective point dose")
    fig.tight_layout()
    fig.savefig(base + "_hs_err_vs_dose.png", dpi=140)
    plt.close(fig)
    # ② Tm 误差 vs 剂量
    fig, ax = plt.subplots(figsize=(7, 4.5))
    _scatter_err(ax, rows, "tm_err_pct", "Tm_zc err vs m0 [%]")
    ax.set_title("R3.2 Tm error vs effective point dose")
    fig.tight_layout()
    fig.savefig(base + "_tm_err_vs_dose.png", dpi=140)
    plt.close(fig)
    # ③ 探针存活 vs N+M
    fig, ax = plt.subplots(figsize=(7, 4.5))
    for r in rows:
        if math.isfinite(r["probes_alive_med"]):
            ax.scatter(r["n_random"] + r["n_wander"], r["probes_alive_med"],
                       c={"A": "tab:blue", "B": "tab:red", "C": "tab:green", "base": "k"}[r["_arm"]], s=48)
            ax.annotate(r["cell"], (r["n_random"] + r["n_wander"], r["probes_alive_med"]),
                        fontsize=7, xytext=(3, 3), textcoords="offset points")
    ax.set_xlabel("N_random + N_wander")
    ax.set_ylabel("probes alive (median of 9)")
    ax.grid(alpha=0.3)
    ax.set_title("R3.2 probe starvation vs hole count")
    fig.tight_layout()
    fig.savefig(base + "_probes_alive_vs_count.png", dpi=140)
    plt.close(fig)
    # ④ 发布率 vs 剂量
    fig, ax = plt.subplots(figsize=(7, 4.5))
    for r in rows:
        if math.isfinite(r["pub_rate"]):
            ax.scatter(r["dose_points"], r["pub_rate"], c="tab:purple", s=48)
            ax.annotate(r["cell"], (r["dose_points"], r["pub_rate"]),
                        fontsize=7, xytext=(3, 3), textcoords="offset points")
    ax.set_xlabel("真值 Hs (m)")
    ax.set_ylabel("publish rate (series/timing rows)")
    ax.grid(alpha=0.3)
    ax.set_title("R3.2 D-gate truncation vs dose")
    fig.tight_layout()
    fig.savefig(base + "_pubrate_vs_dose.png", dpi=140)
    plt.close(fig)


def arm_of(cell):
    if cell == "m0":
        return "base"
    if cell.startswith("rn"):
        return "A"
    if cell.startswith("wm"):
        return "B"
    return "C"


# ---------------------------------------------------------------- selftest
def _write_series(path, t0, hs, lo, hi, n=600, empty_in_win=False):
    cols = ["t_sec", "hs_4sigma_ts_m"]
    with open(path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(cols)
        rng = np.random.default_rng(0)
        _t_abs = 1792000000.0  # 模拟真实 UNIX 秒基准
        for k in range(n):
            t = lo - 100 + k * (hi - lo + 200.0) / n
            if empty_in_win and t >= lo:
                continue  # 窗内及其后全部不写（避免相对化后后半段错位入窗）
            w.writerow(["%.3f" % (_t_abs + t), "%.4f" % (hs + 0.02 * rng.standard_normal())])


def _write_probe_grid(path, t0, tm, probes, n=100, lo=WIN_LO, hi=WIN_HI):
    with open(path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["t", "Hm0_m", "Tp_spec_s", "Tm_zc_s", "n_probes_used", "n_probes_total"])
        for k in range(n):
            t = lo - 50 + k * ((hi - lo) + 100.0) / n
            w.writerow(["%.3f" % t, "1.2", "10.1", "%.3f" % (tm + 0.01 * k % 0.1), str(probes), "9"])


def _write_timing(path, t0, total_pts, lo=WIN_LO, hi=WIN_HI, n=280):
    """echo -p 风格：首行 %time 列头；每行末 8 列为 data0..7，末列=total_points。"""
    with open(path, "w", newline="") as f:
        f.write("%time,field.layout.dim0.label,field.layout.dim0.size,"
                "field.layout.dim0.stride,field.layout.data_offset,"
                "field.data0,field.data1,field.data2,field.data3,"
                "field.data4,field.data5,field.data6,field.data7\n")
        f.write("%d,analyze_ms,total_ms,analyze_fps,total_fps,best_count,res,used_points,total_points,8,8,0,11,11,90,90,97,16,93,%d\n"
                % (t0, total_pts))
        for k in range(n):
            t_ns = t0 + int((lo - 40 + k * ((hi - lo) + 80.0) / n) * 1e9)
            f.write("%d,,8,8,0,11,11,90,90,97,16,93,%d\n" % (t_ns, total_pts))


def selftest():
    base = "/tmp/r34_selftest"
    if os.path.isdir(base):
        import shutil
        shutil.rmtree(base)
    os.makedirs(base)
    repdir = os.path.join(base, "report")
    os.makedirs(repdir)

    t0 = 1792000000000000000
    cells = [
        # (cell, n_r, n_m, hs, tm, probes, total_pts, empty_in_win)
        ("m0", 0, 0, 3.95, 9.5, 9, 97, False),
        ("rn8", 8, 0, 3.20, 8.0, 2, 31, False),   # 31 故意 != 名义 25
        ("mix44", 4, 4, 3.0, 8.0, 1, 25, True),   # 窗内 series 空
    ]
    manifest = os.path.join(base, "r34_selftest_manifest.csv")
    with open(manifest, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["idx", "cell", "n_random", "n_wander", "nominal_left",
                    "hs", "dir", "prefix", "converge_sec", "measure_sec"])
        for i, (cell, n_r, n_m, *_rest) in enumerate(cells, 1):
            w.writerow([i, cell, n_r, n_m, 81, 4.0, 45, "r34_selftest_%s" % cell, 300, 300])

    for cell, n_r, n_m, hs, tm, probes, pts, empty in cells:
        p = os.path.join(base, "r34_selftest_%s" % cell)
        _write_series(p + "_series.csv", t0, hs, WIN_LO, WIN_HI, empty_in_win=empty)
        _write_probe_grid(p + "_probe_grid.csv", t0, tm, probes)
        _write_timing(p + "_timing.csv", t0, pts)

    rows = collect(manifest, base, report_dir=repdir)
    assert len(rows) == 3, rows
    by = {r["cell"]: r for r in rows}

    # 剂量轴 = manifest 名义剩（timing 实测在重空洞格给出 >36 的荒谬值，已弃用）
    assert abs(by["rn8"]["dose_points"] - 81.0) < 0.5, by["rn8"]
    assert abs(by["m0"]["dose_points"] - 81.0) < 0.5, by["m0"]

    # Hs 误差：中位口径
    assert abs(by["m0"]["err_pct"] - (-1.25)) < 0.5, by["m0"]      # 3.95/4.0-1
    assert by["rn8"]["err_pct"] < -15.0, by["rn8"]                 # 3.2 → ≈ -20%

    # Tm 参考 = m0 自身中位 → m0 的 tm_err_pct ≈ 0
    assert abs(by["m0"]["tm_err_pct"]) < 1.0, by["m0"]

    # 探针存活
    assert by["m0"]["probes_alive_med"] == 9.0
    assert by["rn8"]["probes_alive_med"] == 2.0

    # mix44：窗内无发布 → err_pct=nan，进程不崩
    assert math.isnan(by["mix44"]["err_pct"]), by["mix44"]
    assert by["mix44"]["pub_rate"] == 0.0, by["mix44"]

    # 4 图
    pngs = sorted(glob.glob(os.path.join(repdir, "*.png")))
    assert len(pngs) == 4, pngs

    # metrics csv 落盘
    assert os.path.isfile(os.path.join(base, "r34_dose_metrics.csv"))
    print("SELFTEST PASS")


def main(argv):
    if "--selftest" in argv:
        selftest()
        return 0
    outdir = os.path.join("/home/ouc/catkin_ws", "wave_eval")
    prefix = detect_prefix(outdir)
    manifest = os.path.join(outdir, "%s_manifest.csv" % prefix)
    repdir = "/home/ouc/catkin_ws/src/docs/report/20261022_round34_hssweep_probe1"
    os.makedirs(repdir, exist_ok=True)
    rows = collect(manifest, outdir, report_dir=repdir)
    make_plots(rows, repdir)
    for r in rows:
        print(r)
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
