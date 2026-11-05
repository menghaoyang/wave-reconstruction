#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""第 5.3 轮（r53v）：集合谱能量口径在线验证的分析脚本

读 wave_eval/<prefix>_*，输出每格五口径相对误差：
  ① 时域 4σ      series.hs_4sigma_ts_m
  ② 时域 SIG     series.hs_tdsig_m
  ③ 上跨零点     series.zc_h13_m
  ④ 集合谱(新)   probe_spec_diag.data0 = Hm0_var（variance 口径，发布值）
  ④' 集合谱(旧)  probe_spec_diag.data1 = Hm0_spec_raw（spectral 口径）
  capture_ratio  probe_spec_diag.data2（谱链路采能率）

真值：Hs 由文件名 h40/h30/h20/h10/h05 解析；Tm01 用解析 Ochi 双峰谱矩。

用法：
  python3 tools/analyze_round5_3_spec_level.py r53v_20261101_220644
  python3 tools/analyze_round5_3_spec_level.py r53v_20261101_220644 --win 400 900
"""
import csv
import glob
import math
import os
import re
import statistics
import sys

WAVE_EVAL = "/home/ouc/catkin_ws/wave_eval"
CELL_HS = {"h40": 4.0, "h30": 3.0, "h20": 2.0, "h10": 1.0, "h05": 0.5}
# 解析 Ochi 双峰谱矩 Tm01（R3.9 校准口径）：按 Hs 查表
TM01_TRUE = {4.0: 10.696510407383242, 3.0: 9.263454433498072,
             2.0: 7.556, 1.0: 5.35, 0.5: 3.78}


def med(v):
    v = [x for x in v if x is not None and not (isinstance(x, float) and math.isnan(x))]
    return statistics.median(v) if v else None


def read_echo_csv(path):
    """rosbag/rostopic echo -p 风格（MultiArray 展开）。

    ★ 坑：header 只有 11 列（%time + 5 个 dim 字段 + 6 个 data 字段），
    但**数据行有 16 列**（label 行的文本自带逗号，使 label 被拆成多列）。
    因此必须从 header 中数 `field.data\\d+` 的个数 k，按**行尾 k 列**取值。
    返回 (labels, rows_of_tail_values, t0)。"""
    if not os.path.exists(path):
        return [], [], None
    raw = [ln.rstrip("\n").split(",") for ln in open(path) if ln.strip()]
    if len(raw) < 2:
        return [], [], None
    hdr = raw[0]
    data_idx = [c for c in hdr if re.match(r"field\.data\d+$", c)]
    k = len(data_idx)
    if k == 0:
        k = len(hdr) - 6  # 兼容非展开格式
    # label 行：data 列之前的文本（可能被逗号拆开），取前 k 个有意义的标签
    labels = []
    if len(raw[1]) > k:
        labels = raw[1][1:1 + max(len(hdr) - 6, k)]
    rows, t0 = [], None
    for r in raw[2:]:
        if len(r) < k + 1:
            continue
        try:
            t = float(r[0]) / 1e9
            vals = [float(x) for x in r[-k:]]
        except (ValueError, TypeError):
            continue
        if t0 is None:
            t0 = t
        rows.append((t, vals))  # 绝对时间，由调用方统一对齐
    return labels, rows, t0


def series_col(path, name):
    """series.csv 是正常 CSV（t_sec 为绝对 epoch 秒）。"""
    if not os.path.exists(path):
        return []
    out = []
    for r in csv.DictReader(open(path)):
        v = r.get(name, "")
        try:
            f = float(v)
        except (ValueError, TypeError):
            continue
        if not math.isnan(f):
            out.append((float(r["t_sec"]), f))
    if not out:
        return []
    return out  # 绝对时间（epoch 秒），统一由调用方位移


def win(seq, t0, t1):
    return [v for t, v in seq if t0 <= t <= t1]


def main():
    if len(sys.argv) < 2:
        print(__doc__)
        return 1
    prefix = sys.argv[1]
    t0, t1 = 400.0, 900.0
    if "--win" in sys.argv:
        i = sys.argv.index("--win")
        t0, t1 = float(sys.argv[i + 1]), float(sys.argv[i + 2])

    files = sorted(glob.glob(os.path.join(WAVE_EVAL, f"{prefix}_*_series.csv")))
    if not files:
        print(f"未找到 {prefix}_*_series.csv")
        return 1

    print("=" * 108)
    print(f"第 5.3 轮在线验证：{prefix}   稳态窗 t∈[{t0:.0f},{t1:.0f}] s（中位数口径）")
    print("=" * 108)
    print(f"{'格':>4}{'真值':>6}{'4σ':>9}{'tdSIG':>9}{'ZC H1/3':>9}"
          f"{'谱 新(var)':>13}{'谱 旧(spec)':>14}{'cap':>7}{'n_per':>7}{'样本':>6}")
    print("-" * 108)

    agg = {"v": [], "s": [], "cap": []}
    for f in files:
        cell = re.search(r"_(h\d\d)_series\.csv$", f).group(1)
        hs = CELL_HS.get(cell)
        if hs is None:
            continue
        base = f[: -len("_series.csv")]

        raw4 = series_col(f, "hs_4sigma_ts_m")
        # ★ 统一时间基准：以 series.csv 的首个样本为 t0（epoch 秒）。
        #   probe_spec_diag 要等缓冲满 ~300 s 才首发，其自身 t0 比 series 晚，
        #   若各自减 t0 会把测量窗整体后移 300 s → 谱样本全落空。
        _all = series_col(f, "gen_hs_m")
        t_base = (_all[0][0] if _all else (raw4[0][0] if raw4 else 0.0))
        e4 = win([(t - t_base, v) for t, v in raw4], t0, t1)
        es = win([(t - t_base, v) for t, v in series_col(f, "hs_tdsig_m")], t0, t1)
        ez = win([(t - t_base, v) for t, v in series_col(f, "zc_h13_m")], t0, t1)

        labels, rows, _ = read_echo_csv(base + "_probe_spec_diag.csv")
        _dg = [(t - t_base, r) for t, r in rows]
        v_new = [r[0] for t, r in _dg if t0 <= t <= t1 and len(r) >= 6]
        v_old = [r[1] for t, r in _dg if t0 <= t <= t1 and len(r) >= 6]
        caps = [r[2] for t, r in _dg if t0 <= t <= t1 and len(r) >= 6]
        nper = [r[3] for t, r in _dg if t0 <= t <= t1 and len(r) >= 6]

        def rel(lst):
            m = med(lst)
            return "" if m is None else f"{100.0 * (m - hs) / hs:+.1f}"

        mv, ms = med(v_new), med(v_old)
        if mv:
            agg["v"].append(100.0 * (mv - hs) / hs)
        if ms:
            agg["s"].append(100.0 * (ms - hs) / hs)
        mc = med(caps)
        if mc:
            agg["cap"].append(mc)

        print(f"{cell:>4}{hs:>6.1f}{rel(e4):>9}{rel(es):>9}{rel(ez):>9}"
              f"{rel(v_new):>13}{rel(v_old):>14}"
              f"{'' if mc is None else f'{mc:>7.3f}'}"
              f"{'' if med(nper) is None else f'{med(nper):>7.1f}'}"
              f"{len(v_new):>6}")

    print("-" * 108)
    if agg["v"] and agg["s"]:
        print(f"平均绝对误差： 谱新(var) {statistics.mean(abs(x) for x in agg['v']):.2f}%"
              f"   谱旧(spec) {statistics.mean(abs(x) for x in agg['s']):.2f}%"
              f"   → 改善 {statistics.mean(abs(x) for x in agg['s']) / max(statistics.mean(abs(x) for x in agg['v']), 1e-9):.2f}×")
    if agg["cap"]:
        print(f"capture_ratio 中位 {statistics.median(agg['cap']):.3f}"
              f"（范围 {min(agg['cap']):.3f}–{max(agg['cap']):.3f}）"
              f"  ← 谱链路采能率，稳态应接近 1")
    print()
    print("注：④ 谱新(var)=跨探针方差中位数口径（本次修复）；④' 谱旧(spec)=旧谱积分口径。")
    print("    两者来自**同一帧同一批序列**（probe_spec_diag 同时发布），故为严格同源 A/B。")
    return 0


if __name__ == "__main__":
    sys.exit(main())
