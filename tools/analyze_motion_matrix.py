#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""R6.13 平台运动 + 动态补偿矩阵分析：十口径三态配对表。

复用 `analyze_round5_9_crosscrest.analyze_cell`（真值算子已与估计器对齐：
ZC 用 dense_probe_h13 逐探针 H1/3，Hm0 用 dense_area_sigma4）。

三态:
  A_static       静止
  B_motion       有姿态运动、不开补偿
  C_motion_comp  有姿态运动、开动态补偿

用法:
  python3 tools/analyze_motion_matrix.py r613motion [--win 300 500] [--stride 30]
"""
import argparse
import glob
import math
import os
import re
import statistics
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import analyze_round5_9_crosscrest as az  # noqa: E402

STATES = ("A_static", "B_motion", "C_motion_comp")
STATE_LABEL = {"A_static": "静止", "B_motion": "运动无补偿", "C_motion_comp": "运动+补偿"}


def _parse_motion_prefix(path):
    """把 wave_eval/<run>_<tag>_<state>_series.csv 解析成 (seed, tag, rate, variant)。"""
    m = re.search(r"_(h\d\d[LS])_([A-Za-z][A-Za-z0-9_]*)_series\.csv$",
                  os.path.basename(path))
    if not m:
        return None
    return 50, m.group(1), 5, m.group(2)


def _patch_time_origin():
    """运动矩阵的 CSV logger 写入的是 epoch 时间，R5.9 分析器假定 t_sec 从 0 开始。

    ★ 关键修正（R6.13）：echo 侧（`rostopic echo -p` 的 `%time`）与 series 用的是
    **同一个 epoch 时钟**，因此正确做法是减去**同一个 t0**。旧实现让
    `echo_sim_values` 把每个 echo 文件的首末墙钟线性拉伸到 `[sim_t0, sim_t1]`，
    对晚发布的话题是错的：`/wave/probe_dir` 因 `zc_probe_dir_min_span_sec=90`
    要累积 90 s 才首次发布，实测首样本墙钟落后 series 起点 94.0 s，于是 510.8 s
    的 echo 跨度被拉伸成 605 s（×1.1844），窗口整体平移 +64 s，把 dir_probe 的
    4.27° 误差报成 0.28°。同样污染 `lse_hm0` / `ens_hm0` / `dir_lse`。
    """
    original_series = az.read_series
    original_echo = az.echo_sim_values
    state = {"t0": None}

    def _relative(path):
        rows = original_series(path)
        if rows and rows[0][0] > 1.0e8:
            t0 = rows[0][0]
            state["t0"] = t0
            rows = [(t - t0, d) for t, d in rows]
        else:
            # 已是 0 基（历史 R5.9 数据）⇒ 无法直接对齐，退回旧的线性映射
            state["t0"] = None
        return rows

    def _echo(rows, index, sim_lo, sim_hi, sim_t0=None, sim_t1=None):
        off = state["t0"]
        if off is None:
            return original_echo(rows, index, sim_lo, sim_hi, sim_t0, sim_t1)
        if not rows:
            return []
        out = []
        for wall, vals in rows:
            if len(vals) <= index:
                continue
            sim = wall - off
            if sim_lo <= sim <= sim_hi and math.isfinite(vals[index]):
                out.append(vals[index])
        return out

    az.read_series = _relative
    az.echo_sim_values = _echo


def _fmt(value, width=8):
    return f"{value:{width}.2f}" if math.isfinite(value) else f"{'NA':>{width}}"


def print_cross_matrix(rows):
    """十口径 × 三态 × 四格 的紧凑精度矩阵（用户要的“精度矩阵”主表）。

    每格给三值「静止 / 运动无补偿 / 运动+补偿」，与浪向表一致；再补 B-A（运动
    伪增量）与 C-A（补偿后残留）的中位列。旧实现每格只打印 C 值，C 未跑完时
    整列 NA，无法在批次进行中查看。
    """
    tags = sorted({r["tag"] for r in rows})
    by = {(r["tag"], r["variant"]): r for r in rows}

    print("\n=== 波高口径精度矩阵（相对误差 %）===")
    head = "口径        "
    for tag in tags:
        head += f"{tag:>26s}"
    print(head + "     B-A     C-A")
    for cal in az.CALIBERS_HS:
        line = f"{cal:12s}"
        pseudo, resid = [], []
        for tag in tags:
            vals = []
            for s in STATES:
                r = by.get((tag, s))
                vals.append(r["hs"][cal] if r else float("nan"))
            line += "{:>8.2f}/{:>8.2f}/{:>8.2f}".format(*vals)
            pseudo.append(vals[1] - vals[0])
            resid.append(vals[2] - vals[0])
        line += _fmt(statistics.median(pseudo), 8)
        line += _fmt(statistics.median(resid), 8)
        print(line)
    print("（每格三值依次为：静止 / 运动无补偿 / 运动+补偿）")

    print("\n=== 浪向口径精度矩阵（绝对误差 deg）===")
    head = "口径        "
    for tag in tags:
        head += f"{tag:>26s}"
    print(head)
    for key in az.CALIBERS_DIR:
        line = f"dir_{key:8s}"
        for tag in tags:
            cells = []
            for s in STATES:
                r = by.get((tag, s))
                cells.append(r["dir"][key] if r else float("nan"))
            line += ("{:>8.2f}/{:>8.2f}/{:>8.2f}".format(*cells))
        print(line)
    print("（每格三值依次为：静止 / 运动无补偿 / 运动+补偿）")


def print_summary(rows):
    """一句话结论：补偿是否把运动态拉回静止态。"""
    by = {(r["tag"], r["variant"]): r for r in rows}
    print("\n=== 补偿有效性汇总（波高口径 |误差| 的中位数）===")
    print("状态          中位|误差|%   最大|误差|%")
    for s in STATES:
        vals = [abs(by[(t, s)]["hs"][cal])
                for t in {r["tag"] for r in rows} if (t, s) in by
                for cal in az.CALIBERS_HS
                if math.isfinite(by[(t, s)]["hs"][cal])]
        if vals:
            print(f"{STATE_LABEL[s]:10s} {statistics.median(vals):12.2f} "
                  f"{max(vals):12.2f}")
    complete = all((t, s) in by for t in {r["tag"] for r in rows} for s in STATES)
    if not complete:
        print("警告：三态未配齐，上述汇总仅为部分格")


def main(argv):
    ap = argparse.ArgumentParser()
    ap.add_argument("prefix")
    ap.add_argument("--win", nargs=2, type=float, default=[300.0, 500.0])
    ap.add_argument("--stride", type=float, default=30.0)
    ap.add_argument("--summary-only", action="store_true")
    args = ap.parse_args(argv)

    az.parse_prefix = _parse_motion_prefix
    _patch_time_origin()
    files = sorted(set(
        glob.glob(os.path.join(az.EVAL, f"{args.prefix}_*_series.csv"))
        + glob.glob(os.path.join(az.EVAL, f"{args.prefix}_series.csv"))))
    if not files:
        print(f"no cells matched {args.prefix}")
        return 2
    rows = [r for r in (az.analyze_cell(f, args.win[0], args.win[1], args.stride)
                        for f in files) if r]
    print(f"cells analyzed: {len(rows)}  window [{args.win[0]:.0f},{args.win[1]:.0f}]")
    by = {(r["tag"], r["variant"]): r for r in rows}

    for tag in sorted({r["tag"] for r in rows}):
        cell = tag[:3]
        crest = "short" if tag.endswith("S") else "long"
        print(f"\n=== {tag} ({cell} {crest} crest): wave height relative error (%) ===")
        print("caliber      " + "".join(f"{STATE_LABEL[s]:>14s}" for s in STATES)
              + "     B-A     C-B     C-A")
        for cal in az.CALIBERS_HS:
            vals = []
            for s in STATES:
                r = by.get((tag, s))
                vals.append(r["hs"][cal] if r else float("nan"))
            d = [vals[1] - vals[0], vals[2] - vals[1], vals[2] - vals[0]]
            print(f"{cal:12s}" + "".join(f"{_fmt(v, 14)}" for v in vals)
                  + "".join(f"{_fmt(v, 8)}" for v in d))

        print(f"--- {tag}: period abs error (s) / direction abs error (deg) ---")
        for key in ("lse_wind", "lse_swell", "ens_wind", "ens_swell"):
            vals = []
            for s in STATES:
                r = by.get((tag, s))
                vals.append(r["tp"][key] if r else float("nan"))
            print(f"{key:12s}" + "".join(f"{_fmt(v, 14)}" for v in vals))
        for key in az.CALIBERS_DIR:
            vals = []
            for s in STATES:
                r = by.get((tag, s))
                vals.append(r["dir"][key] if r else float("nan"))
            d = [vals[1] - vals[0], vals[2] - vals[1], vals[2] - vals[0]]
            print(f"dir_{key:8s}" + "".join(f"{_fmt(v, 14)}" for v in vals)
                  + "".join(f"{_fmt(v, 8)}" for v in d))
        valid = []
        for s in STATES:
            r = by.get((tag, s))
            valid.append(statistics.mean(r["valid"].values()) if r else float("nan"))
        print(f"{'valid_rate':12s}" + "".join(f"{_fmt(v, 14)}" for v in valid))
    if not args.summary_only:
        print_cross_matrix(rows)
    print_summary(rows)
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
