#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""R5.9：生成实验计划 CSV（矩阵即数据，改实验不改脚本）。

用法: python3 tools/make_r59_plans.py [输出目录]
默认输出到 src/chapter10_tutorials/scripts/plans/。

列：tag,cell,crest,hs,dir_spread_deg,dir_n_sub,rate,variant,seed
"""
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DEFAULT_OUT = os.path.join(ROOT, "src", "chapter10_tutorials", "scripts", "plans")
HEADER = "tag,cell,crest,hs,dir_spread_deg,dir_n_sub,rate,variant,seed"

CELL_HS = {"h40": 4.0, "h30": 3.0, "h20": 2.0, "h10": 1.0, "h05": 0.5}
LONG = (0.0, 1)
SHORT = (32.5, 3)
VARIANTS = ("BASE3", "RAW", "TIME04", "PARABOLA")
B9_SEEDS = (50, 51, 52, 53, 54)
A1_SEEDS = (50, 51, 52, 53, 54)


def _row(tag, cell, crest, spread, nsub, rate, variant, seed):
    return (f"{tag},{cell},{crest},{CELL_HS[cell]},{spread},{nsub},"
            f"{rate},{variant},{seed}")


def build_pilot():
    rows = [
        _row("h40L", "h40", "long", *LONG, 10, "BASE3", 50),
        _row("h40S", "h40", "short", *SHORT, 10, "BASE3", 50),
        _row("h05S", "h05", "short", *SHORT, 10, "BASE3", 50),
    ]
    return header() + rows


def build_b9():
    rows = []
    for cell, tag in (("h40", "h40"), ("h05", "h05")):
        for crest, (spread, nsub), suffix in (("long", LONG, "L"), ("short", SHORT, "S")):
            for seed in B9_SEEDS:
                rows.append(_row(f"{tag}{suffix}", cell, crest, spread, nsub, 5, "BASE3", seed))
    return header() + rows


def build_a1w1():
    # P0 实测：3×3 探针链 @10 Hz 在 5× 时钟下丢帧 25%，本几何只跑 5 Hz。
    rows = []
    for cell in ("h40", "h10"):
        for rate in (5,):
            for variant in VARIANTS:
                for seed in A1_SEEDS:
                    rows.append(_row(f"{cell}L", cell, "long", *LONG, rate, variant, seed))
    return header() + rows


def build_a1w2():
    rows = []
    for cell in ("h30", "h20"):
        for rate in (5,):
            for variant in VARIANTS:
                for seed in A1_SEEDS:
                    rows.append(_row(f"{cell}L", cell, "long", *LONG, rate, variant, seed))
    return header() + rows


def header():
    return [HEADER]


def main(argv):
    out = argv[0] if argv else DEFAULT_OUT
    os.makedirs(out, exist_ok=True)
    plans = {
        "r59_pilot.csv": build_pilot(),
        "r59_b9.csv": build_b9(),
        "r59_a1w1.csv": build_a1w1(),
        "r59_a1w2.csv": build_a1w2(),
    }
    for name, lines in plans.items():
        path = os.path.join(out, name)
        with open(path, "w", encoding="utf-8") as fh:
            fh.write("\n".join(lines) + "\n")
        print(f"{path}: {len(lines) - 1} rows")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
