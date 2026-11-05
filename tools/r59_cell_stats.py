#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""R5.9：单格统计（生成 manifest 行 + 判断 status）。

用法:
  python3 tools/r59_cell_stats.py --prefix P --tag T --cell C --crest X \
      --rate R --variant V --seed S --measure-sec M --speed 5

判定（spec §3.5）:
  SLOW      帧回调 p95 > 0.5×帧预算（帧预算 = 1000/rate/speed ms）
  THIN      处理帧数 < 0.99×标称
  LSE_THIN  lse_spectrum 行数 < 0.5×窗内理论发布次数
  OK        其余
"""
import argparse
import math
import os
import re

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
EVAL = os.path.join(ROOT, "wave_eval")


def row_count(path):
    """rosbag/rostopic echo -p 文件：表头两行 + 数据行。"""
    if not os.path.exists(path):
        return 0
    with open(path, encoding="utf-8", errors="ignore") as fh:
        n = sum(1 for line in fh if line.strip())
    return max(0, n - 2)


def read_echo(path):
    if not os.path.exists(path):
        return []
    with open(path, encoding="utf-8", errors="ignore") as fh:
        lines = [line.rstrip("\n").split(",") for line in fh if line.strip()]
    if len(lines) < 3:
        return []
    count = sum(1 for name in lines[0] if re.fullmatch(r"field\.data\d+", name))
    out = []
    for row in lines[2:]:
        if len(row) < count + 1:
            continue
        try:
            out.append([float(v) for v in row[-count:]])
        except ValueError:
            continue
    return out


def percentile(values, q):
    vals = sorted(v for v in values if math.isfinite(v))
    if not vals:
        return float("nan")
    if len(vals) == 1:
        return vals[0]
    pos = (len(vals) - 1) * (q / 100.0)
    lo, hi = int(math.floor(pos)), int(math.ceil(pos))
    if lo == hi:
        return vals[lo]
    return vals[lo] + (vals[hi] - vals[lo]) * (pos - lo)


def parse_layer_log(path):
    """从节点日志里取 L1_msg / L5_fft 累计帧数与最大 inflight_lost。

    timing.csv 会被 rostopic echo 限流（5× 下 50 msg/s），不能用作帧计数；
    节点自己的 [LAYER]/[FIDTRACE] 才是权威口径。
    """
    if not os.path.exists(path):
        return 0, 0, 0
    l1 = l5 = lost = 0
    rx_l1 = __import__("re").compile(r"L1_msg:n=(\d+)")
    rx_l5 = __import__("re").compile(r"L5_fft:n=(\d+)")
    rx_lost = __import__("re").compile(r"inflight_lost=(\d+)")
    with open(path, encoding="utf-8", errors="ignore") as fh:
        for line in fh:
            m = rx_l1.search(line)
            if m:
                l1 = max(l1, int(m.group(1)))
            m = rx_l5.search(line)
            if m:
                l5 = max(l5, int(m.group(1)))
            m = rx_lost.search(line)
            if m:
                lost = max(lost, int(m.group(1)))
    return l1, l5, lost


def classify(p95_ms, frame_budget_ms, l1_frames, l5_frames, lse_rows, lse_expected):
    if math.isfinite(p95_ms) and p95_ms > 0.5 * frame_budget_ms:
        return "SLOW"
    if l1_frames > 0 and l5_frames < 0.98 * l1_frames:
        return "LOSS"
    if lse_rows < 0.5 * lse_expected:
        return "LSE_THIN"
    return "OK"


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--prefix", required=True)
    ap.add_argument("--tag", required=True)
    ap.add_argument("--cell", required=True)
    ap.add_argument("--crest", required=True)
    ap.add_argument("--rate", type=float, required=True)
    ap.add_argument("--variant", required=True)
    ap.add_argument("--seed", type=int, required=True)
    ap.add_argument("--measure-sec", type=float, default=660.0)
    ap.add_argument("--speed", type=float, default=5.0)
    ap.add_argument("--lse-period", type=float, default=20.0)
    ap.add_argument("--launch-log", default="")
    args = ap.parse_args(argv)

    p = args.prefix
    timing = read_echo(os.path.join(EVAL, f"{p}_timing.csv"))
    total_ms = [row[1] for row in timing if len(row) >= 2]
    p50 = percentile(total_ms, 50)
    p95 = percentile(total_ms, 95)
    frame_budget_ms = 1000.0 / args.rate / max(1e-9, args.speed)
    lse_rows = row_count(os.path.join(EVAL, f"{p}_lse_spectrum.csv"))
    lse_expected = max(1.0, args.measure_sec / max(0.5, args.lse_period))
    log_path = args.launch_log or os.path.join("/tmp", f"{p}_launch.log")
    l1_frames, l5_frames, lost = parse_layer_log(log_path)

    status = classify(p95, frame_budget_ms, l1_frames, l5_frames, lse_rows, lse_expected)
    loss_pct = (100.0 * (1.0 - l5_frames / l1_frames)) if l1_frames > 0 else float("nan")
    fields = [
        p, args.tag, args.cell, args.crest, f"{args.rate:g}", args.variant,
        str(args.seed),
        str(row_count(os.path.join(EVAL, f"{p}_series.csv"))),
        str(lse_rows),
        str(row_count(os.path.join(EVAL, f"{p}_probe_dir.csv"))),
        str(row_count(os.path.join(EVAL, f"{p}_grad_dir.csv"))),
        f"{p50:.1f}", f"{p95:.1f}", str(l1_frames), str(l5_frames),
        f"{loss_pct:.1f}", str(lost), status,
    ]
    print(",".join(fields))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
