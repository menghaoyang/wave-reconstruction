#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""R5.11 分析器：分段稳态、切换代价、收敛时间与空帧率拐点。

设计依据：`src/docs/superpowers/specs/2026-11-06-varying-domain-aperture-design.md`（v6）§7

只做与实验结论直接相关的统计；真值由 `wave_truth` 按“当前区域”重算（调用方负责）。
本模块的纯函数无 ROS/无文件依赖，便于单测。
"""
import math
import statistics
from typing import List, Optional, Sequence, Tuple

# 95% 双侧 Student-t（df -> t），无 scipy 时用手写表；df>30 用 1.96 保守近似
_T975 = {
    1: 12.706, 2: 4.303, 3: 3.182, 4: 2.776, 5: 2.571, 6: 2.447, 7: 2.365,
    8: 2.306, 9: 2.262, 10: 2.228, 11: 2.201, 12: 2.179, 13: 2.160,
    14: 2.145, 15: 2.131, 16: 2.120, 17: 2.110, 18: 2.101, 19: 2.093,
    20: 2.086, 21: 2.080, 22: 2.074, 23: 2.069, 24: 2.064, 25: 2.060,
    26: 2.056, 27: 2.052, 28: 2.048, 29: 2.045, 30: 2.042,
}


def _t975(df: int) -> float:
    if df <= 0:
        return float("nan")
    return _T975.get(int(df), 1.96)


def segment_bounds(t0: float, duration: float, n: int) -> List[Tuple[float, float]]:
    """把 ``[t0, ∞)`` 按 ``duration`` 切成 ``n`` 段（半开区间，floor 语义）。"""
    if n <= 0:
        return []
    dur = float(duration)
    if (not math.isfinite(dur)) or dur <= 0.0:
        return [(float(t0), float("inf"))]
    out: List[Tuple[float, float]] = []
    for k in range(int(n)):
        a = float(t0) + k * dur
        out.append((a, a + dur))
    return out


def steady_stats(errs: Sequence[float]) -> Tuple[float, float, float, int]:
    """返回 ``(mean, ci_low, ci_high, n)``；n=1 时 CI 退化为点估计。"""
    vals = [float(v) for v in errs if v is not None and math.isfinite(float(v))]
    n = len(vals)
    if n == 0:
        nan = float("nan")
        return nan, nan, nan, 0
    mean = float(statistics.median(vals)) if n > 2 else float(statistics.fmean(vals))
    if n == 1:
        return mean, mean, mean, 1
    sd = float(statistics.stdev(vals))
    se = sd / math.sqrt(n)
    half = _t975(n - 1) * se
    return mean, mean - half, mean + half, n


def first_settle(ts: Sequence[float], errs: Sequence[float], tol: float,
                 hold_sec: float = 60.0) -> Optional[float]:
    """首次并持续 ``hold_sec`` 落在 ``±tol`` 内的时间；未达成返回 ``None``。"""
    if len(ts) != len(errs) or not ts:
        return None
    for i, (t, e) in enumerate(zip(ts, errs)):
        if not (math.isfinite(float(e)) and abs(float(e)) <= float(tol)):
            continue
        # 检查其后 hold_sec 内是否全部达标
        ok = True
        for j in range(i, len(ts)):
            if float(ts[j]) - float(t) > float(hold_sec):
                break
            if not (math.isfinite(float(errs[j])) and abs(float(errs[j])) <= float(tol)):
                ok = False
                break
        if ok:
            return float(t)
    return None


def find_knee(xs: Sequence[float], ys: Sequence[float]) -> Optional[float]:
    """“离首尾连线最远点”法求拐点。

    用于把“盒级误差 vs 空帧率”曲线折成两段直线，交点的横坐标即建议的 ``p_max``。
    """
    if len(xs) != len(ys) or len(xs) < 3:
        return None
    x0, x1 = float(xs[0]), float(xs[-1])
    y0, y1 = float(ys[0]), float(ys[-1])
    if not all(math.isfinite(v) for v in (x0, x1, y0, y1)) or x1 == x0:
        return None
    best_i, best_d = -1, -1.0
    for i in range(1, len(xs) - 1):
        x, y = float(xs[i]), float(ys[i])
        if not (math.isfinite(x) and math.isfinite(y)):
            continue
        # 点到直线 (x0,y0)-(x1,y1) 的垂直距离（用面积/底长）
        num = abs((y1 - y0) * x - (x1 - x0) * y + x1 * y0 - y1 * x0)
        den = math.hypot(y1 - y0, x1 - x0)
        d = num / den if den > 0 else 0.0
        if d > best_d:
            best_i, best_d = i, d
    return float(xs[best_i]) if best_i > 0 else None
