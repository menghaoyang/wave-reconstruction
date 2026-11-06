#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""R5.11：生成端点云区域的按仿真时间调度（无 ROS 依赖，可单独单测）。

设计依据：`src/docs/superpowers/specs/2026-11-06-varying-domain-aperture-design.md`（v6）§5.1

语义与既有 ``sea_state_schedule`` 一致：第 ``k`` 段覆盖
``t ∈ [k·duration, (k+1)·duration)``，即段边界属于**后一段**（floor 语义）。
"""
import math
from typing import Sequence, Tuple


def resolve_domain_segment(t_sim: float, lengths: Sequence[float],
                           duration: float) -> Tuple[float, int]:
    """返回 ``(length_x_m, segment_index)``。

    * ``lengths`` 为空：返回 ``(0.0, 0)``（调用方应保留原参数）；
    * ``duration <= 0`` 或不有限：整轮只有一段，取 ``lengths[0]``；
    * ``t_sim`` 超出末段：夹在最后一段，便于把尾部余量跑完而不中断。
    """
    vals = [float(v) for v in (lengths or []) if v is not None]
    vals = [v for v in vals if math.isfinite(v) and v > 0.0]
    if not vals:
        return 0.0, 0

    dur = float(duration)
    if (not math.isfinite(dur)) or dur <= 0.0:
        return vals[0], 0

    t = float(t_sim)
    if not math.isfinite(t) or t < 0.0:
        t = 0.0
    idx = int(math.floor(t / dur))
    if idx >= len(vals):
        idx = len(vals) - 1
    return vals[idx], idx


def points_for_length(length_m: float, density: float = 1.0) -> int:
    """按面积与点密度给出每帧点数（至少 1 点）。"""
    length = float(length_m)
    rho = float(density)
    if (not math.isfinite(length)) or length <= 0.0:
        return 1
    if (not math.isfinite(rho)) or rho <= 0.0:
        return 1
    return max(1, int(round(length * length * rho)))
