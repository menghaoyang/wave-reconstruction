#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""R5.11：固定 2 m 栅格与逐盒序列（无 ROS 依赖，可单独单测）。

设计依据：`src/docs/superpowers/specs/2026-11-06-varying-domain-aperture-design.md`（v6）

要点：
- 测波程序默认点云区域最大 100×100 m，盒心固定在**偶数米** `(2i, 2j)`；
- 盒为 2×2 m（半宽 1 m），相邻盒边贴边；
- 盒内**只要有点就计入**，取盒内 z 的中值作为该帧该盒的样本；
- 盒心永不移动，因此区域变化只会让盒子被"启用/停用"，不产生盒心漂移。
"""
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np

BOX_HALF_M = 1.0
BOX_STEP_M = 2.0

BoxKey = Tuple[int, int]


def box_index_of(x: float, y: float) -> BoxKey:
    """把物理坐标映射到盒心为偶数米的盒子索引。

    采用**半开区间**：盒 ``i`` 覆盖 ``x ∈ [2i−1, 2i+1)``，即
    ``i = floor((x + half) / step)``。这样：

    * 任一点只属于一个盒（无重复、无缝隙）；
    * ``x = ±1.0`` 分属不同盒（``-1.0 → 0``、``+1.0 → 1``）；
    * 不能用 ``round(x/2)``：Python 对 .5 采用银行家舍入，
      ``round(0.5)=0``、``round(1.5)=2``，会让区间不自洽。
    """
    return (int(np.floor((float(x) + BOX_HALF_M) / BOX_STEP_M)),
            int(np.floor((float(y) + BOX_HALF_M) / BOX_STEP_M)))


def box_center(key: BoxKey) -> Tuple[float, float]:
    return float(key[0]) * BOX_STEP_M, float(key[1]) * BOX_STEP_M


class BoxSeriesStore:
    """逐盒时间序列仓库：按帧把点归入盒，盒内取中值后追加到该盒序列。"""

    def __init__(self, p_max: float = 0.5, keep_sec: float = 300.0,
                 gap_sec: float = 30.0, half_m: float = BOX_HALF_M,
                 step_m: float = BOX_STEP_M):
        self.p_max = float(p_max)
        self.keep_sec = float(keep_sec)
        self.gap_sec = float(gap_sec)
        self.half_m = float(half_m)
        self.step_m = float(step_m)
        self._series: Dict[BoxKey, List[Tuple[float, float]]] = {}

    # ── 入盒 ────────────────────────────────────────────────────────────
    def append_frame(self, t: float, x, y, z) -> int:
        """把一帧点云归入各盒；返回本帧得到样本的盒数。"""
        xa = np.asarray(x, dtype=float).ravel()
        ya = np.asarray(y, dtype=float).ravel()
        za = np.asarray(z, dtype=float).ravel()
        if xa.size == 0 or not (xa.size == ya.size == za.size):
            return 0

        i = np.floor((xa + self.half_m) / self.step_m).astype(np.int64)
        j = np.floor((ya + self.half_m) / self.step_m).astype(np.int64)
        zs: Dict[BoxKey, List[float]] = {}
        for k in range(xa.size):
            if not (np.isfinite(xa[k]) and np.isfinite(ya[k]) and np.isfinite(za[k])):
                continue
            zs.setdefault((int(i[k]), int(j[k])), []).append(float(za[k]))

        for key, vals in zs.items():
            self._series.setdefault(key, []).append(
                (float(t), float(np.median(np.asarray(vals, dtype=float))))
            )
        return len(zs)

    # ── 查询 ────────────────────────────────────────────────────────────
    def keys(self) -> List[BoxKey]:
        return sorted(self._series.keys())

    def series(self, key: BoxKey) -> List[Tuple[float, float]]:
        return list(self._series.get(key, []))

    def centers(self, keys: Sequence[BoxKey]) -> np.ndarray:
        if not keys:
            return np.zeros((0, 2), dtype=float)
        out = np.zeros((len(keys), 2), dtype=float)
        for n, key in enumerate(keys):
            out[n, 0], out[n, 1] = box_center(key)
        return out
