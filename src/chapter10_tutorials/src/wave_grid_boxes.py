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
        self._frames: Dict[BoxKey, int] = {}
        self._empties: Dict[BoxKey, List[float]] = {}
        self._last_t: Dict[BoxKey, float] = {}
        self.degraded = False

    # ── 入盒 ────────────────────────────────────────────────────────────
    def append_frame(self, t: float, x, y, z) -> int:
        """把一帧点云归入各盒；返回本帧得到样本的盒数。

        空帧率的分子分母必须**同处一个保留窗口**：``_empties`` 只为“已启用
        但本帧未命中”的盒记时间戳，并与 ``_series`` 用同一个 ``keep_sec``
        裁剪。若改用“启用以来的累计帧数”做分母，长跑后样本被窗口截断而分母
        继续增长，空帧率会单调爬升（R5.11 P0 实测 0.55~0.72 的假象）。
        新盒也不会被历史帧灌水：它的分母只从启用那一刻开始计数。
        """
        xa = np.asarray(x, dtype=float).ravel()
        ya = np.asarray(y, dtype=float).ravel()
        za = np.asarray(z, dtype=float).ravel()
        t = float(t)

        i = np.floor((xa + self.half_m) / self.step_m).astype(np.int64)
        j = np.floor((ya + self.half_m) / self.step_m).astype(np.int64)
        zs: Dict[BoxKey, List[float]] = {}
        if xa.size and (xa.size == ya.size == za.size):
            for k in range(xa.size):
                if not (np.isfinite(xa[k]) and np.isfinite(ya[k])
                        and np.isfinite(za[k])):
                    continue
                zs.setdefault((int(i[k]), int(j[k])), []).append(float(za[k]))

        # 1) 已启用的盒：本帧无论有点否都经历了一帧
        for key in list(self._frames.keys()):
            self._frames[key] += 1
            if key not in zs:
                self._empties[key].append(t)

        if not zs:
            return 0

        for key, vals in zs.items():
            if key not in self._frames:
                self._frames[key] = 1        # 首次启用：本帧就是它的第 1 帧
                self._series[key] = []
                self._empties[key] = []
                self._last_t[key] = t
            elif t - self._last_t[key] > self.gap_sec:
                # 间隙规则：静默过久后重现，跨间隙的旧数据不可与当前拼接
                self._series[key] = []
                self._empties[key] = []
                self._frames[key] = 1
            self._last_t[key] = t
            self._series[key].append(
                (t, float(np.median(np.asarray(vals, dtype=float))))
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

    # ── 空帧率与融合集合 ────────────────────────────────────────────────
    def frames_since(self, key: BoxKey) -> int:
        """该盒启用以来经历的总帧数（累计值，仅用于诊断）。"""
        return int(self._frames.get(key, 0))

    def frames_window(self, key: BoxKey) -> int:
        """该盒在保留窗口内的帧数（命中 + 空帧，空帧率的分母）。"""
        return (len(self._series.get(key, []))
                + len(self._empties.get(key, [])))

    def empty_ratio(self, key: BoxKey) -> float:
        n_hit = len(self._series.get(key, []))
        n_miss = len(self._empties.get(key, []))
        frames = n_hit + n_miss
        if frames <= 0:
            return 1.0
        return float(n_miss) / float(frames)

    def fusion_set(self):
        """返回 ``(keys, degraded)``。

        ``keys`` 为“有样本且空帧率 ≤ p_max”的盒，按 ``(empty_ratio, key)`` 升序；
        若一个都不剩则退化为 empty_ratio 最小的单盒，并置 ``degraded=True``。
        """
        usable = [(self.empty_ratio(k), k) for k in self.keys()
                  if self._series.get(k)]
        if not usable:
            self.degraded = False
            return [], False
        usable.sort()
        kept = [k for r, k in usable if r <= self.p_max]
        degraded = False
        if not kept:
            kept = [usable[0][1]]
            degraded = True
        self.degraded = degraded
        return kept, degraded

    # ── 窗口裁剪 ────────────────────────────────────────────────────────
    def prune(self, t_now: float) -> None:
        cut = float(t_now) - self.keep_sec
        for key in list(self._series.keys()):
            kept = [(t, v) for (t, v) in self._series[key] if t > cut]
            if kept:
                self._series[key] = kept
            else:
                # 整盒已过期：保留键位但清空，便于与“从未启用”区分
                self._series[key] = []
            # 空帧时间戳必须与序列同窗口裁剪，否则比值随时间失真
            self._empties[key] = [t for t in self._empties.get(key, []) if t > cut]


def build_box_diag_payload(store: "BoxSeriesStore") -> List[float]:
    """逐盒诊断载荷：每盒 5 个数 ``[i, j, n_samples, empty_ratio, box_h13]``。

    ``box_h13`` 用该盒序列的 ``max-min`` 作粗指标（仅用于阈值标定的相关性分析，
    不是最终 H1/3 口径）；无样本时填 ``nan``。
    """
    out: List[float] = []
    for key in store.keys():
        ser = store.series(key)
        n = len(ser)
        if n >= 2:
            vals = np.asarray([v for _, v in ser], dtype=float)
            h13 = float(np.max(vals) - np.min(vals))
        else:
            h13 = float("nan")
        out.extend([float(key[0]), float(key[1]), float(n),
                    float(store.empty_ratio(key)), h13])
    return out


def build_box_summary(store: "BoxSeriesStore", keys: Sequence[BoxKey],
                      degraded: bool, p_max: float) -> List[float]:
    """逐盒汇总：``[n_active, n_fused, n_dropped, p_max, degraded_flag]``。"""
    return [float(len(store.keys())), float(len(keys)),
            float(max(0, len(store.keys()) - len(keys))),
            float(p_max), 1.0 if degraded else 0.0]
