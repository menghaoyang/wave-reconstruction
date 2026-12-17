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
                 gap_sec: float = 30.0, half_m: Optional[float] = None,
                 step_m: float = BOX_STEP_M,
                 origin_x: Optional[float] = None,
                 origin_y: Optional[float] = None,
                 decim_sec: float = 0.0,
                 x_range: Optional[Tuple[float, float]] = None,
                 y_range: Optional[Tuple[float, float]] = None,
                 drop_after_misses: int = 200):
        self.p_max = float(p_max)
        self.keep_sec = float(keep_sec)
        self.gap_sec = float(gap_sec)
        self.step_m = float(step_m) if step_m and step_m > 0.0 else float(BOX_STEP_M)
        # half_m 仅为旧签名保留；盒边界完全由 step_m 与 origin 决定
        self.half_m = float(half_m) if half_m is not None else 0.5 * self.step_m
        # origin 缺省回落到旧约定：盒心 = i*step（旧 2m 偶数米栅格完全不变）
        self.origin_x = float(origin_x) if origin_x is not None else -0.5 * self.step_m
        self.origin_y = float(origin_y) if origin_y is not None else -0.5 * self.step_m
        # 区域裁剪：只有落在此范围内的盒才启用（None = 不裁剪）
        self.x_range = (float(x_range[0]), float(x_range[1])) if x_range else None
        self.y_range = (float(y_range[0]), float(y_range[1])) if y_range else None
        # 每盒样本时间抽稀（0 = 每帧都记）。波浪周期 3~25 s，1 s 已满足 Nyquist，
        # 同时把万格栅格的内存需求降一个量级。
        self.decim_sec = max(0.0, float(decim_sec))
        # 连续空帧注销：某个格连续 N 帧没拿到点就停止跟踪（0 = 不注销）。
        # 必要理由：点云实际只覆盖数百 m²，而 100×100 m 栅格有 10000 个格。
        # 若不注销，每帧要为上万格记空帧时间戳，主循环被拖垮（现场实测阶段 B
        # 完全停摆：params_zc/params_hs_ts/grad_dir 全部不再发布）。
        # 注销后工作集自然收敛到“实际有点的格”，与 downstream 选盒口径一致。
        self.drop_after_misses = max(0, int(drop_after_misses))
        self._miss: Dict[BoxKey, int] = {}
        # 最近一帧的诊断快照（只读，供上层打点；不影响逻辑）
        self.last_n_hit = 0
        self.last_n_in_region = 0
        self.last_bbox = (0.0, 0.0, 0.0, 0.0, 0.0)
        self._series: Dict[BoxKey, List[Tuple[float, float]]] = {}
        self._frames: Dict[BoxKey, int] = {}
        self._empties: Dict[BoxKey, List[float]] = {}
        self._last_t: Dict[BoxKey, float] = {}
        self._last_sample_t: Dict[BoxKey, float] = {}
        self.degraded = False

    # ── 几何 ───────────────────────────────────────────────────────────
    def _indices(self, xa: np.ndarray, ya: np.ndarray):
        i = np.floor((xa - self.origin_x) / self.step_m).astype(np.int64)
        j = np.floor((ya - self.origin_y) / self.step_m).astype(np.int64)
        return i, j

    def _idx_min(self, edge: float, origin: float) -> int:
        return int(np.floor((float(edge) - origin) / self.step_m))

    def _idx_max(self, edge: float, origin: float) -> int:
        # 上边界取开区间：减去极小量，避免恰好落在边界上的点被算进下一格
        return int(np.floor((float(edge) - origin - 1e-12) / self.step_m))

    def _in_region(self, i: np.ndarray, j: np.ndarray) -> np.ndarray:
        ok = np.ones(i.shape, dtype=bool)
        if self.x_range is not None:
            ok &= ((i >= self._idx_min(self.x_range[0], self.origin_x))
                   & (i <= self._idx_max(self.x_range[1], self.origin_x)))
        if self.y_range is not None:
            ok &= ((j >= self._idx_min(self.y_range[0], self.origin_y))
                   & (j <= self._idx_max(self.y_range[1], self.origin_y)))
        return ok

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

        if not (xa.size == ya.size == za.size):
            return 0
        ok = np.isfinite(xa) & np.isfinite(ya) & np.isfinite(za)
        if not ok.any():
            self._tick_empties(t, {})
            return 0

        i, j = self._indices(xa, ya)
        ok &= self._in_region(i, j)
        self.last_n_in_region = int(ok.sum())
        self.last_bbox = (float(xa.min()), float(xa.max()),
                          float(ya.min()), float(ya.max()), float(xa.size))
        if not ok.any():
            self.last_n_hit = 0
            self._tick_empties(t, {})
            return 0

        # 盒键 → 单调整数（i/j 各自量级远小于 1e6）
        key_id = i[ok] * 1_000_003 + j[ok]
        z_val = za[ok]
        # 按盒分组取中位：先按 (box_key, z) 联合排序，再对每组取中点元素
        # （偶数取两中点均值），全程向量化，避免逐点 Python 循环
        # （10 Hz × 2.4 万点 × 万格）。
        # 必须用 lexsort 以 z 为次级键：只用 argsort(key_id) 时组内 z 仍是乱序，
        # 按下标取"中点元素"得到的只是组内随机一个样本，不是中位数。
        # 真实点云每格可达数百点，那会把"数百点中位数"退化成"随机取 1 点"，
        # 单格高程噪声放大约 sqrt(n/1.57) 倍（n=660 时约 20 倍）。
        order = np.lexsort((z_val, key_id))
        k_sorted = key_id[order]
        z_sorted = z_val[order]
        uniq, start = np.unique(k_sorted, return_index=True)
        cnt = np.diff(np.append(start, k_sorted.size))
        lo = start + (cnt - 1) // 2
        hi = start + cnt // 2
        med = 0.5 * (z_sorted[lo] + z_sorted[hi])

        hit: Dict[BoxKey, float] = {
            (int(k // 1_000_003), int(k % 1_000_003)): float(v)
            for k, v in zip(uniq.tolist(), med.tolist())
        }

        self._tick_empties(t, hit)
        self.last_n_hit = len(hit)

        n_new = 0
        for key, val in hit.items():
            if key not in self._frames:
                self._frames[key] = 1        # 首次启用：本帧就是它的第 1 帧
                self._series[key] = []
                self._empties[key] = []
                self._last_t[key] = t
                self._last_sample_t[key] = float("-inf")
                self._miss[key] = 0
            elif t - self._last_t[key] > self.gap_sec:
                # 间隙规则：静默过久后重现，跨间隙的旧数据不可与当前拼接
                self._series[key] = []
                self._empties[key] = []
                self._frames[key] = 1
            self._last_t[key] = t
            if self.decim_sec > 0.0 and (t - self._last_sample_t[key]) < self.decim_sec - 1e-3:
                continue
            self._last_sample_t[key] = t
            self._series[key].append((t, val))
            n_new += 1
        return n_new

    def _tick_empties(self, t: float, hit: Dict[BoxKey, float]) -> None:
        """已启用的盒：本帧无论有点否都经历了一帧；未命中则记一个空帧时间戳。

        连续空帧超过 ``drop_after_misses`` 的盒会被注销（连历史一起丢弃）：
        它们对融合没有贡献（空帧率接近 1），继续跟踪只会拖慢每帧的循环。
        """
        dead: List[BoxKey] = []
        drop_after = self.drop_after_misses
        for key in self._frames:
            self._frames[key] += 1
            if key in hit:
                self._miss[key] = 0
                continue
            self._empties[key].append(t)
            m = self._miss.get(key, 0) + 1
            self._miss[key] = m
            if drop_after and m > drop_after:
                dead.append(key)
        for key in dead:
            self._frames.pop(key, None)
            self._series.pop(key, None)
            self._empties.pop(key, None)
            self._last_t.pop(key, None)
            self._last_sample_t.pop(key, None)
            self._miss.pop(key, None)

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
            # 盒心 = origin + (i+0.5)*step：与点云内容无关，永不漂移
            out[n, 0] = self.origin_x + (float(key[0]) + 0.5) * self.step_m
            out[n, 1] = self.origin_y + (float(key[1]) + 0.5) * self.step_m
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

    def fusion_set(self, p_max: Optional[float] = None, max_boxes: int = 0,
                   frozen_keys: Optional[Sequence[BoxKey]] = None):
        """返回 ``(keys, degraded)``。

        正常路径：``keys`` 为“有样本且空帧率 ≤ p_max”的盒，按 ``(empty_ratio, key)``
        升序；若一个都不剩则退化为 empty_ratio 最小的单盒，并置 ``degraded=True``。

        ``frozen_keys`` 给定时（固定探针集合），按给定顺序返回仍在保留窗口内有
        样本的盒，不再重新排序——这是**探针中心持久化**的关键：集合一旦冻结，
        后续帧不会因为空帧率波动而换盒，时间序列才能跨帧连续。

        ``max_boxes > 0`` 时截断到前 max_boxes 个（下游 O(n²) 测向与逐探针循环
        需要有限规模；万格栅格不会全部参与融合）。
        """
        limit = float(p_max) if p_max is not None else self.p_max

        usable = [(self.empty_ratio(k), k) for k in self.keys()
                  if self._series.get(k)]

        if frozen_keys:
            # 上一轮选中的格：只要还有样本就保留（序列连续），不足上限时再补齐。
            # 不能"只保留不再补"：盒会因连续空帧被注销，冻结集只能越筛越小，
            # 最终退化为 1 个探针（现场实测 selected 从 47 掉到 1，
            # BOXDIAG 显示 `selected=1 lens=[431]`）。
            # 格心是固定的，换成员不会移动任何已有探针，所以补齐是安全的。
            #
            # ★ max_boxes=0 表示**不限制**，此时必须补到全部可用格（R5.16 修正）。
            #   原实现写 `if max_boxes > 0 and len(kept) < max_boxes`，不限时根本不补，
            #   于是集合每轮只减不增，几个周期后就只剩 1 个探针。
            alive = {k for _, k in usable}
            kept = [k for k in frozen_keys if k in alive]
            target = int(max_boxes) if max_boxes and max_boxes > 0 else len(usable)
            if len(kept) < target:
                chosen = set(kept)
                for _r, k in usable:
                    if len(kept) >= target:
                        break
                    if k not in chosen and _r <= limit:
                        kept.append(k)
                        chosen.add(k)
            degraded = not kept
            self.degraded = degraded
            return kept, degraded

        if not usable:
            self.degraded = False
            return [], False
        usable.sort()
        kept = [k for r, k in usable if r <= limit]
        degraded = False
        if not kept:
            kept = [usable[0][1]]
            degraded = True
        if max_boxes > 0 and len(kept) > max_boxes:
            kept = kept[:max_boxes]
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


def build_box_diag_payload(store: "BoxSeriesStore",
                           max_boxes: int = 0) -> List[float]:
    """逐盒诊断载荷：每盒 5 个数 ``[i, j, n_samples, empty_ratio, box_h13]``。

    ``box_h13`` 用该盒序列的 ``max-min`` 作粗指标（仅用于阈值标定的相关性分析，
    不是最终 H1/3 口径）；无样本时填 ``nan``。``max_boxes > 0`` 时按样本数取前
    N 个盒，避免万格栅格把诊断消息撑到几百 KB。
    """
    keys = store.keys()
    if max_boxes > 0 and len(keys) > max_boxes:
        keys = sorted(keys, key=lambda k: (-len(store.series(k)), k))[:max_boxes]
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
