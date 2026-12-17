#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""R5.9：LSE 帧缓冲（按帧存储 + 入库抽帧 + 时间窗裁剪 + 行数上限）。

为什么单独成模块：
- `estimate_lse_spectrum` 的 `_blocks_mean` 是**按帧抽取**的（同帧各点共享时间戳，
  必须整帧保留），所以缓冲必须以"帧"为单位管理，不能按行去重；
- 5× 快进时钟下 10 Hz 仿真帧 = 每 20 ms 墙钟一帧，LSE 不能在回调里算，缓冲需要被
  工作线程安全地"取快照"，因此这里只做纯数据搬运、不依赖 ROS，便于单测。
"""
import collections
import threading

import numpy as np


def lse_should_run(t_latest, last_t, period):
    """工作线程节拍判定：按**仿真时间**（缓冲最新时间戳）判断是否到了下一轮估计。

    5× 快进时钟下墙钟只有 1/5，用时间戳而不是墙钟才能保持"每 period 仿真秒一次"。
    """
    if t_latest is None:
        return False
    if last_t is None:
        return True
    return (float(t_latest) - float(last_t)) >= max(0.0, float(period))


class LseFrameBuffer:
    """按帧存储的滚动缓冲，输出 (N,4) 的 (t,x,y,z) 矩阵。

    参数
    ----
    keep_sec : 保留时长（秒，仿真时间戳口径）
    max_rows : 行数上限（防内存无界）
    decim_sec: 入库抽帧间隔；>0 时相邻入库帧的时间差必须 >= decim_sec。
               设为 0 表示不抽帧。LSE 方向层用 2 Hz（0.5 s），谱层内部再抽到 1 Hz。
    """

    def __init__(self, keep_sec=130.0, max_rows=12000, decim_sec=0.5,
                 max_frames=0, min_frames=16):
        self.keep_sec = max(0.0, float(keep_sec))
        self.max_rows = max(1, int(max_rows))
        self.decim_sec = max(0.0, float(decim_sec))
        # 帧数上限：0 表示由 keep_sec/decim_sec 推导（时间窗内允许的最大帧数）
        self.max_frames = max(1, int(max_frames)) if max_frames else 0
        # 行数硬顶的**例外**：至少保留这么多帧。
        # 必要理由：真实 Livox 单帧可达 2.4 万点，若行数上限小于一帧，
        # 裁剪会把缓冲压成单帧 ⇒ span_sec 恒为 0 ⇒ LSE/dir_lse 永不出有效解。
        self.min_frames = max(1, int(min_frames))
        self._frames = collections.deque()   # [(t, ndarray(n,3)), ...]
        self._rows = 0
        self._last_kept = None
        # 帧回调（append）与 LSE 工作线程（snapshot）并发访问：
        # 不加锁时 snapshot 迭代 deque 的中途被 popleft 会抛
        # "deque mutated during iteration"，工作线程每轮都失败 ⇒
        # /wave/lse_spectrum 与 /wave/dir_lse 永不发布（现场实测）。
        # 锁只保护"取帧引用"这一段，大数组拷贝在锁外完成，不阻塞回调。
        self._lock = threading.Lock()

    def append(self, t_sec, xyz):
        """入库一帧。返回是否真的被接收（抽帧丢弃/退化帧返回 False）。"""
        try:
            t = float(t_sec)
            arr = np.asarray(xyz, dtype=np.float64)
        except (TypeError, ValueError):
            return False
        if arr.ndim != 2 or arr.shape[0] == 0 or arr.shape[1] < 3:
            return False
        if not np.isfinite(t):
            return False
        # 容差 1e-3：帧间隔由浮点累加得到（0.09984/0.1 这类），1e-9 的严格比较
        # 会让"正好等于 decim_sec"的帧被误丢，实际抽帧间隔翻倍、窗口被腰斩。
        if (self.decim_sec > 0.0 and self._last_kept is not None
                and (t - self._last_kept) < self.decim_sec - 1e-3):
            return False
        with self._lock:
            self._frames.append((t, arr[:, :3]))
            self._rows += int(arr.shape[0])
            self._last_kept = t
            self._prune()
        return True

    def _prune(self):
        cutoff = float(self._last_kept) - self.keep_sec
        while self._frames and self._frames[0][0] < cutoff:
            self._rows -= int(self._frames.popleft()[1].shape[0])
        if self.max_frames:
            while len(self._frames) > self.max_frames:
                self._rows -= int(self._frames.popleft()[1].shape[0])
        # 行数硬顶，但保底 min_frames 帧（见 __init__ 中的说明）
        floor = max(1, self.min_frames)
        while self._rows > self.max_rows and len(self._frames) > floor:
            self._rows -= int(self._frames.popleft()[1].shape[0])

    def snapshot(self):
        """返回 (N,4) float64 的 (t,x,y,z) 拷贝；空缓冲返回 (0,4)。

        先在锁内拍下帧引用的**不可变副本**，再在锁外拼接大数组；
        这样既不会出现 "deque mutated during iteration"，也不会长时间阻塞帧回调。
        """
        with self._lock:
            frames = tuple(self._frames)
        if not frames:
            return np.zeros((0, 4), dtype=np.float64)
        blocks = []
        for t, xyz in frames:
            blk = np.empty((xyz.shape[0], 4), dtype=np.float64)
            blk[:, 0] = t
            blk[:, 1:] = xyz
            blocks.append(blk)
        return np.concatenate(blocks, axis=0)

    def clear(self):
        with self._lock:
            self._frames.clear()
            self._rows = 0
            self._last_kept = None

    def __len__(self):
        return self._rows

    @property
    def latest_t(self):
        """最新一帧的时间戳；空缓冲返回 None。用于工作线程按仿真时间定节拍。"""
        with self._lock:
            if not self._frames:
                return None
            return float(self._frames[-1][0])

    @property
    def span_sec(self):
        with self._lock:
            if len(self._frames) < 2:
                return 0.0
            return float(self._frames[-1][0] - self._frames[0][0])
