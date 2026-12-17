#!/usr/bin/env python3
"""R5.9 Task1：LSE 帧缓冲模块单测（无 ROS 依赖）。"""
import os
import sys
import unittest

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "src", "chapter10_tutorials", "src"))

from wave_lse_buffer import LseFrameBuffer  # noqa: E402


def frame(value, n=36):
    xyz = np.zeros((n, 3), dtype=np.float64)
    xyz[:, 2] = value
    return xyz


class LseFrameBufferTests(unittest.TestCase):
    def test_keeps_whole_frame_not_row_dedup(self):
        buf = LseFrameBuffer(keep_sec=10.0, max_rows=10000, decim_sec=0.0)
        buf.append(1.0, frame(1.0, n=36))
        snap = buf.snapshot()
        self.assertEqual(snap.shape, (36, 4))
        self.assertTrue(np.all(snap[:, 0] == 1.0))
        self.assertEqual(len(buf), 36)

    def test_decimation_keeps_two_frames_per_second(self):
        buf = LseFrameBuffer(keep_sec=10.0, max_rows=100000, decim_sec=0.5)
        kept = [buf.append(i / 10.0, frame(i / 10.0, n=4)) for i in range(20)]
        self.assertEqual(sum(kept), 4)
        self.assertEqual(buf.snapshot().shape[0], 16)

    def test_prunes_older_than_keep_sec(self):
        buf = LseFrameBuffer(keep_sec=2.0, max_rows=100000, decim_sec=0.0)
        for i in range(10):
            buf.append(float(i), frame(float(i), n=1))
        self.assertGreaterEqual(buf.snapshot()[:, 0].min(), 7.0 - 1e-9)

    def test_row_cap_enforced(self):
        # 行数硬顶只在高于 min_frames 保底时才生效（见 LseFrameBuffer.__init__）：
        # 20 帧 × 4 行 = 80 行，min_frames=3 帧 = 12 行，max_rows=40 → 截到 40 行以内。
        buf = LseFrameBuffer(keep_sec=1000.0, max_rows=40, decim_sec=0.0,
                             min_frames=3)
        for i in range(20):
            buf.append(float(i), frame(float(i), n=4))
        self.assertLessEqual(len(buf), 40)

    def test_row_cap_does_not_collapse_below_min_frames(self):
        # 旧 bug：max_rows 过小会把缓冲压成单帧（span_sec=0 → LSE 全 NaN）。
        # 现语义：保底 min_frames 帧，宁可超行数上限也不塌陷。
        buf = LseFrameBuffer(keep_sec=1000.0, max_rows=10, decim_sec=0.0,
                             min_frames=4)
        for i in range(5):
            buf.append(float(i), frame(float(i), n=4))
        self.assertGreaterEqual(buf.snapshot().shape[0], 16)

    def test_snapshot_columns_and_empty(self):
        buf = LseFrameBuffer()
        self.assertEqual(buf.snapshot().shape, (0, 4))
        self.assertEqual(buf.span_sec, 0.0)
        buf.append(3.0, frame(3.0, n=2))
        buf.append(5.0, frame(5.0, n=2))
        snap = buf.snapshot()
        self.assertEqual(snap.shape, (4, 4))
        self.assertAlmostEqual(buf.span_sec, 2.0)

    def test_rejects_degenerate_frames(self):
        buf = LseFrameBuffer()
        self.assertFalse(buf.append(1.0, np.zeros((0, 3))))
        self.assertFalse(buf.append(2.0, np.zeros((4, 2))))
        self.assertEqual(len(buf), 0)

    def test_latest_t_tracks_newest_kept_frame(self):
        buf = LseFrameBuffer(keep_sec=10.0, max_rows=10000, decim_sec=0.5)
        self.assertIsNone(buf.latest_t)
        buf.append(1.0, frame(1.0, n=2))
        buf.append(1.2, frame(1.2, n=2))   # 被抽帧丢弃
        buf.append(1.5, frame(1.5, n=2))
        self.assertAlmostEqual(buf.latest_t, 1.5)


if __name__ == "__main__":
    unittest.main()
