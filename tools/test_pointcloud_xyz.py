#!/usr/bin/env python3
"""R6.14 点云解析向量化（pointcloud2_to_xyz）的等价性与性能回归测试。

背景
----
`wave_reconstruction._callback` 原来用
``pc2.read_points(msg, field_names=("x","y","z"), skip_nans=True)``
逐点 Python 解包。Livox 单帧约 1.9 万点、10 Hz 下 19 万点/秒，而
``read_points`` 吞吐上限约 15 万点/秒 —— 实测该节点 CPU 110%，
而各口径（4σ/SIG/ZC/探针谱/LSE/测向）合计不足 10%。

本测试保证向量化实现与旧路径**逐点一致**，且确实带来数量级加速。

用法
----
    python3 tools/test_pointcloud_xyz.py
"""
import os
import struct
import sys
import time
import unittest

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(
    os.path.abspath(__file__))), "src", "chapter10_tutorials", "src"))

from sensor_msgs.msg import PointCloud2, PointField  # noqa: E402
import sensor_msgs.point_cloud2 as pc2  # noqa: E402

from wave_reconstruction import pointcloud2_to_xyz  # noqa: E402


def _make_cloud(xyz, with_intensity=True, point_step=None):
    """构造 PointCloud2（可选带 intensity 字段，模拟 Livox 的真实布局）。"""
    xyz = np.asarray(xyz, dtype=np.float32).reshape(-1, 3)
    n = xyz.shape[0]
    if with_intensity:
        fmt = "<fffB3x"          # x,y,z, intensity, 3 字节填充 → point_step=16
        fields = [
            PointField("x", 0, PointField.FLOAT32, 1),
            PointField("y", 4, PointField.FLOAT32, 1),
            PointField("z", 8, PointField.FLOAT32, 1),
            PointField("intensity", 12, PointField.UINT8, 1),
        ]
        step = 16
    else:
        fmt = "<fff"             # point_step=12
        fields = [
            PointField("x", 0, PointField.FLOAT32, 1),
            PointField("y", 4, PointField.FLOAT32, 1),
            PointField("z", 8, PointField.FLOAT32, 1),
        ]
        step = 12
    if point_step is not None:
        step = point_step
    buf = bytearray()
    for px, py, pz in xyz:
        if with_intensity:
            buf.extend(struct.pack(fmt, float(px), float(py), float(pz), 42))
        else:
            buf.extend(struct.pack(fmt, float(px), float(py), float(pz)))
    msg = PointCloud2()
    msg.header.frame_id = "livox_frame"
    msg.height = 1
    msg.width = n
    msg.fields = fields
    msg.is_bigendian = False
    msg.point_step = step
    msg.row_step = step * n
    msg.is_dense = True
    msg.data = bytes(buf)
    return msg


def _slow_xyz(msg):
    """旧路径：pc2.read_points 逐点解包。"""
    flat = np.fromiter(
        (v for p in pc2.read_points(msg, field_names=("x", "y", "z"), skip_nans=True)
         for v in p), dtype=np.float32)
    return flat.reshape(-1, 3)


class EquivalenceTests(unittest.TestCase):
    """向量化实现必须与旧路径逐点一致。"""

    def test_matches_slow_path_with_padding_field(self):
        """带 intensity + 3 字节填充（point_step=16，Livox 真实布局）。"""
        rng = np.random.default_rng(0)
        xyz = rng.normal(0.0, 3.0, size=(500, 3))
        msg = _make_cloud(xyz, with_intensity=True)
        fast = pointcloud2_to_xyz(msg)
        slow = _slow_xyz(msg)
        np.testing.assert_array_equal(fast.shape, slow.shape)
        np.testing.assert_allclose(fast, slow, rtol=0, atol=0)

    def test_matches_slow_path_tight_layout(self):
        """无额外字段（point_step=12）。"""
        rng = np.random.default_rng(1)
        xyz = rng.normal(0.0, 5.0, size=(300, 3))
        msg = _make_cloud(xyz, with_intensity=False)
        np.testing.assert_allclose(pointcloud2_to_xyz(msg), _slow_xyz(msg),
                                   rtol=0, atol=0)

    def test_drops_nonfinite_rows_like_skip_nans(self):
        """含 NaN 的点必须与 skip_nans=True 一样被剔除。"""
        xyz = np.array([[1.0, 2.0, 3.0],
                        [np.nan, 0.0, 0.0],
                        [4.0, 5.0, np.nan],
                        [-1.0, -2.0, -3.0]], dtype=np.float32)
        msg = _make_cloud(xyz, with_intensity=False)
        fast = pointcloud2_to_xyz(msg)
        slow = _slow_xyz(msg)
        np.testing.assert_allclose(fast, slow, rtol=0, atol=0)
        self.assertEqual(fast.shape[0], 2)

    def test_empty_cloud(self):
        msg = _make_cloud(np.zeros((0, 3)), with_intensity=False)
        out = pointcloud2_to_xyz(msg)
        self.assertIsNotNone(out)
        self.assertEqual(out.shape, (0, 3))

    def test_returns_none_for_unsupported_layout(self):
        """非 float32（此处把 x 改成 float64）应返回 None 触发回退。"""
        msg = _make_cloud(np.zeros((4, 3)), with_intensity=False)
        msg.fields = [PointField("x", 0, PointField.FLOAT64, 1),
                      PointField("y", 8, PointField.FLOAT32, 1),
                      PointField("z", 12, PointField.FLOAT32, 1)]
        self.assertIsNone(pointcloud2_to_xyz(msg))

    def test_returns_none_for_missing_fields(self):
        msg = _make_cloud(np.zeros((4, 3)), with_intensity=False)
        msg.fields = [PointField("x", 0, PointField.FLOAT32, 1)]
        self.assertIsNone(pointcloud2_to_xyz(msg))


class SpeedTests(unittest.TestCase):
    """向量化路径应显著快于 read_points（Livox 单帧量级）。"""

    def test_faster_than_read_points(self):
        rng = np.random.default_rng(2)
        xyz = rng.normal(0.0, 20.0, size=(19000, 3))
        msg = _make_cloud(xyz, with_intensity=True)

        t0 = time.perf_counter()
        fast = pointcloud2_to_xyz(msg)
        t_fast = time.perf_counter() - t0

        t0 = time.perf_counter()
        slow = _slow_xyz(msg)
        t_slow = time.perf_counter() - t0

        np.testing.assert_allclose(fast, slow, rtol=0, atol=0)
        speedup = t_slow / max(t_fast, 1e-9)
        print(f"\n  19000 点：旧 {t_slow*1000:.1f} ms → 新 {t_fast*1000:.1f} ms"
              f"（{speedup:.1f}×）")
        # 至少 3× 才算达到目标（实测通常 10× 以上）
        self.assertGreater(speedup, 3.0,
                           msg=f"加速不足：{speedup:.1f}×")


class SerializeTests(unittest.TestCase):
    """xyz_to_pointcloud2 必须与 create_cloud_xyz32 字节级等价，且快得多。"""

    def test_bytes_match_create_cloud_xyz32(self):
        from std_msgs.msg import Header
        from wave_reconstruction import xyz_to_pointcloud2

        rng = np.random.default_rng(3)
        pts = rng.normal(0.0, 20.0, size=(2000, 3)).astype(np.float32)
        h = Header()
        h.frame_id = "livox_frame"
        ref = pc2.create_cloud_xyz32(h, pts)
        fast = xyz_to_pointcloud2(h, pts)
        self.assertEqual(ref.point_step, fast.point_step)
        self.assertEqual(ref.row_step, fast.row_step)
        self.assertEqual(ref.width, fast.width)
        self.assertEqual(ref.height, fast.height)
        self.assertEqual(ref.is_dense, fast.is_dense)
        self.assertEqual(len(ref.data), len(fast.data))
        self.assertEqual(bytes(ref.data), bytes(fast.data))
        self.assertEqual([f.name for f in fast.fields], ["x", "y", "z"])

    def test_roundtrip_values(self):
        from std_msgs.msg import Header
        from wave_reconstruction import xyz_to_pointcloud2

        rng = np.random.default_rng(4)
        pts = rng.normal(0.0, 7.0, size=(500, 3)).astype(np.float32)
        msg = xyz_to_pointcloud2(Header(), pts)
        np.testing.assert_array_equal(pointcloud2_to_xyz(msg), pts)

    def test_faster_than_create_cloud_xyz32(self):
        from std_msgs.msg import Header
        from wave_reconstruction import xyz_to_pointcloud2

        rng = np.random.default_rng(5)
        pts = rng.normal(0.0, 20.0, size=(20000, 3)).astype(np.float32)
        h = Header()

        t0 = time.perf_counter()
        pc2.create_cloud_xyz32(h, pts)
        t_old = time.perf_counter() - t0

        t0 = time.perf_counter()
        xyz_to_pointcloud2(h, pts)
        t_new = time.perf_counter() - t0

        speedup = t_old / max(t_new, 1e-9)
        print(f"\n  序列化 20000 点：旧 {t_old*1000:.1f} ms → 新 {t_new*1000:.2f} ms"
              f"（{speedup:.0f}×）")
        # 本节点每帧发布 4~7 路点云，10 Hz 下旧实现吃掉约一个核
        self.assertGreater(speedup, 10.0,
                           msg=f"加速不足：{speedup:.1f}×")


if __name__ == "__main__":
    unittest.main(verbosity=2)
