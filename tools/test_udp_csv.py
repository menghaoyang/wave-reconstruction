#!/usr/bin/env python3
"""R6.32 验证：UDP 发送的 3 个数（Tp / Hs / dir）单独滚动落盘。

覆盖四件事：
  1. `wave_estimators_csv._udp_header()` 的列名与列数（5 列）。
  2. 事件驱动写入：每收到一帧 `/wave/params_udp` 写一行，`send_ok` 正确映射。
  3. 节流：UDP 发送失败时 `last_udp_send_time` 不推进 ⇒ `params_udp` 高频
     发布，节流必须保证不把文件写爆。
  4. 滚动：越过 `udp_max_rows_per_file` 后自动开新分片，且表头只写一次。

不启动 rospy：用 `object.__new__` 绕过 `__init__`，手工注入最小状态。
"""
import os
import sys
import threading
import types
import unittest

_HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(os.path.dirname(_HERE),
                                "src", "chapter10_tutorials", "src"))

import wave_estimators_csv as W  # noqa: E402

_SRC_DIR = os.path.join(os.path.dirname(_HERE), "src", "chapter10_tutorials", "src")


class _FakeMsg(object):
    """最小 Float32MultiArray 替身。"""

    def __init__(self, data):
        self.data = list(data)


def _make_recorder(out_dir, max_rows=1000, min_interval=0.0):
    """构造一个只带 UDP 相关状态的实例（不碰 rospy）。"""
    obj = object.__new__(W.WaveEstimatorsCsv)
    obj.udp_csv_enable = True
    obj.udp_topic = "/wave/params_udp"
    obj.udp_prefix = "wave_udp"
    obj.udp_max_rows_per_file = max_rows
    obj.udp_max_file_mb = 100.0
    obj.udp_min_interval_sec = min_interval
    obj.output_dir = out_dir
    # R6.35：UDP 表改为「日期目录 + 段标签」布局，需补这两个状态
    import time as _t
    import wave_data_layout as _L
    obj.segment_sec = 3600.0
    obj._root_dir = out_dir
    obj.session_subdir_enable = True
    _s, _d, _tag = _L.segment_of(_t.time(), obj.segment_sec)
    obj._udp_seg_tag = _tag
    obj._udp_dir = os.path.join(out_dir, _d)
    os.makedirs(obj._udp_dir, exist_ok=True)
    obj._udp_lock = threading.Lock()
    obj._udp_fp = None
    obj._udp_writer = None
    obj._udp_path = ""
    obj._udp_part_index = 0
    obj._udp_file_rows = 0
    obj._udp_rows_written = 0
    obj._udp_dropped = 0
    obj._udp_last_write_t = 0.0
    obj._open_new_udp_part()
    return obj


class UdpHeaderTests(unittest.TestCase):
    def test_header_names_and_order(self):
        obj = object.__new__(W.WaveEstimatorsCsv)
        hdr = obj._udp_header()
        self.assertEqual(hdr, ["t_sec", "tp_s", "hs_m", "dir_deg", "send_ok"])

    def test_header_len_is_five(self):
        obj = object.__new__(W.WaveEstimatorsCsv)
        self.assertEqual(len(obj._udp_header()), 5)

    def test_master_header_has_no_zc_tp_spec(self):
        """主宽表删掉 zc_tp_spec_s 后，且 R6.34 加了 lse_dir_ab_deg。

        R6.31 删列 → 56；R6.34 加 A/B 列 → 57；R6.36 再加 8 个 AIS 字段 → **65**。
        这里断言「关键列的存在/缺失」而不是硬编码数字，避免每次加列都要改测试。
        """
        obj = object.__new__(W.WaveEstimatorsCsv)
        hdr = obj._header()
        self.assertNotIn("zc_tp_spec_s", hdr, "zc_tp_spec_s 应已删除")
        self.assertIn("pg_tp_spec_s", hdr)
        self.assertIn("lse_tp_s", hdr)
        self.assertIn("lse_dir_ab_deg", hdr, "R6.34 同帧 A/B 列应存在")
        self.assertIn("lse_dir_deg", hdr)
        # UDP 专有列不得混进主表
        for name in obj._udp_header():
            if name == "t_sec":
                continue
            self.assertNotIn(name, hdr, "UDP 列 %s 不应混进主表" % name)
        # 列表头与行长度必须一致（这是会自动跑坏的真正约束）
        ais_columns = [
            "ais_mmsi", "ais_latitude_deg", "ais_longitude_deg", "ais_sog_kn",
            "ais_cog_deg", "ais_received_epoch_sec", "ais_age_sec", "ais_valid",
        ]
        self.assertEqual(hdr[-8:], ais_columns)
        self.assertEqual(len(hdr), 65, "R6.36 后主宽表应为 65 列")


class UdpWriteTests(unittest.TestCase):
    def setUp(self):
        import tempfile
        self._td = tempfile.TemporaryDirectory()
        self.dir = self._td.name

    def tearDown(self):
        self._td.cleanup()

    def _read_rows(self, obj):
        import csv as _csv
        with open(obj._udp_path, newline="") as fp:
            return list(_csv.reader(fp))

    def test_writes_one_row_per_message(self):
        obj = _make_recorder(self.dir, min_interval=0.0)
        cb = obj._make_udp_cb()
        cb(_FakeMsg([4.155, 0.1596, 356.0, 1.0]))
        rows = self._read_rows(obj)
        self.assertEqual(len(rows), 2, "表头 + 1 行")
        self.assertEqual(rows[0], ["t_sec", "tp_s", "hs_m", "dir_deg", "send_ok"])
        self.assertAlmostEqual(float(rows[1][1]), 4.155, places=6)
        self.assertAlmostEqual(float(rows[1][2]), 0.1596, places=6)
        self.assertAlmostEqual(float(rows[1][3]), 356.0, places=6)
        self.assertEqual(int(rows[1][4]), 1)
        self.assertEqual(obj._udp_rows_written, 1)
        obj._close_udp_fp()

    def test_send_ok_false_recorded(self):
        obj = _make_recorder(self.dir, min_interval=0.0)
        cb = obj._make_udp_cb()
        cb(_FakeMsg([5.0, 0.2, 90.0, 0.0]))
        rows = self._read_rows(obj)
        self.assertEqual(int(rows[1][4]), 0, "发送失败必须记 0")
        obj._close_udp_fp()

    def test_legacy_three_field_message_still_written(self):
        """旧版只有 3 字段时不能崩，send_ok 记 -1（未知）。"""
        obj = _make_recorder(self.dir, min_interval=0.0)
        cb = obj._make_udp_cb()
        cb(_FakeMsg([5.0, 0.2, 90.0]))
        rows = self._read_rows(obj)
        self.assertEqual(len(rows), 2)
        self.assertEqual(int(rows[1][4]), -1)
        obj._close_udp_fp()

    def test_short_message_ignored(self):
        obj = _make_recorder(self.dir, min_interval=0.0)
        cb = obj._make_udp_cb()
        cb(_FakeMsg([1.0, 2.0]))
        self.assertEqual(obj._udp_rows_written, 0)
        rows = self._read_rows(obj)
        self.assertEqual(len(rows), 1, "只有表头")
        obj._close_udp_fp()

    def test_throttle_suppresses_rapid_messages(self):
        """失败重试期间高频发布：节流到设定间隔，多余的全部丢弃。"""
        obj = _make_recorder(self.dir, min_interval=60.0)
        cb = obj._make_udp_cb()
        for _ in range(50):
            cb(_FakeMsg([5.0, 0.2, 90.0, 0.0]))
        self.assertEqual(obj._udp_rows_written, 1, "节流后只应写 1 行")
        obj._close_udp_fp()


class UdpRotateTests(unittest.TestCase):
    def setUp(self):
        import tempfile
        self._td = tempfile.TemporaryDirectory()
        self.dir = self._td.name

    def tearDown(self):
        self._td.cleanup()

    def test_rotates_and_writes_header_once_per_part(self):
        import csv as _csv
        obj = _make_recorder(self.dir, max_rows=3, min_interval=0.0)
        cb = obj._make_udp_cb()
        for i in range(7):
            cb(_FakeMsg([float(i), 0.1, 10.0, 1.0]))
        obj._close_udp_fp()

        # R6.35：文件名变为 wave_udp_<YYYYMMDD_HHMM>_partNNN.csv，目录为日期子目录
        seg_dir = obj._udp_dir
        self.assertRegex(os.path.basename(seg_dir), r"^\d{4}-\d{2}-\d{2}$")
        files = sorted(f for f in os.listdir(seg_dir) if f.startswith("wave_udp_"))
        self.assertEqual(len(files), 3, "3 行一个分片，7 行应分成 3 片：%s" % files)
        for i, name in enumerate(files):
            self.assertRegex(name, r"^wave_udp_\d{8}_\d{4}_part%03d\.csv$" % i)
        counts = []
        for name in files:
            with open(os.path.join(obj._udp_dir, name), newline="") as fp:
                rows = list(_csv.reader(fp))
            self.assertEqual(rows[0][0], "t_sec", "每片都要有表头")
            body = len(rows) - 1
            self.assertGreater(body, 0, "%s 不能只有表头" % name)
            self.assertLessEqual(body, 3, "%s 数据行不得超过阈值 3" % name)
            counts.append(body)
        self.assertEqual(counts, [3, 3, 1], "7 行按 3 行分片应为 3+3+1")
        self.assertEqual(sum(counts), 7)

    def test_part_index_increments(self):
        obj = _make_recorder(self.dir, max_rows=2, min_interval=0.0)
        cb = obj._make_udp_cb()
        for i in range(5):
            cb(_FakeMsg([float(i), 0.1, 10.0, 1.0]))
        self.assertEqual(obj._udp_part_index, 2)
        obj._close_udp_fp()


class UdpPublisherContractTests(unittest.TestCase):
    """确认主节点确实发布 4 字段（含 send_ok），否则 CSV 的 send_ok 永远 -1。"""

    def test_params_udp_has_send_ok_field(self):
        path = os.path.join(_SRC_DIR, "wave_reconstruction.py")
        with open(path, encoding="utf-8") as fp:
            src = fp.read()
        self.assertIn("tp_s,hs_m,dir_deg,send_ok", src)
        self.assertIn("1.0 if ok else 0.0", src)


class SteepGateWiringTests(unittest.TestCase):
    """R6.32：LSE Tp 波陡门控必须在发布前生效。"""

    def test_param_declared(self):
        path = os.path.join(_SRC_DIR, "wave_reconstruction.py")
        with open(path, encoding="utf-8") as fp:
            src = fp.read()
        self.assertIn('~lse_spec_tp_steep_gate', src)
        self.assertIn("self.lse_spec_tp_steep_gate", src)

    def test_gate_inside_publish(self):
        path = os.path.join(_SRC_DIR, "wave_reconstruction.py")
        with open(path, encoding="utf-8") as fp:
            src = fp.read()
        i = src.index("def _lse_publish_spec")
        j = src.index("def _lse_worker", i)
        body = src[i:j]
        self.assertIn("_tp_hs_bounds(_hm0_v)", body)
        self.assertIn('_r6["tp_s"] = float("nan")', body)
        # 门控必须在 publish 之前
        self.assertLess(body.index("_tp_hs_bounds(_hm0_v)"),
                        body.index("publisher.publish(_m6)"))

    def test_doc_records_rss_norm_rejection(self):
        """门控 docstring 必须写明 rss_norm 被否决的依据，防后人再试。"""
        path = os.path.join(_SRC_DIR, "wave_reconstruction.py")
        with open(path, encoding="utf-8") as fp:
            src = fp.read()
        i = src.index("def _lse_publish_spec")
        body = src[i:i + 2500]
        self.assertIn("rss_norm", body)
        self.assertIn("1.08", body)


if __name__ == "__main__":
    unittest.main(verbosity=2)
