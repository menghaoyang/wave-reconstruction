#!/usr/bin/env python3
"""R6.35 验证：按天建目录 + 每 60 min 换文件的落盘布局。

覆盖：
  A. `wave_data_layout` 的段对齐 / 目录 / 文件名规则（含跨午夜）。
  B. CSV 节点：段内滚动 part、跨段自动换目录+重置 part、跨天切日期。
  C. 文件名解析（迁移脚本依赖它）。
  D. launch 参数齐备性。
"""
import os
import sys
import unittest
from datetime import datetime

_HERE = os.path.dirname(os.path.abspath(__file__))
_SRC = os.path.join(os.path.dirname(_HERE), "src", "chapter10_tutorials", "src")
if _SRC not in sys.path:
    sys.path.insert(0, _SRC)

import wave_data_layout as L  # noqa: E402


def _ts(y, m, d, hh, mm, ss=0):
    return datetime(y, m, d, hh, mm, ss).timestamp()


class SegmentTests(unittest.TestCase):
    """A. 段对齐。"""

    def test_hour_alignment(self):
        for hh, mm, exp in ((7, 32, "0700"), (8, 0, "0800"),
                            (8, 59, "0800"), (23, 59, "2300")):
            _s, date_str, tag = L.segment_of(_ts(2026, 12, 1, hh, mm, 5), 3600)
            self.assertEqual(tag, "20261201_" + exp)
            self.assertEqual(date_str, "2026-12-01")

    def test_cross_midnight_switches_date(self):
        """跨午夜必须切到新的一天（用户要求：每天一个文件夹）。"""
        _s, d1, t1 = L.segment_of(_ts(2026, 12, 1, 23, 59, 59), 3600)
        _s2, d2, t2 = L.segment_of(_ts(2026, 12, 2, 0, 0, 1), 3600)
        self.assertEqual(d1, "2026-12-01")
        self.assertEqual(d2, "2026-12-02")
        self.assertNotEqual(t1, t2)

    def test_segment_start_is_epoch_and_duration(self):
        start, d, _tag = L.segment_of(_ts(2026, 12, 1, 8, 15), 3600)
        self.assertEqual(datetime.fromtimestamp(start).strftime("%H:%M"), "08:00")
        start2, end2 = L.segment_of_len(_ts(2026, 12, 1, 8, 15), 3600)
        self.assertAlmostEqual(start2, start, places=6)
        self.assertAlmostEqual(end2 - start2, 3600.0, places=6)

    def test_custom_segment_length(self):
        """非整小时段长（如 1800 = 30 min）也要正确对齐。"""
        _s, _d, t = L.segment_of(_ts(2026, 12, 1, 8, 45), 1800)
        self.assertEqual(t, "20261201_0830")
        _s, _d, t = L.segment_of(_ts(2026, 12, 1, 8, 59), 1800)
        self.assertEqual(t, "20261201_0830")

    def test_bad_segment_length_falls_back(self):
        for bad in (0, -5, float("nan")):
            _s, _d, t = L.segment_of(_ts(2026, 12, 1, 8, 15), bad)
            self.assertEqual(t, "20261201_0800")


class NamingTests(unittest.TestCase):
    """A. 目录与文件名。"""

    def test_dated_dir(self):
        d = L.dated_dir("/root/csv", _ts(2026, 12, 1, 8, 15), 3600)
        self.assertEqual(d, "/root/csv/2026-12-01")

    def test_filename_with_part(self):
        n = L.dated_filename("wave_estimators", _ts(2026, 12, 1, 8, 15),
                             3600, part=3, ext=".csv")
        self.assertEqual(n, "wave_estimators_20261201_0800_part003.csv")

    def test_filename_without_part(self):
        n = L.dated_filename("wave_reconstruction_metrics",
                             _ts(2026, 12, 1, 8, 15), 3600, part=None,
                             ext=".csv")
        self.assertEqual(n, "wave_reconstruction_metrics_20261201_0800.csv")

    def test_full_path(self):
        p = L.dated_path("/r/bag", "wave_reconstruction_lidar",
                         _ts(2026, 12, 1, 8, 15), 3600, part=0, ext=".bag")
        self.assertEqual(
            p, "/r/bag/2026-12-01/wave_reconstruction_lidar_20261201_0800_part000.bag")

    def test_filename_from_tag_does_not_depend_on_now(self):
        """段内滚动 part 时必须用**已固定**的段标签，不能重取 time.time()。"""
        a = L.filename_from_tag("p", "20261201_0800", part=1, ext=".csv")
        b = L.filename_from_tag("p", "20261201_0800", part=1, ext=".csv")
        self.assertEqual(a, b)
        self.assertEqual(a, "p_20261201_0800_part001.csv")

    def test_empty_tag_is_safe(self):
        self.assertIn("unknown", L.filename_from_tag("p", "", part=0))


class ParseTests(unittest.TestCase):
    """C. 文件名解析（迁移脚本用）。"""

    def test_parse_part_csv(self):
        r = L.parse_dated_name("wave_estimators_20261201_0800_part003.csv")
        self.assertEqual(r["prefix"], "wave_estimators")
        self.assertEqual(r["date"], "2026-12-01")
        self.assertEqual(r["part"], 3)
        self.assertEqual(r["seg_tag"], "20261201_0800")

    def test_parse_no_part_csv(self):
        r = L.parse_dated_name("wave_udp_20261201_0800.csv")
        self.assertEqual(r["prefix"], "wave_udp")
        self.assertIsNone(r["part"])

    def test_parse_bag_native_index(self):
        r = L.parse_dated_name("wave_reconstruction_lidar_20261201_0800_7.bag")
        self.assertEqual(r["prefix"], "wave_reconstruction_lidar")
        self.assertEqual(r["part"], 7)

    def test_parse_rejects_old_session_names(self):
        for bad in ("wave_estimators_part000.csv", "wave_udp.csv", "x.bag"):
            self.assertIsNone(L.parse_dated_name(bad), bad)

    def test_roundtrip(self):
        ts = _ts(2026, 12, 1, 17, 42)
        name = L.dated_filename("wave_estimators", ts, 3600, part=2)
        r = L.parse_dated_name(name)
        self.assertEqual(r["prefix"], "wave_estimators")
        self.assertEqual(r["part"], 2)
        self.assertAlmostEqual(r["ts"], L.segment_of(ts, 3600)[0], places=3)


class CsvNodeSegmentTests(unittest.TestCase):
    """B. CSV 节点：段内滚动 / 跨段换目录 / 跨天切日期（不启动 rospy）。"""

    def _make(self, root, seg=3600):
        import wave_estimators_csv as W
        import threading
        obj = object.__new__(W.WaveEstimatorsCsv)
        obj.prefix = "wave_estimators"
        obj._root_dir = root
        obj.segment_sec = seg
        obj.session_subdir_enable = True
        obj._seg_tag = ""
        obj._seg_date = ""
        obj.output_dir = root
        obj._part_index = 0
        obj._file_rows = 0
        obj._fp = None
        obj._writer = None
        obj.max_rows_per_file = 3
        obj.max_file_mb = 100.0
        obj._rows_written = 0
        obj._write_dropped = 0
        obj._lock = threading.Lock()
        obj._path = ""
        return obj

    def test_part_rolls_within_segment(self):
        import tempfile, csv as _csv
        with tempfile.TemporaryDirectory() as td:
            o = self._make(td)
            o._seg_tag = "20261201_0800"
            o._seg_date = "2026-12-01"
            o.output_dir = os.path.join(td, "2026-12-01")
            os.makedirs(o.output_dir, exist_ok=True)
            o._path = ""
            o._open_new_part()
            self.addCleanup(o._close_fp)
            files = os.listdir(o.output_dir)
            self.assertEqual(files, ["wave_estimators_20261201_0800_part000.csv"])
            self.assertEqual(o._path,
                             os.path.join(o.output_dir,
                                          "wave_estimators_20261201_0800_part000.csv"))
            o._file_rows = 5          # 超过阈值
            self.assertTrue(o._need_rotate())

    def test_existing_csv_with_old_header_starts_new_part(self):
        import tempfile, csv as _csv
        import wave_estimators_csv as W
        with tempfile.TemporaryDirectory() as td:
            o = self._make(td)
            o._seg_tag = "20261201_1200"
            o.output_dir = td
            old_path = os.path.join(
                td, "wave_estimators_20261201_1200_part000.csv")
            with open(old_path, "w", newline="") as fp:
                _csv.writer(fp).writerow(W.WaveEstimatorsCsv._header(
                    object.__new__(W.WaveEstimatorsCsv))[:-8])

            o._open_new_part()
            self.addCleanup(o._close_fp)
            self.assertTrue(o._path.endswith("_part001.csv"), o._path)
            with open(o._path, newline="") as fp:
                self.assertEqual(next(_csv.reader(fp)), o._header())

    def test_segment_switch_changes_dir_and_resets_part(self):
        import tempfile
        with tempfile.TemporaryDirectory() as td:
            o = self._make(td)
            o._seg_tag = "20261201_0800"
            o._part_index = 7          # 上一段已经滚到 part007
            # 强制进入新段：直接把当前段标签改掉，再让 _ensure_segment 重算
            o._seg_tag = "19990101_0000"
            o._ensure_segment()
            self.addCleanup(o._close_fp)
            self.assertNotEqual(o._seg_tag, "19990101_0000")
            self.assertEqual(o._part_index, 0, "跨段后 part 序号必须归零")
            self.assertTrue(o._path.endswith("_part000.csv"), o._path)
            self.assertTrue(os.path.isdir(o.output_dir))

    def test_ensure_segment_idempotent(self):
        import tempfile
        with tempfile.TemporaryDirectory() as td:
            o = self._make(td)
            o._ensure_segment()
            self.addCleanup(o._close_fp)
            p1, t1 = o._path, o._seg_tag
            o._ensure_segment()        # 同段再调，不应换文件
            self.assertEqual(o._path, p1)
            self.assertEqual(o._seg_tag, t1)


class LaunchWiringTests(unittest.TestCase):
    """D. launch 必须暴露 segment 参数并传给两个节点。"""

    def test_launch_has_record_segment_sec(self):
        lp = os.path.join(os.path.dirname(_SRC), "launch",
                          "wave_reconstruction.launch")
        with open(lp, encoding="utf-8") as f:
            src = f.read()
        self.assertIn('name="record_segment_sec"', src)
        self.assertIn('name="record_segment_sec" value=', src)   # 传给了节点
        # 十口径 CSV 节点也要收到
        self.assertIn('<param name="segment_sec" value="$(arg record_segment_sec)" />',
                      src)

    def test_default_is_sixty_minutes(self):
        lp = os.path.join(os.path.dirname(_SRC), "launch",
                          "wave_reconstruction.launch")
        with open(lp, encoding="utf-8") as f:
            src = f.read()
        self.assertIn('<arg name="record_segment_sec" default="3600.0" />', src)


if __name__ == "__main__":
    unittest.main(verbosity=2)
