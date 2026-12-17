#!/usr/bin/python3
"""Retention policy tests for reconstruction BAG and CSV directories."""
import os
import sys
import tempfile
import types
import unittest
from datetime import datetime, timedelta

_HERE = os.path.dirname(os.path.abspath(__file__))
_SRC = os.path.join(os.path.dirname(_HERE), "src", "chapter10_tutorials", "src")
sys.path.insert(0, _SRC)

import wave_reconstruction_record as R  # noqa: E402


class RecordingRetentionTests(unittest.TestCase):
    def _make_day_dirs(self, root, dates):
        for date in dates:
            os.makedirs(os.path.join(root, date.strftime("%Y-%m-%d")), exist_ok=True)

    def test_csv_keeps_30_complete_days_and_deletes_older(self):
        now = datetime(2026, 12, 11, 12, 0, 0)
        with tempfile.TemporaryDirectory() as td:
            recent = now - timedelta(days=29)
            old = now - timedelta(days=31)
            self._make_day_dirs(td, [recent, old])
            R.ReconstructionDataRecorder._cleanup_csv_retention(td, 30, now=now)
            self.assertTrue(os.path.isdir(os.path.join(td, recent.strftime("%Y-%m-%d"))))
            self.assertFalse(os.path.isdir(os.path.join(td, old.strftime("%Y-%m-%d"))))

    def test_bag_respects_30_day_limit(self):
        now = datetime(2026, 12, 11, 12, 0, 0)
        with tempfile.TemporaryDirectory() as td:
            recent = now - timedelta(days=29)
            old = now - timedelta(days=31)
            today = now
            self._make_day_dirs(td, [recent, old, today])
            R.ReconstructionDataRecorder._cleanup_bag_retention(
                td,
                30,
                100 * 1024 ** 3,
                now=now,
                disk_usage_fn=lambda _path: types.SimpleNamespace(free=200 * 1024 ** 3),
            )
            self.assertTrue(os.path.isdir(os.path.join(td, recent.strftime("%Y-%m-%d"))))
            self.assertFalse(os.path.isdir(os.path.join(td, old.strftime("%Y-%m-%d"))))
            self.assertTrue(os.path.isdir(os.path.join(td, today.strftime("%Y-%m-%d"))))

    def test_bag_dynamic_cleanup_removes_oldest_until_free_target(self):
        now = datetime(2026, 12, 11, 12, 0, 0)
        target = 100 * 1024 ** 3
        with tempfile.TemporaryDirectory() as td:
            for delta in (20, 18, 16, 14, 1, 0):
                d = now - timedelta(days=delta)
                p = os.path.join(td, d.strftime("%Y-%m-%d"))
                os.makedirs(p, exist_ok=True)
                with open(os.path.join(p, "data.bag"), "wb") as fp:
                    fp.write(b"x" * 1024)

            free = target - 500
            R.ReconstructionDataRecorder._cleanup_bag_retention(
                td,
                30,
                target,
                now=now,
                disk_usage_fn=lambda _path: types.SimpleNamespace(free=free),
                dir_size_fn=lambda _path: 1024,
            )
            remaining = sorted(os.listdir(td))
            self.assertEqual(remaining, ["2026-11-23", "2026-11-25", "2026-11-27", "2026-12-10", "2026-12-11"])

    def test_retention_check_interval_is_five_hours(self):
        self.assertEqual(R.ReconstructionDataRecorder.RETENTION_CHECK_INTERVAL_SEC, 18000.0)


if __name__ == "__main__":
    unittest.main(verbosity=2)
