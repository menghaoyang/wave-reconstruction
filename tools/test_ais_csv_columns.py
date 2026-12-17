#!/usr/bin/env python3
"""AIS additions to the hourly estimator CSV: stale/fresh contract tests."""
import math
import os
import sys
import time
import unittest

_HERE = os.path.dirname(os.path.abspath(__file__))
_SRC = os.path.join(os.path.dirname(_HERE), "src", "chapter10_tutorials", "src")
sys.path.insert(0, _SRC)

import wave_estimators_csv as W  # noqa: E402


class AisCsvTests(unittest.TestCase):
    def make_recorder(self, target_mmsi=477306800, timeout=180.0):
        obj = object.__new__(W.WaveEstimatorsCsv)
        obj.ais_target_mmsi = target_mmsi
        obj.ais_fresh_timeout_sec = timeout
        obj._ais_lock = __import__("threading").Lock()
        obj._ais_latest = None
        return obj

    def test_header_has_ais_snapshot_fields(self):
        obj = object.__new__(W.WaveEstimatorsCsv)
        header = obj._header()
        expected = [
            "ais_mmsi", "ais_latitude_deg", "ais_longitude_deg", "ais_sog_kn",
            "ais_cog_deg", "ais_received_epoch_sec", "ais_age_sec", "ais_valid",
        ]
        self.assertEqual(header[-8:], expected)

    def test_missing_fix_is_nan_and_invalid(self):
        obj = self.make_recorder()
        row = obj._ais_snapshot(now=1000.0)
        self.assertEqual(row[0], 477306800)
        self.assertTrue(math.isnan(row[1]))
        self.assertTrue(math.isnan(row[2]))
        self.assertTrue(math.isnan(row[3]))
        self.assertTrue(math.isnan(row[4]))
        self.assertTrue(math.isnan(row[5]))
        self.assertEqual(row[6], -1.0)
        self.assertEqual(row[7], 0)

    def test_fresh_fix_is_valid_and_age_uses_wall_time(self):
        obj = self.make_recorder(timeout=30.0)
        obj._ais_latest = {
            "mmsi": 477306800,
            "latitude_deg": 31.2,
            "longitude_deg": 121.5,
            "sog_kn": 12.4,
            "cog_deg": 86.7,
            "received_epoch_sec": 995.0,
            "ais_second": 35.0,
        }
        row = obj._ais_snapshot(now=1000.0)
        self.assertEqual(row[:5], [477306800, 31.2, 121.5, 12.4, 86.7])
        self.assertEqual(row[5], 995.0)
        self.assertEqual(row[6], 5.0)
        self.assertEqual(row[7], 1)

    def test_stale_fix_keeps_last_position_but_is_marked_stale(self):
        obj = self.make_recorder(timeout=30.0)
        obj._ais_latest = {
            "mmsi": 477306800,
            "latitude_deg": 31.2,
            "longitude_deg": 121.5,
            "sog_kn": 12.4,
            "cog_deg": 86.7,
            "received_epoch_sec": 900.0,
            "ais_second": 35.0,
        }
        row = obj._ais_snapshot(now=1000.0)
        self.assertEqual(row[1:5], [31.2, 121.5, 12.4, 86.7])
        self.assertEqual(row[6], 100.0)
        self.assertEqual(row[7], 0)

    def test_callback_ignores_wrong_mmsi(self):
        obj = self.make_recorder()
        msg = type("Msg", (), {"data": [123456789, 31.2, 121.5, 4.0, 5.0, 999.0, 2.0]})()
        obj._make_ais_cb()(msg)
        self.assertIsNone(obj._ais_latest)

    def test_callback_caches_target_mmsi(self):
        obj = self.make_recorder()
        msg = type("Msg", (), {"data": [477306800, 31.2, 121.5, 4.0, 5.0, 999.0, 2.0]})()
        obj._make_ais_cb()(msg)
        self.assertEqual(obj._ais_latest["latitude_deg"], 31.2)
        self.assertEqual(obj._ais_latest["sog_kn"], 4.0)
        self.assertEqual(obj._ais_latest["received_epoch_sec"], 999.0)

    def test_timer_row_appends_same_number_of_ais_fields_as_header(self):
        """The actual timer-built CSV row includes the eight AIS tail columns."""
        class Writer:
            def __init__(self):
                self.rows = []

            def writerow(self, row):
                self.rows.append(list(row))

        class File:
            def flush(self):
                pass

        obj = self.make_recorder()
        obj.rate_hz = 1.0
        obj._lock = __import__("threading").Lock()
        obj.TOPICS = W.WaveEstimatorsCsv.TOPICS
        obj._latest = {key: None for key in obj.TOPICS}
        obj.fresh_timeout_sec = 30.0
        obj._imu_triplet = lambda _which: (float("nan"),) * 3
        obj._ensure_segment = lambda: None
        obj._need_rotate = lambda: False
        obj._writer = Writer()
        obj._fp = File()
        obj._file_rows = 0
        obj._rows_written = 0
        obj._write_dropped = 0
        obj._last_info_t = time.time()
        obj._path = "/tmp/not-written.csv"
        obj._ais_latest = {
            "mmsi": 477306800, "latitude_deg": 31.2, "longitude_deg": 121.5,
            "sog_kn": 12.4, "cog_deg": 86.7, "received_epoch_sec": time.time(),
            "ais_second": 30.0,
        }

        obj._on_timer(None)
        row = obj._writer.rows[0]
        self.assertEqual(len(row), len(obj._header()))
        self.assertEqual(row[-7:-2], [31.2, 121.5, 12.4, 86.7,
                          obj._ais_latest["received_epoch_sec"]])
        self.assertGreaterEqual(row[-2], 0.0)
        self.assertLess(row[-2], 0.1)
        self.assertEqual(row[-1], 1)


if __name__ == "__main__":
    unittest.main(verbosity=2)
