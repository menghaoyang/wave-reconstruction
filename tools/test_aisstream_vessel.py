#!/usr/bin/env python3
"""AISStream target vessel parser + CSV row contract tests."""
import math
import os
import sys
import unittest

_HERE = os.path.dirname(os.path.abspath(__file__))
_SRC = os.path.join(os.path.dirname(_HERE), "src", "chapter10_tutorials", "src")
sys.path.insert(0, _SRC)

try:
    import wave_ais  # noqa: E402
except ImportError:
    wave_ais = None


class AisModulePresenceTests(unittest.TestCase):
    def test_ais_bridge_parser_module_exists(self):
        self.assertIsNotNone(wave_ais, "wave_ais parser module has not been implemented")


@unittest.skipIf(wave_ais is None, "wave_ais parser module not implemented yet")
class AisStreamParserTests(unittest.TestCase):
    def message(self, mmsi=477306800, lat=31.2, lon=121.5, sog=12.4,
                cog=86.7, valid=True):
        return {
            "MessageType": "PositionReport",
            "MetaData": {"MMSI": mmsi, "Latitude": lat, "Longitude": lon},
            "Message": {"PositionReport": {
                "UserID": mmsi, "Latitude": lat, "Longitude": lon,
                "Sog": sog, "Cog": cog, "Valid": valid,
            }},
        }

    def test_extracts_target_ship_position_and_speed(self):
        result = wave_ais.parse_position_report(
            self.message(), target_mmsi=477306800, received_epoch=1234.5)
        self.assertIsNotNone(result)
        self.assertEqual(result["mmsi"], 477306800)
        self.assertAlmostEqual(result["latitude_deg"], 31.2)
        self.assertAlmostEqual(result["longitude_deg"], 121.5)
        self.assertAlmostEqual(result["sog_kn"], 12.4)
        self.assertAlmostEqual(result["cog_deg"], 86.7)
        self.assertEqual(result["received_epoch_sec"], 1234.5)

    def test_rejects_other_mmsi(self):
        self.assertIsNone(wave_ais.parse_position_report(
            self.message(mmsi=123456789), target_mmsi=477306800,
            received_epoch=1234.5))

    def test_rejects_invalid_report_and_unavailable_coordinates(self):
        self.assertIsNone(wave_ais.parse_position_report(
            self.message(valid=False), target_mmsi=477306800,
            received_epoch=1234.5))
        self.assertIsNone(wave_ais.parse_position_report(
            self.message(lat=91.0), target_mmsi=477306800,
            received_epoch=1234.5))
        self.assertIsNone(wave_ais.parse_position_report(
            self.message(lon=181.0), target_mmsi=477306800,
            received_epoch=1234.5))

    def test_ais_unavailable_speed_is_nan_without_losing_position(self):
        result = wave_ais.parse_position_report(
            self.message(sog=102.3, cog=360.0), target_mmsi=477306800,
            received_epoch=1234.5)
        self.assertIsNotNone(result)
        self.assertTrue(math.isnan(result["sog_kn"]))
        self.assertTrue(math.isnan(result["cog_deg"]))
        self.assertAlmostEqual(result["latitude_deg"], 31.2)

    def test_subscription_filters_mmsi_and_position_reports(self):
        sub = wave_ais.subscription_payload("test-key", 477306800)
        self.assertEqual(sub["APIKey"], "test-key")
        self.assertEqual(sub["FiltersShipMMSI"], ["477306800"])
        self.assertEqual(sub["FilterMessageTypes"], ["PositionReport"])
        self.assertIn("BoundingBoxes", sub)

    def test_metadata_fallback_for_coordinates(self):
        msg = self.message()
        msg["Message"]["PositionReport"].pop("Latitude")
        msg["Message"]["PositionReport"].pop("Longitude")
        result = wave_ais.parse_position_report(
            msg, target_mmsi=477306800, received_epoch=1234.5)
        self.assertAlmostEqual(result["latitude_deg"], 31.2)
        self.assertAlmostEqual(result["longitude_deg"], 121.5)


if __name__ == "__main__":
    unittest.main(verbosity=2)
