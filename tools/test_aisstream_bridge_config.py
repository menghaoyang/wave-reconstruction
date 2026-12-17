#!/usr/bin/env python3
"""AISStream bridge must fail closed on missing/insecure credential files."""
import importlib.util
import os
import sys
import tempfile
import unittest

_HERE = os.path.dirname(os.path.abspath(__file__))
_SRC = os.path.join(os.path.dirname(_HERE), "src", "chapter10_tutorials", "src")
sys.path.insert(0, _SRC)
_SCRIPT = os.path.join(_SRC, "wave_aisstream_bridge.py")

spec = importlib.util.spec_from_file_location("wave_aisstream_bridge", _SCRIPT)
bridge = importlib.util.module_from_spec(spec)
spec.loader.exec_module(bridge)


class ApiKeyFileTests(unittest.TestCase):
    def test_missing_key_file_returns_empty_without_throwing(self):
        with tempfile.TemporaryDirectory() as td:
            self.assertEqual(bridge.read_api_key(os.path.join(td, "missing.key")), "")

    def test_owner_only_key_file_is_read(self):
        with tempfile.TemporaryDirectory() as td:
            path = os.path.join(td, "key")
            with open(path, "w", encoding="utf-8") as fp:
                fp.write("test-key\n")
            os.chmod(path, 0o600)
            self.assertEqual(bridge.read_api_key(path), "test-key")

    def test_group_or_world_readable_key_is_rejected(self):
        with tempfile.TemporaryDirectory() as td:
            path = os.path.join(td, "key")
            with open(path, "w", encoding="utf-8") as fp:
                fp.write("test-key\n")
            os.chmod(path, 0o644)
            self.assertEqual(bridge.read_api_key(path), "")


if __name__ == "__main__":
    unittest.main(verbosity=2)
