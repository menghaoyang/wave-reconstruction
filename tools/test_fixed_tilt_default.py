#!/usr/bin/env python3
"""Ensure all default reconstruction entry points use the measured fixed tilt."""
import os
import unittest


ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


class FixedTiltDefaultTests(unittest.TestCase):
    def test_launches_and_processor_share_measured_default(self):
        paths = {
            "main": os.path.join(
                ROOT, "src/chapter10_tutorials/launch/wave_reconstruction.launch"),
            "foxglove": os.path.join(
                ROOT, "src/chapter10_tutorials/launch/wave_reconstruction_foxglove.launch"),
            "processor": os.path.join(
                ROOT, "src/chapter10_tutorials/src/wave_reconstruction.py"),
        }
        contents = {}
        for name, path in paths.items():
            with open(path, "r", encoding="utf-8") as source_file:
                contents[name] = source_file.read()

        self.assertIn('<arg name="rotation_deg" default="40.16" />', contents["main"])
        self.assertIn('<arg name="rotation_deg"           default="40.16" />', contents["foxglove"])
        self.assertIn('rospy.get_param("~rotation_deg", 40.16)', contents["processor"])


if __name__ == "__main__":
    unittest.main(verbosity=2)
