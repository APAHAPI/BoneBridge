"""Tests for the Free edition cap and removed features.

Run from the repo root:

    python tests/test_free_edition.py
"""

import os
import sys
import types
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from test_recording import _load_addon


class FreeRows(list):
    def add(self):
        self.append(object())

    def remove(self, index):
        del self[index]


class FreeEditionTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.addon = _load_addon("bone_bridge_free")

    def test_two_sensors_are_allowed(self):
        values = self.addon.parse_line("1,0,0,0,1,0,0,0")
        self.assertEqual(len(values), 8)
        self.assertEqual(len(self.addon.split_samples(values)), 2)

    def test_three_sensors_are_rejected(self):
        self.assertIsNone(self.addon.parse_line("1,0,0,0,1,0,0,0,1,0,0,0"))

    def test_sensor_slots_stop_at_two(self):
        self.addon.port_sensors.clear()
        self.addon.remember_sensors("COM9", 5)
        self.assertEqual(self.addon.known_sensor_count("COM9"), 2)
        scene = types.SimpleNamespace(bb_sensors=FreeRows())
        self.addon.set_slots(scene, 5)
        self.assertEqual(len(scene.bb_sensors), 2)
        self.addon.ensure_slots(scene, 4)
        self.assertEqual(len(scene.bb_sensors), 2)

    def test_premium_only_features_are_removed(self):
        for name in (
            "DEFAULT_KEEP_POSE",
            "DEFAULT_AUTO_ZERO",
            "STILL_TIME",
            "STILL_RESET_ANGLE",
            "still_angle",
        ):
            self.assertFalse(hasattr(self.addon, name), name)
        self.assertEqual(self.addon.MAX_SENSORS, 2)

    def test_manual_zero_stays(self):
        pose = (0.5, 0.5, 0.5, 0.5)
        bone = types.SimpleNamespace(
            matrix_basis=types.SimpleNamespace(to_quaternion=lambda: pose)
        )
        self.addon.base_pose.clear()
        self.addon.rezero_pose([(1.0, 0.0, 0.0, 0.0)], [(0, bone, None, None)])
        self.assertEqual(self.addon.reference_data, [(1.0, 0.0, 0.0, 0.0)])
        self.assertEqual(self.addon.base_pose[0], pose)


if __name__ == "__main__":
    unittest.main()
