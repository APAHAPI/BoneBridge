"""Tests for the automatic re-zero while the sensors hold still.

Run from the repo root:

    python tests/test_auto_zero.py
"""

import math
import os
import sys
import types
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from test_recording import _load_addon


class StillAngleTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.addon = _load_addon()

    def test_no_motion_is_zero(self):
        q = (1.0, 0.0, 0.0, 0.0)
        self.assertAlmostEqual(self.addon.still_angle({0: q}, {0: q}), 0.0)

    def test_angle_is_measured(self):
        half = math.radians(5.0) / 2.0
        q = (math.cos(half), math.sin(half), 0.0, 0.0)
        self.assertAlmostEqual(
            self.addon.still_angle({0: (1.0, 0.0, 0.0, 0.0)}, {0: q}),
            math.radians(5.0),
            places=5,
        )

    def test_new_sensor_resets_the_window(self):
        q = (1.0, 0.0, 0.0, 0.0)
        self.assertEqual(self.addon.still_angle({0: q}, {1: q}), math.pi)


class RezeroPoseTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.addon = _load_addon()

    def test_rezero_sets_the_reference_and_keeps_the_pose(self):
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
