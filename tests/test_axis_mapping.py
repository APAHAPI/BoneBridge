"""Tests for the signed axis swap.

Run from the repo root:

    python tests/test_axis_mapping.py
"""

import importlib.util
import itertools
import os
import sys
import types
import unittest


class _Props:
    """Stand-in for bpy.props, which only needs to return descriptors."""

    def __getattr__(self, name):
        def make(*args, **kwargs):
            return None

        return make


def _load_addon():
    bpy = types.ModuleType("bpy")
    bpy.props = _Props()
    bpy.types = types.SimpleNamespace(
        PropertyGroup=type("PropertyGroup", (), {}),
        Operator=type("Operator", (), {}),
        Panel=type("Panel", (), {}),
    )
    bpy.utils = types.SimpleNamespace(
        register_class=lambda cls: None,
        unregister_class=lambda cls: None,
    )
    bpy.app = types.SimpleNamespace(
        handlers=types.SimpleNamespace(
            persistent=lambda function: function,
            load_post=[],
        ),
        timers=types.SimpleNamespace(
            is_registered=lambda function: False,
            register=lambda function, **kwargs: None,
            unregister=lambda function: None,
        ),
    )
    bpy.context = types.SimpleNamespace()
    bpy.data = types.SimpleNamespace(scenes=[])
    sys.modules["bpy"] = bpy

    root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    path = os.path.join(root, "addon", "bone_bridge_free", "__init__.py")
    spec = importlib.util.spec_from_file_location("bone_bridge_addon", path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


class Slot:
    """The sensor fields axis_remap reads, without a Blender property group."""

    def __init__(self, order, signs):
        self.map_roll = str(order[0])
        self.map_pitch = str(order[1])
        self.map_yaw = str(order[2])
        self.sign_roll = str(signs[0])
        self.sign_pitch = str(signs[1])
        self.sign_yaw = str(signs[2])


class AxisSwapTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.addon = _load_addon()

    def assertSameRotation(self, first, second, tolerance=1e-6):
        same = all(abs(a - b) <= tolerance for a, b in zip(first, second))
        opposite = all(abs(a + b) <= tolerance for a, b in zip(first, second))
        self.assertTrue(
            same or opposite,
            f"{first} is not the rotation {second}",
        )

    def test_combined_rotation_matches_mapped_parts(self):
        """A swap of a combined rotation must equal the combined swaps.

        This is the property that a per-component swap breaks. The old code
        passed one-axis tests but changed the order of two rotations when
        they were combined, so the bone took a different path.
        """
        first = self.addon.quat_normalize((0.36, 0.48, -0.8, 0.0))
        second = self.addon.quat_normalize((0.8, 0.0, 0.6, 0.0))
        combined = self.addon.quat_multiply(first, second)

        for order in itertools.permutations((0, 1, 2)):
            for signs in itertools.product((1, -1), repeat=3):
                with self.subTest(order=order, signs=signs):
                    slot = Slot(order, signs)
                    whole = self.addon.axis_remap(combined, slot)
                    parts = self.addon.quat_multiply(
                        self.addon.axis_remap(first, slot),
                        self.addon.axis_remap(second, slot),
                    )
                    self.assertSameRotation(whole, parts)

    def test_turn_uses_picked_axis(self):
        """A 180 degree turn about a picked axis must land on that axis."""
        slot = Slot((0, 1, 2), (1, 1, 1))
        turn = (0.0, 1.0, 0.0, 0.0)
        mapped = self.addon.axis_remap(turn, slot)
        self.assertSameRotation(mapped, (0.0, 0.0, 1.0, 0.0))


if __name__ == "__main__":
    unittest.main()
