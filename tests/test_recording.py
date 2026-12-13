"""Tests for recording the stream as keyframes.

Run from the repo root:

    python tests/test_recording.py
"""

import importlib.util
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
    path = os.path.join(root, "addon", "bone_bridge", "__init__.py")
    spec = importlib.util.spec_from_file_location("bone_bridge_addon", path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


class FakeBone:
    def __init__(self, name):
        self.name = name
        self.calls = []
        self.rotation_mode = 'XYZ'
        self.rotation_quaternion = None

    def keyframe_insert(self, **kwargs):
        self.calls.append(dict(kwargs, keyed=self.rotation_quaternion))
        return True


class RecordFrameTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.addon = _load_addon()

    def test_first_tick_stays_on_the_start_frame(self):
        self.assertEqual(self.addon.record_frame(1, 0.0, 24, 1.0), 1)
        self.assertEqual(self.addon.record_frame(1, 0.01, 24, 1.0), 1)

    def test_one_second_of_keys_is_one_second_of_frames(self):
        self.assertEqual(self.addon.record_frame(1, 1.0, 24, 1.0), 25)
        self.assertEqual(self.addon.record_frame(10, 2.0, 30, 1.0), 70)

    def test_fractional_frame_rate(self):
        # 23.976 fps is 24 with an fps base of 1.001
        self.assertEqual(self.addon.record_frame(0, 1.0, 24, 1.001), 24)

    def test_missing_rate_keeps_the_start_frame(self):
        self.assertEqual(self.addon.record_frame(5, 1.0, 0, 1.0), 5)


class RecordBoneTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.addon = _load_addon()

    def test_key_lands_on_the_bone_rotation(self):
        bone = FakeBone("Hips")
        self.addon.record_bone(bone, 7)
        self.assertEqual(len(bone.calls), 1)
        self.assertEqual(bone.calls[0]["data_path"], "rotation_quaternion")
        self.assertEqual(bone.calls[0]["frame"], 7)
        self.assertEqual(bone.calls[0]["group"], "Hips")

    def test_key_uses_the_raw_pose_and_restores_the_view(self):
        bone = FakeBone("Hips")
        raw = (1.0, 0.0, 0.0, 0.0)
        smooth = (0.9, 0.1, 0.0, 0.0)
        bone.rotation_quaternion = smooth
        self.addon.record_bone(bone, 3, raw, smooth)
        self.assertEqual(bone.calls[0]["keyed"], raw)
        self.assertEqual(bone.rotation_mode, 'QUATERNION')
        self.assertEqual(bone.rotation_quaternion, smooth)


if __name__ == "__main__":
    unittest.main()
