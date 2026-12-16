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


def _load_addon(package="bone_bridge_free"):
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
    path = os.path.join(root, "addon", package, "__init__.py")
    spec = importlib.util.spec_from_file_location("bone_bridge_addon", path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


class FakePoints(list):
    def insert(self, frame, value, options=None):
        point = types.SimpleNamespace(co=(frame, value), interpolation='BEZIER')
        self.append(point)
        return point


class FakeCurve:
    def __init__(self, path, frames, index=0):
        self.data_path = path
        self.array_index = index
        self.keyframe_points = FakePoints(
            types.SimpleNamespace(co=(frame, 0.0), interpolation='BEZIER')
            for frame in frames
        )

    def update(self):
        self.keyframe_points.sort(key=lambda point: point.co[0])


class FakeAction:
    def __init__(self, curves):
        self.fcurves = curves


class FakeBone:
    def __init__(self, name, curves=None):
        self.name = name
        self.calls = []
        self.rotation_mode = 'XYZ'
        self.rotation_quaternion = None
        self.id_data = None
        if curves is not None:
            action = FakeAction(curves)
            self.id_data = types.SimpleNamespace(
                animation_data=types.SimpleNamespace(action=action)
            )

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

    def test_key_uses_linear_interpolation(self):
        path = 'pose.bones["Hips"].rotation_quaternion'
        curve = FakeCurve(path, [3])
        bone = FakeBone("Hips", [curve])
        self.addon.record_bone(bone, 3)
        self.assertEqual(curve.keyframe_points[0].interpolation, 'LINEAR')

    def test_linear_only_touches_this_bone_and_frame(self):
        path = 'pose.bones["Hips"].rotation_quaternion'
        curve = FakeCurve(path, [1, 2])
        other = FakeCurve('pose.bones["Spine"].rotation_quaternion', [1])
        bone = FakeBone("Hips", [curve, other])
        self.addon.linear_bone_frame(bone, 2)
        self.assertEqual(curve.keyframe_points[0].interpolation, 'BEZIER')
        self.assertEqual(curve.keyframe_points[1].interpolation, 'LINEAR')
        self.assertEqual(other.keyframe_points[0].interpolation, 'BEZIER')

    def test_bone_has_keys(self):
        path = 'pose.bones["Hips"].rotation_quaternion'
        self.assertTrue(
            self.addon.bone_has_keys(FakeBone("Hips", [FakeCurve(path, [1])]))
        )
        self.assertFalse(
            self.addon.bone_has_keys(FakeBone("Hips", [FakeCurve(path, [])]))
        )
        self.assertFalse(self.addon.bone_has_keys(FakeBone("Hips")))


class AnimationPlayingTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.addon = _load_addon()

    def test_flag_comes_from_the_screen(self):
        screen = types.SimpleNamespace(is_animation_playing=True)
        context = types.SimpleNamespace(screen=screen)
        self.assertTrue(self.addon.animation_playing(context))
        screen.is_animation_playing = False
        self.assertFalse(self.addon.animation_playing(context))

    def test_missing_screen_is_not_playing(self):
        self.assertFalse(self.addon.animation_playing(types.SimpleNamespace()))


class ReplaceTakeTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.addon = _load_addon()

    def test_old_keys_in_the_range_are_replaced(self):
        path = 'pose.bones["Hips"].rotation_quaternion'
        curves = [FakeCurve(path, [0, 5, 10, 20], index=i) for i in range(4)]
        bone = FakeBone("Hips", curves)
        removed = self.addon.replace_bone_take(
            bone,
            5,
            10,
            [(5, (1.0, 0.0, 0.0, 0.0)), (10, (0.0, 1.0, 0.0, 0.0))],
        )
        self.assertEqual(removed, 8)
        self.assertEqual(
            [point.co[0] for point in curves[0].keyframe_points],
            [0, 5, 10, 20],
        )
        self.assertEqual(curves[0].keyframe_points[1].co[1], 1.0)
        self.assertEqual(curves[1].keyframe_points[2].co[1], 1.0)
        self.assertEqual(curves[0].keyframe_points[1].interpolation, 'LINEAR')

    def test_old_keys_outside_the_range_stay(self):
        path = 'pose.bones["Hips"].rotation_quaternion'
        curves = [FakeCurve(path, [1, 7, 30], index=i) for i in range(4)]
        bone = FakeBone("Hips", curves)
        self.addon.replace_bone_take(
            bone, 5, 10, [(6, (1.0, 0.0, 0.0, 0.0))]
        )
        self.assertEqual(
            [point.co[0] for point in curves[0].keyframe_points],
            [1, 6, 30],
        )

    def test_bone_without_curves_uses_the_key_insert(self):
        bone = FakeBone("Hips")
        removed = self.addon.replace_bone_take(
            bone, 5, 10, [(6, (1.0, 0.0, 0.0, 0.0))]
        )
        self.assertEqual(removed, 0)
        self.assertEqual(len(bone.calls), 1)
        self.assertEqual(bone.calls[0]["frame"], 6)

    def test_stopping_a_take_writes_it_and_clears_the_buffer(self):
        path = 'pose.bones["Hips"].rotation_quaternion'
        curves = [FakeCurve(path, [0, 5, 10, 20], index=i) for i in range(4)]
        bone = FakeBone("Hips", curves)
        armature = types.SimpleNamespace(
            pose=types.SimpleNamespace(bones={"Hips": bone})
        )
        context = types.SimpleNamespace(scene=None)
        original = self.addon.find_armature
        self.addon.find_armature = lambda _context: armature
        self.addon.recording_active = True
        self.addon.record_start_frame = 5
        self.addon.record_last_frame = 10
        self.addon.record_take = [
            (5, {"Hips": (1.0, 0.0, 0.0, 0.0)}),
            (10, {"Hips": (0.0, 1.0, 0.0, 0.0)}),
        ]
        try:
            self.addon.stop_recording(context)
        finally:
            self.addon.find_armature = original
        self.assertFalse(self.addon.recording_active)
        self.assertEqual(self.addon.record_removed, 8)
        self.assertEqual(self.addon.record_take, [])
        self.assertEqual(
            [point.co[0] for point in curves[0].keyframe_points],
            [0, 5, 10, 20],
        )


if __name__ == "__main__":
    unittest.main()
