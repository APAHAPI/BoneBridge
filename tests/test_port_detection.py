"""Tests for port detection speed.

Run from the repo root:

    python tests/test_port_detection.py
"""

import importlib.util
import os
import sys
import threading
import time
import types
import unittest

SAMPLE = b"1.00000,0.00000,0.00000,0.00000\r\n"
THREE = b"1,0,0,0,1,0,0,0,1,0,0,0\r\n"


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


class FakeSerial:
    """One fake port handle: silent or sending quaternion lines."""

    def __init__(self, module):
        self.module = module
        self.port = ""
        self.baudrate = 0
        self.timeout = 0.05
        self.dtr = True
        self.rts = True
        self.is_open = False

    def open(self):
        if self.port not in self.module.sends:
            raise OSError("no such port")
        self.is_open = True

    def close(self):
        self.is_open = False

    def readline(self):
        time.sleep(0.05)
        if not self.is_open or not self.module.sends.get(self.port):
            return b""
        now = time.monotonic()
        if self.module.next_read.get(self.port, 0.0) > now:
            return b""
        self.module.next_read[self.port] = now + 0.02
        return self.module.line


class FakeSerialModule:
    """A pyserial stand-in with a fixed set of ports."""

    def __init__(self, sends, line=SAMPLE):
        self.sends = dict(sends)
        self.next_read = {}
        self.line = line

    def Serial(self):
        return FakeSerial(self)


class FakeRows(list):
    """Stand-in for the scene sensor collection."""

    def add(self):
        self.append(object())

    def remove(self, index):
        del self[index]


class DetectionTest(unittest.TestCase):
    def setUp(self):
        self.addon = _load_addon()
        self.addon.detected_port = ""
        self.addon.detected_sensors = 0
        self.addon.streaming_active = False
        self.addon.auto_watch_active = False
        self.addon.auto_pending = False
        self.addon.auto_gone = []
        self.addon.auto_tries = {}
        self.addon.auto_last_seen = time.monotonic()
        self.addon.preview_port = ""
        self.addon.preview_sensors = 0
        self.addon.preview_pending = False
        self.addon.preview_token = 0
        self.addon.preview_stop = None
        self.addon.preview_done = None
        self.addon.port_sensors.clear()
        self.addon.preview_result = 0
        self.addon.preview_applied = 0

    def test_matching_port_ends_the_probe_at_once(self):
        self.addon.serial = FakeSerialModule({"COM3": False, "COM17": True})
        started = time.monotonic()
        port, sensors = self.addon.probe_devices(["COM3", "COM17"])
        elapsed = time.monotonic() - started
        self.assertEqual(port, "COM17")
        self.assertEqual(sensors, 1)
        self.assertEqual(self.addon.known_sensor_count("COM17"), 1)
        self.assertLess(elapsed, 1.5, "a silent port held the probe")

    def test_silent_port_gives_up(self):
        self.addon.serial = FakeSerialModule({"COM3": False})
        started = time.monotonic()
        port, sensors = self.addon.probe_devices(["COM3"])
        elapsed = time.monotonic() - started
        self.assertEqual(port, "")
        self.assertEqual(sensors, 0)
        self.assertLess(elapsed, 1.5, "the old code waited 6 seconds here")

    def test_silent_port_is_dropped_after_two_looks(self):
        self.addon.serial = FakeSerialModule({"COM3": False})
        self.addon.list_serial_devices = lambda: ["COM3"]
        calls = []
        real_probe = self.addon.probe_port

        def counting_probe(device, *args, **kwargs):
            calls.append(device)
            return real_probe(device, *args, **kwargs)

        self.addon.probe_port = counting_probe
        self.addon.auto_watch_active = True
        thread = threading.Thread(target=self.addon._auto_detect_worker, daemon=True)
        thread.start()
        try:
            time.sleep(2.6)
        finally:
            self.addon.auto_watch_active = False
            thread.join(3.0)
        self.assertEqual(calls.count("COM3"), self.addon.AUTO_PORT_TRIES)

    def test_preview_publishes_the_sensor_count(self):
        self.addon.serial = FakeSerialModule({"COM17": True}, line=THREE)
        self.addon.preview_port_once("COM17")
        deadline = time.monotonic() + 3.0
        while self.addon.preview_pending and time.monotonic() < deadline:
            time.sleep(0.02)
        self.assertFalse(self.addon.preview_pending)
        self.assertEqual(self.addon.preview_port, "COM17")
        self.assertEqual(self.addon.preview_sensors, 3)
        self.assertEqual(self.addon.known_sensor_count("COM17"), 3)

    def test_known_count_follows_the_port(self):
        self.addon.remember_sensors("COM17", 2)
        self.assertEqual(self.addon.known_sensor_count("COM17"), 2)
        self.assertEqual(self.addon.known_sensor_count("COM3"), 0)
        self.assertEqual(self.addon.known_sensor_count(""), 0)
        self.addon.detected_port = "COM9"
        self.addon.detected_sensors = 4
        self.assertEqual(self.addon.known_sensor_count("COM9"), 4)

    def test_rows_follow_the_selected_port(self):
        scene = types.SimpleNamespace(bb_sensors=FakeRows())
        self.addon.set_slots(scene, 3)
        self.assertEqual(len(scene.bb_sensors), 3)
        self.addon.set_slots(scene, 1)
        self.assertEqual(len(scene.bb_sensors), 1)
        self.addon.set_slots(scene, 0)
        self.assertEqual(len(scene.bb_sensors), 0)

    def test_preview_drops_a_port_with_no_sample_line(self):
        self.addon.serial = FakeSerialModule({"COM3": True}, line=b"booting...\n")
        self.addon.remember_sensors("COM3", 2)
        self.addon.preview_port_once("COM3")
        deadline = time.monotonic() + 4.0
        while self.addon.preview_pending and time.monotonic() < deadline:
            time.sleep(0.02)
        self.assertFalse(self.addon.preview_pending)
        self.assertEqual(self.addon.preview_sensors, 0)
        self.assertEqual(self.addon.known_sensor_count("COM3"), 0)
        self.assertEqual(self.addon.preview_result, 1)

    def test_new_port_is_found_after_a_silent_port(self):
        self.addon.serial = FakeSerialModule({"COM3": False, "COM17": True})
        devices = ["COM3"]
        self.addon.list_serial_devices = lambda: list(devices)
        self.addon.auto_watch_active = True
        thread = threading.Thread(target=self.addon._auto_detect_worker, daemon=True)
        thread.start()
        try:
            # Give the watcher time to drop COM3, then plug the board in
            deadline = time.monotonic() + 2.5
            while time.monotonic() < deadline:
                if self.addon.auto_tries.get("COM3", 0) >= self.addon.AUTO_PORT_TRIES:
                    break
                time.sleep(0.05)
            self.assertEqual(self.addon.detected_port, "")
            devices.append("COM17")
            started = time.monotonic()
            while not self.addon.detected_port and time.monotonic() - started < 3.0:
                time.sleep(0.02)
            elapsed = time.monotonic() - started
        finally:
            self.addon.auto_watch_active = False
            thread.join(3.0)
        self.assertEqual(self.addon.detected_port, "COM17")
        self.assertLess(elapsed, 2.0, "a new port took too long to find")


if __name__ == "__main__":
    unittest.main()
