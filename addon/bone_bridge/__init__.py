bl_info = {
    "name": "BoneBridge",
    "author": "BoneBridge contributors",
    "version": (1, 6, 0),
    "blender": (4, 0, 0),
    "location": "View3D > Sidebar > BoneBridge",
    "description": "Drives pose bone rotation from one or more IMU sensors streamed over serial",
    "category": "Animation",
}

import bpy
import glob
import math
import os
import sys
import threading
import time

# pyserial ships inside the add-on, so nothing has to be installed by hand
WHEELS_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "wheels")


def add_bundled_wheels():
    """Put every bundled wheel on sys.path so pyserial imports from the add-on."""
    if not os.path.isdir(WHEELS_DIR):
        return
    for wheel in sorted(glob.glob(os.path.join(WHEELS_DIR, "*.whl"))):
        if wheel not in sys.path:
            sys.path.append(wheel)


add_bundled_wheels()

try:
    import serial
    import serial.tools.list_ports
except ImportError as import_error:
    serial = None
    SERIAL_IMPORT_ERROR = str(import_error)
else:
    SERIAL_IMPORT_ERROR = ""

MISSING_SERIAL = (
    "pyserial is missing from this install. Reinstall bone_bridge.zip, "
    "or run pip install pyserial in Blender's Python."
)

ser_connection = None
streaming_active = False
serial_thread = None

# One entry per sensor, each a (roll, pitch, yaw) tuple
latest_samples = []
sensor_count = 0

# Smoothing variables, one [roll, pitch, yaw] per sensor
smoothed_data = []
DEFAULT_SMOOTHING = 0.25

# Automatic port detection
DETECT_BAUD = 115200
DETECT_TIMEOUT = 2.5
DETECT_MIN_LINES = 3
DETECT_ENOUGH_LINES = 20
MAX_ANGLE = 720.0

# A line carries three floats per sensor
MAX_SENSORS = 16

scan_in_progress = False
detected_port = ""
detected_sensors = 0

# Stream start behavior
sample_count = 0
reference_data = None
reference_after = 0
capture_reference = False

# Tracking state for automatic axis swapping
_prev_mapping = {'roll': '0', 'pitch': '1', 'yaw': '2'}
_is_updating = False

def update_mapping(self, context):
    global _prev_mapping, _is_updating
    if _is_updating:
        return

    wm = context.window_manager
    curr = {
        'roll': wm.map_roll_from,
        'pitch': wm.map_pitch_from,
        'yaw': wm.map_yaw_from
    }

    changed_key = None
    for k in curr:
        if curr[k] != _prev_mapping[k]:
            changed_key = k
            break

    if changed_key:
        val = curr[changed_key]
        for k in curr:
            if k != changed_key and curr[k] == val:
                curr[k] = _prev_mapping[changed_key]
                break

        _is_updating = True
        wm.map_roll_from = curr['roll']
        wm.map_pitch_from = curr['pitch']
        wm.map_yaw_from = curr['yaw']
        _is_updating = False

    _prev_mapping = curr.copy()

def wrap_degrees(angle):
    return (angle + 180.0) % 360.0 - 180.0

def parse_line(line):
    """Return the floats on a serial line, or None when it is not a sample.

    A sample is a whole number of triplets, three floats per sensor, so the
    number of sensors is the length of the list divided by three.
    """
    parts = line.split(',')
    if len(parts) < 3 or len(parts) % 3:
        return None
    if len(parts) > MAX_SENSORS * 3:
        return None
    try:
        values = [float(v) for v in parts]
    except ValueError:
        return None
    if not all(math.isfinite(v) for v in values):
        return None
    return values

def split_samples(values):
    """Turn a flat list of floats into one (roll, pitch, yaw) tuple per sensor."""
    return [tuple(values[i:i + 3]) for i in range(0, len(values), 3)]

def is_sample(line):
    """True when a line looks like the angles one or more sensors would send."""
    values = parse_line(line)
    if values is None:
        return False
    return all(abs(v) <= MAX_ANGLE for v in values)

def probe_port(device, baud=DETECT_BAUD, timeout=DETECT_TIMEOUT):
    """Count samples on one port and report the widest sensor count seen."""
    deadline = time.monotonic() + timeout
    connection = None
    good = 0
    sensors = 0
    try:
        connection = serial.Serial()
        connection.port = device
        connection.baudrate = baud
        connection.timeout = 0.1
        try:
            # Leave the control lines low so opening the port does not reset the board
            connection.dtr = False
            connection.rts = False
        except Exception:
            pass
        while good < DETECT_ENOUGH_LINES and time.monotonic() < deadline:
            try:
                if not connection.is_open:
                    connection.open()
                raw = connection.readline()
            except Exception:
                # A native USB board drops off the bus for a moment when it resets
                time.sleep(0.2)
                continue
            if not raw:
                continue
            values = parse_line(raw.decode('utf-8', errors='ignore').strip())
            if values is not None and all(abs(v) <= MAX_ANGLE for v in values):
                good += 1
                sensors = max(sensors, len(values) // 3)
    finally:
        try:
            if connection is not None and connection.is_open:
                connection.close()
        except Exception:
            pass
    return good, sensors

def _probe_worker(device, results):
    results[device] = probe_port(device)

def _scan_worker(devices, results):
    global scan_in_progress, detected_port, detected_sensors

    threads = []
    for device in devices:
        thread = threading.Thread(target=_probe_worker, args=(device, results), daemon=True)
        thread.start()
        threads.append(thread)

    # Never let one stuck driver hold the whole scan open
    deadline = time.monotonic() + DETECT_TIMEOUT + 2.0
    for thread in threads:
        remaining = deadline - time.monotonic()
        if remaining <= 0:
            break
        thread.join(remaining)

    best_device, best_count, best_sensors = "", 0, 0
    for device in sorted(results):
        count, sensors = results[device]
        if count > best_count:
            best_device, best_count, best_sensors = device, count, sensors
    detected_port = best_device if best_count >= DETECT_MIN_LINES else ""
    detected_sensors = best_sensors if detected_port else 0
    scan_in_progress = False

def start_port_scan():
    """Probe every serial port at the same time and remember the best one."""
    global scan_in_progress, detected_port, detected_sensors

    if serial is None:
        scan_in_progress = False
        return False

    ports = list(serial.tools.list_ports.comports())
    detected_port = ""
    detected_sensors = 0
    if not ports:
        scan_in_progress = False
        return False

    results = {p.device: (0, 0) for p in ports}
    scan_in_progress = True
    threading.Thread(target=_scan_worker, args=([p.device for p in ports], results), daemon=True).start()
    return True

def tag_view3d_redraw(context):
    for window in context.window_manager.windows:
        for area in window.screen.areas:
            if area.type == 'VIEW_3D':
                for region in area.regions:
                    if region.type == 'WINDOW':
                        region.tag_redraw()

def ensure_slots(scene, count):
    """Grow the sensor slot list so every streamed sensor has a row."""
    count = max(0, min(MAX_SENSORS, count))
    while len(scene.bb_sensors) < count:
        scene.bb_sensors.add()
    return len(scene.bb_sensors)

def find_armature(context):
    """The armature the bone pickers list bones from."""
    obj = context.active_object
    if obj is not None and obj.type == 'ARMATURE':
        return obj
    bone = context.active_pose_bone
    if bone is not None:
        owner = bone.id_data
        if owner is not None and owner.type == 'ARMATURE':
            return owner
    return None

def sensor_mapping(slot, wm):
    """Axis indices and signs for one sensor: its own, or the shared controls."""
    if slot is not None and slot.override_mapping:
        return (
            int(slot.map_roll), float(slot.sign_roll),
            int(slot.map_pitch), float(slot.sign_pitch),
            int(slot.map_yaw), float(slot.sign_yaw),
        )
    return (
        int(wm.map_roll_from), float(wm.sign_roll),
        int(wm.map_pitch_from), float(wm.sign_pitch),
        int(wm.map_yaw_from), float(wm.sign_yaw),
    )

def resolve_targets(context, slots):
    """Pair every assigned slot with its bone, falling back to the active bone."""
    targets = []
    armature = find_armature(context)
    if armature is not None:
        for index, slot in enumerate(slots):
            name = slot.bone_name
            if name and name in armature.pose.bones:
                targets.append((index, armature.pose.bones[name]))
    if not targets:
        bone = context.active_pose_bone
        if bone is not None:
            targets.append((0, bone))
    return targets

def serial_worker(port, baud):
    global ser_connection, latest_samples, sensor_count, streaming_active, sample_count
    if serial is None:
        print("BoneBridge: pyserial is not available, so the stream cannot start")
        streaming_active = False
        return
    try:
        ser_connection = serial.Serial(port, baud, timeout=0.1)
        while streaming_active:
            if ser_connection and ser_connection.in_waiting:
                line = ser_connection.readline().decode('utf-8', errors='ignore').strip()
                values = parse_line(line)
                if values is None:
                    continue
                latest_samples = split_samples(values)
                sensor_count = len(latest_samples)
                sample_count += 1
    except Exception as e:
        print(f"Serial error: {e}")
    finally:
        try:
            if ser_connection is not None and hasattr(ser_connection, 'is_open') and ser_connection.is_open:
                ser_connection.close()
        except Exception:
            pass

def get_serial_ports(self, context):
    items = [("", "Select Port...", "")]
    if serial is None:
        items.append(("NONE", "No Ports Found", ""))
        return items
    ports = serial.tools.list_ports.comports()
    for p in ports:
        items.append((p.device, p.device, f"{p.description}"))
    if len(ports) == 0:
        items.append(("NONE", "No Ports Found", ""))
    return items

axis_items = [('0', 'Roll', ''), ('1', 'Pitch', ''), ('2', 'Yaw', '')]
sign_items = [('1', '+', ''), ('-1', '-', '')]

def update_sensor_mapping(self, context):
    """Start a row's own mapping from the shared controls when it is switched on."""
    if not self.override_mapping:
        return
    wm = getattr(bpy.context, "window_manager", None)
    if wm is None:
        return
    self.map_roll = wm.map_roll_from
    self.sign_roll = wm.sign_roll
    self.map_pitch = wm.map_pitch_from
    self.sign_pitch = wm.sign_pitch
    self.map_yaw = wm.map_yaw_from
    self.sign_yaw = wm.sign_yaw

class BB_SensorSlot(bpy.types.PropertyGroup):
    bone_name: bpy.props.StringProperty(
        name="Bone",
        description="Pose bone driven by this sensor"
    )
    override_mapping: bpy.props.BoolProperty(
        name="Own Axes",
        description="Use this sensor's own axis and sign mapping instead of the shared one",
        default=False,
        update=update_sensor_mapping
    )
    map_roll: bpy.props.EnumProperty(name="Map Roll", items=axis_items, default='0')
    sign_roll: bpy.props.EnumProperty(name="Sign Roll", items=sign_items, default='1')
    map_pitch: bpy.props.EnumProperty(name="Map Pitch", items=axis_items, default='1')
    sign_pitch: bpy.props.EnumProperty(name="Sign Pitch", items=sign_items, default='1')
    map_yaw: bpy.props.EnumProperty(name="Map Yaw", items=axis_items, default='2')
    sign_yaw: bpy.props.EnumProperty(name="Sign Yaw", items=sign_items, default='1')

class MPU_OT_AddSensor(bpy.types.Operator):
    bl_idname = "object.mpu_add_sensor"
    bl_label = "Add Sensor"
    bl_description = "Add a slot for one more sensor and its bone"

    def execute(self, context):
        slots = context.scene.bb_sensors
        if len(slots) >= MAX_SENSORS:
            self.report({'WARNING'}, f"BoneBridge supports up to {MAX_SENSORS} sensors")
            return {'CANCELLED'}
        ensure_slots(context.scene, len(slots) + 1)
        return {'FINISHED'}

class MPU_OT_RemoveSensor(bpy.types.Operator):
    bl_idname = "object.mpu_remove_sensor"
    bl_label = "Remove Sensor"
    bl_description = "Remove this sensor slot"

    index: bpy.props.IntProperty(default=-1)

    def execute(self, context):
        slots = context.scene.bb_sensors
        if 0 <= self.index < len(slots):
            slots.remove(self.index)
        return {'FINISHED'}

class MPU_OT_StartStream(bpy.types.Operator):
    bl_idname = "object.mpu_start_stream"
    bl_label = "Start BoneBridge Stream"

    baud_rate: bpy.props.IntProperty(name="Baud Rate", default=115200)
    _timer = None
    _state = 'STREAMING'

    def _open_port(self, context, port):
        global streaming_active, serial_thread, ser_connection
        global smoothed_data, reference_data, capture_reference, reference_after

        try:
            if ser_connection is not None and hasattr(ser_connection, 'is_open') and ser_connection.is_open:
                ser_connection.close()
        except Exception:
            pass

        streaming_active = True
        serial_thread = threading.Thread(target=serial_worker, args=(port, self.baud_rate), daemon=True)
        serial_thread.start()

        wm = context.window_manager
        smoothed_data = []
        reference_data = None
        reference_after = sample_count
        capture_reference = wm.start_pose_mode == 'REFERENCE'
        self.report({'INFO'}, f"BoneBridge stream started on {port}.")

    def _remove_timer(self, context):
        if self._timer is not None:
            try:
                context.window_manager.event_timer_remove(self._timer)
            except Exception:
                pass
            self._timer = None

    def execute(self, context):
        if serial is None:
            self.report({'ERROR'}, MISSING_SERIAL)
            return {'CANCELLED'}

        if streaming_active:
            return {'CANCELLED'}

        wm = context.window_manager
        port = wm.mpu_com_port
        if port and port != "NONE":
            self._state = 'STREAMING'
            self._open_port(context, port)
        else:
            # Nothing selected: find the board before streaming
            if not scan_in_progress and not start_port_scan():
                self.report({'ERROR'}, "No serial ports found. Plug the board in and try again.")
                return {'CANCELLED'}
            self._state = 'SCANNING'

        self._timer = wm.event_timer_add(0.02, window=context.window)
        wm.modal_handler_add(self)
        return {'RUNNING_MODAL'}

    def modal(self, context, event):
        global streaming_active, smoothed_data, capture_reference, reference_data

        if event.type != 'TIMER':
            return {'PASS_THROUGH'}

        if self._state == 'SCANNING':
            if scan_in_progress:
                return {'PASS_THROUGH'}
            wm = context.window_manager
            self._remove_timer(context)
            if not detected_port:
                self.report({'ERROR'}, "No BoneBridge device found. Select a port by hand, then start again.")
                return {'CANCELLED'}
            try:
                wm.mpu_com_port = detected_port
            except Exception:
                pass
            ensure_slots(context.scene, detected_sensors)
            self._open_port(context, detected_port)
            self._state = 'STREAMING'
            self._timer = wm.event_timer_add(0.02, window=context.window)
            return {'PASS_THROUGH'}

        if not streaming_active:
            self._remove_timer(context)
            return {'FINISHED'}

        samples = latest_samples
        wm = context.window_manager
        scene = context.scene

        if not samples or scene is None:
            tag_view3d_redraw(context)
            return {'PASS_THROUGH'}

        # A sensor appeared on the line, so give it a row to be assigned
        if len(samples) > len(scene.bb_sensors):
            ensure_slots(scene, len(samples))

        targets = resolve_targets(context, scene.bb_sensors)
        if not targets or not wm.use_rotation:
            tag_view3d_redraw(context)
            return {'PASS_THROUGH'}

        smoothing = max(0.01, min(1.0, wm.smoothing_factor))

        if capture_reference:
            if sample_count > reference_after:
                reference_data = [tuple(s) for s in samples]
                capture_reference = False
            else:
                # Hold the rest pose until a sample taken after start arrives
                tag_view3d_redraw(context)
                return {'PASS_THROUGH'}

        while len(smoothed_data) < len(samples):
            smoothed_data.append([0.0, 0.0, 0.0])

        for index, bone in targets:
            if index >= len(samples):
                continue

            incoming = list(samples[index])
            if reference_data is not None and index < len(reference_data):
                incoming = [wrap_degrees(v - r) for v, r in zip(incoming, reference_data[index])]

            slot = scene.bb_sensors[index] if index < len(scene.bb_sensors) else None
            r_idx, r_sign, p_idx, p_sign, y_idx, y_sign = sensor_mapping(slot, wm)

            target_roll = incoming[r_idx] * r_sign
            target_pitch = incoming[p_idx] * p_sign
            target_yaw = incoming[y_idx] * y_sign

            state = smoothed_data[index]
            state[0] += (target_roll - state[0]) * smoothing
            state[1] += (target_pitch - state[1]) * smoothing
            state[2] += (target_yaw - state[2]) * smoothing

            roll, pitch, yaw = state

            bone.rotation_mode = 'XYZ'
            bone.rotation_euler = (
                math.radians(pitch),
                math.radians(roll),
                math.radians(yaw)
            )

        tag_view3d_redraw(context)
        return {'PASS_THROUGH'}

    def cancel(self, context):
        global streaming_active
        streaming_active = False
        self._remove_timer(context)


class MPU_OT_DetectPort(bpy.types.Operator):
    bl_idname = "object.mpu_detect_port"
    bl_label = "Detect BoneBridge Port"
    bl_description = "Scan every serial port and select the one sending BoneBridge samples"

    _timer = None

    def execute(self, context):
        if serial is None:
            self.report({'ERROR'}, MISSING_SERIAL)
            return {'CANCELLED'}
        if streaming_active:
            self.report({'WARNING'}, "Stop the stream before scanning ports")
            return {'CANCELLED'}
        if not scan_in_progress and not start_port_scan():
            self.report({'WARNING'}, "No serial ports to scan")
            return {'CANCELLED'}

        wm = context.window_manager
        self._timer = wm.event_timer_add(0.1, window=context.window)
        wm.modal_handler_add(self)
        return {'RUNNING_MODAL'}

    def modal(self, context, event):
        if event.type != 'TIMER':
            return {'PASS_THROUGH'}
        if scan_in_progress:
            return {'PASS_THROUGH'}

        wm = context.window_manager
        if self._timer is not None:
            wm.event_timer_remove(self._timer)
            self._timer = None

        if detected_port:
            try:
                wm.mpu_com_port = detected_port
            except Exception:
                pass
            ensure_slots(context.scene, detected_sensors)
            self.report({'INFO'}, f"BoneBridge found on {detected_port}: {detected_sensors} sensor(s)")
        else:
            self.report({'WARNING'}, "No BoneBridge device found on any port")
        tag_view3d_redraw(context)
        return {'FINISHED'}

    def cancel(self, context):
        if self._timer is not None:
            context.window_manager.event_timer_remove(self._timer)
            self._timer = None


class MPU_OT_StopStream(bpy.types.Operator):
    bl_idname = "object.mpu_stop_stream"
    bl_label = "Stop BoneBridge Stream"

    def execute(self, context):
        global streaming_active, ser_connection
        streaming_active = False
        try:
            if ser_connection is not None and hasattr(ser_connection, 'is_open') and ser_connection.is_open:
                ser_connection.close()
        except Exception:
            pass
        self.report({'INFO'}, "BoneBridge stream stopped.")
        return {'FINISHED'}

class MPU_PT_Panel(bpy.types.Panel):
    bl_label = "BoneBridge"
    bl_idname = "VIEW3D_PT_mpu_linker"
    bl_space_type = 'VIEW_3D'
    bl_region_type = 'UI'
    bl_category = "BoneBridge"

    def draw(self, context):
        layout = self.layout
        wm = context.window_manager
        scene = context.scene
        slots = scene.bb_sensors

        if serial is None:
            box = layout.box()
            box.label(text="pyserial is missing", icon='ERROR')
            box.label(text="Reinstall bone_bridge.zip")

        box = layout.box()
        box.label(text="Channels")
        row = box.row(align=True)
        row.prop(wm, "use_rotation", text="Rotation", toggle=True)
        if not wm.use_rotation:
            box.label(text="Rotation is off", icon='ERROR')

        if streaming_active:
            layout.operator("object.mpu_stop_stream", icon='PAUSE', text="Stop Stream")
            layout.label(text="Status: Streaming Active...", icon='REC')
            layout.label(text=f"Sensors on the line: {sensor_count}", icon='DRIVER')
        else:
            row = layout.row(align=True)
            row.prop(wm, "mpu_com_port", text="Port")
            row.operator("object.mpu_detect_port", text="Detect", icon='FILE_REFRESH')
            if scan_in_progress:
                layout.label(text="Scanning ports...", icon='SORTTIME')

            box = layout.box()
            box.label(text="Axis & Sign Mapping", icon='ORIENTATION_GLOBAL')

            row = box.row(align=True)
            row.prop(wm, "map_roll_from", text="Roll")
            row.prop(wm, "sign_roll", text="")

            row = box.row(align=True)
            row.prop(wm, "map_pitch_from", text="Pitch")
            row.prop(wm, "sign_pitch", text="")

            row = box.row(align=True)
            row.prop(wm, "map_yaw_from", text="Yaw")
            row.prop(wm, "sign_yaw", text="")

            box = layout.box()
            box.label(text="Start Behavior", icon='POSE_HLT')
            box.prop(wm, "start_pose_mode", expand=True)

            if wm.mpu_com_port and wm.mpu_com_port != "NONE":
                layout.operator("object.mpu_start_stream", icon='PLAY', text="Start Stream")
            else:
                layout.operator("object.mpu_start_stream", icon='PLAY', text="Start Stream (Auto Port)")
            layout.label(text="Status: Ready", icon='INFO')

        box = layout.box()
        box.label(text="Sensor Bones", icon='BONE_DATA')
        armature = find_armature(context)
        if detected_sensors and not streaming_active:
            box.label(text=f"Last scan: {detected_sensors} sensor(s)", icon='VIEWZOOM')
        if not slots:
            box.label(text="No sensors yet, Detect or Add Sensor", icon='INFO')
        for index, slot in enumerate(slots):
            row = box.row(align=True)
            row.label(text=f"S{index + 1}")
            if armature is not None:
                row.prop_search(slot, "bone_name", armature.pose, "bones", text="")
            else:
                row.label(text="No armature", icon='ERROR')
            row.prop(slot, "override_mapping", text="Axes", toggle=True)
            remove = row.operator("object.mpu_remove_sensor", text="", icon='X')
            remove.index = index
            if slot.override_mapping:
                row = box.row(align=True)
                row.prop(slot, "map_roll", text="Roll")
                row.prop(slot, "sign_roll", text="")
                row = box.row(align=True)
                row.prop(slot, "map_pitch", text="Pitch")
                row.prop(slot, "sign_pitch", text="")
                row = box.row(align=True)
                row.prop(slot, "map_yaw", text="Yaw")
                row.prop(slot, "sign_yaw", text="")
        if armature is None:
            box.label(text="Select an armature to pick bones", icon='INFO')
        box.operator("object.mpu_add_sensor", icon='ADD', text="Add Sensor")

        box = layout.box()
        box.label(text="Smoothing", icon='SMOOTHCURVE')
        box.prop(wm, "smoothing_factor", text="Factor", slider=False)

start_mode_items = [
    ('REFERENCE', 'IMU Initial Pose', 'Capture IMU orientation at start'),
    ('DIRECT', 'IMU Data Directly', 'Apply raw incoming angles straight to bone'),
]

classes = [
    BB_SensorSlot,
    MPU_OT_AddSensor,
    MPU_OT_RemoveSensor,
    MPU_OT_StartStream,
    MPU_OT_StopStream,
    MPU_OT_DetectPort,
    MPU_PT_Panel,
]

def register():
    bpy.types.WindowManager.smoothing_factor = bpy.props.FloatProperty(
        name="Smoothing Factor",
        description="Smoothing level",
        default=DEFAULT_SMOOTHING,
        min=0.01,
        max=1.0,
        precision=2
    )
    bpy.types.WindowManager.use_rotation = bpy.props.BoolProperty(
        name="Rotation",
        description="Drive bone rotation",
        default=True
    )
    bpy.types.WindowManager.start_pose_mode = bpy.props.EnumProperty(
        name="Start Behavior",
        items=start_mode_items,
        default='DIRECT'
    )
    bpy.types.WindowManager.mpu_com_port = bpy.props.EnumProperty(
        name="Port",
        description="Serial port to stream from; leave it empty to detect the board on start",
        items=get_serial_ports
    )
    bpy.types.WindowManager.map_roll_from = bpy.props.EnumProperty(name="Map Roll", items=axis_items, default='0', update=update_mapping)
    bpy.types.WindowManager.sign_roll = bpy.props.EnumProperty(name="Sign Roll", items=sign_items, default='1')

    bpy.types.WindowManager.map_pitch_from = bpy.props.EnumProperty(name="Map Pitch", items=axis_items, default='1', update=update_mapping)
    bpy.types.WindowManager.sign_pitch = bpy.props.EnumProperty(name="Sign Pitch", items=sign_items, default='1')

    bpy.types.WindowManager.map_yaw_from = bpy.props.EnumProperty(name="Map Yaw", items=axis_items, default='2', update=update_mapping)
    bpy.types.WindowManager.sign_yaw = bpy.props.EnumProperty(name="Sign Yaw", items=sign_items, default='1')

    for cls in classes:
        bpy.utils.register_class(cls)

    bpy.types.Scene.bb_sensors = bpy.props.CollectionProperty(type=BB_SensorSlot)

def unregister():
    global streaming_active, ser_connection
    streaming_active = False
    try:
        if ser_connection is not None and hasattr(ser_connection, 'is_open') and ser_connection.is_open:
            ser_connection.close()
    except Exception:
        pass
    del bpy.types.Scene.bb_sensors
    for cls in reversed(classes):
        bpy.utils.unregister_class(cls)
    del bpy.types.WindowManager.smoothing_factor
    del bpy.types.WindowManager.use_rotation
    del bpy.types.WindowManager.start_pose_mode
    del bpy.types.WindowManager.mpu_com_port
    del bpy.types.WindowManager.map_roll_from
    del bpy.types.WindowManager.sign_roll
    del bpy.types.WindowManager.map_pitch_from
    del bpy.types.WindowManager.sign_pitch
    del bpy.types.WindowManager.map_yaw_from
    del bpy.types.WindowManager.sign_yaw

if __name__ == "__main__":
    register()
