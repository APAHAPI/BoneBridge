bl_info = {
    "name": "BoneBridge",
    "author": "BoneBridge contributors",
    "version": (1, 10, 2),
    "blender": (4, 0, 0),
    "location": "View3D > Sidebar > BoneBridge",
    "description": "Drives pose bone rotation from one or more IMU sensors streamed over serial",
    "category": "Animation",
}

import bpy
import math
import os
import sys
import threading
import time

def _load_serial():
    """Import pyserial, falling back to the wheel bundled with the add-on.

    Blender installs the manifest wheel into the extension's site-packages.
    A legacy add-on install, or a copy loaded from a source folder, never runs
    that step, so put the bundled wheel on sys.path and try again.
    """
    try:
        import serial
        import serial.tools.list_ports
        return serial
    except ImportError:
        pass

    wheels = os.path.join(os.path.dirname(os.path.abspath(__file__)), "wheels")
    try:
        names = sorted(os.listdir(wheels))
    except OSError:
        names = []
    found = False
    for name in names:
        if name.endswith(".whl"):
            path = os.path.join(wheels, name)
            if path not in sys.path:
                sys.path.insert(0, path)
            found = True
    if not found:
        return None

    import importlib
    importlib.invalidate_caches()
    try:
        import serial
        import serial.tools.list_ports
        return serial
    except ImportError:
        return None

serial = _load_serial()

MISSING_SERIAL = (
    "pyserial could not be loaded from the bundled wheel. Reinstall the full "
    "bone_bridge.zip, or run pip install pyserial in Blender's Python."
)

ser_connection = None
streaming_active = False
stream_lost = False

# One entry per sensor, each a (w, x, y, z) quaternion
latest_samples = []

# Smoothing state, one (w, x, y, z) quaternion or None per sensor
smoothed_data = []
# The Smooth slider is a smoothness amount: a high value moves slowly
# and smooth, a low value follows the sensor fast. 0.75 gives a 0.25
# step per tick, which is the feel the old 0.25 factor had.
DEFAULT_SMOOTHING = 0.75

# The sketch's serial line runs at this fixed rate. Both sketches call
# Serial.begin(115200), so the panel only shows it. A board behind a USB to
# serial chip needs the same rate; the ESP32-S3 native USB port ignores it.
BAUD_RATE = 115200

# The BNO085 answers on one of two I2C addresses, chosen by its PS0 pin.
# The address never travels on the serial line, so the sketch sets it and
# the panel only shows the two values it can be. Use 0x4B for a second
# BNO085 on the same I2C bus.
SENSOR_ADDRESS = '0x4A'
SENSOR_ADDRESS_ALTERNATE = '0x4B'


# Automatic port detection, one watcher for the whole session
# A port that sends no bytes is dropped at once, so a port from another
# device costs one short look and never delays the board
AUTO_EMPTY_TIMEOUT = 0.6
# A port that sends bytes but no samples gets this long to prove itself
AUTO_READ_TIMEOUT = 2.0
AUTO_MIN_LINES = 2
AUTO_ENOUGH_LINES = 3
# A port is tested this many times before the watcher leaves it alone
AUTO_PORT_TRIES = 2
# Ports are listed this often while the watcher looks for a board
AUTO_POLL_INTERVAL = 0.5
# A board that is already found is checked for unplug this often
AUTO_WATCH_INTERVAL = 1.0
AUTO_UI_INTERVAL = 0.2
# Stop watching after this long without a board so an idle Blender stays quiet
AUTO_IDLE_TIMEOUT = 20 * 60.0
# A quaternion component stays at or below this after normalization
MAX_QUAT = 1.05

# A line carries four floats per sensor
MAX_SENSORS = 16

# A stream that goes silent this long is checked for a port that has gone
DISCONNECT_GRACE = 2.0
PORT_CHECK_INTERVAL = 1.0

auto_watch_active = False
auto_watch_thread = None
auto_last_seen = 0.0
auto_pending = False
auto_ports = []
auto_gone = []
auto_tries = {}
detected_port = ""
detected_sensors = 0

# The sensor count last seen on each port, so a port picked by hand
# gets its rows at once instead of waiting for a read
port_sensors = {}

# A port picked by hand is read once, so its rows appear before
# Start Stream without opening the port a second time
preview_port = ""
preview_sensors = 0
preview_pending = False
preview_token = 0
preview_stop = None
preview_done = None
# Bumped when a read of the picked port finishes, so the timer puts
# the row count in step with that port
preview_result = 0
preview_applied = 0

# Stream start: every stream captures one orientation per sensor after
# the capture delay, and every bone moves from the pose it has at that
# moment, so a stop and start does not snap the bones back to rest
sample_count = 0
# Stream health, shown in the panel while a stream runs
last_sample_time = 0.0
stream_rate = 0.0
stream_bad_lines = 0

# Set by Zero Now and handled by the running stream timer
zero_pending = False

reference_data = None
reference_due = 0.0
capture_reference = False
# The pose each bone held when the reference was captured, one
# quaternion per sensor, so a later start moves from that pose
base_pose = {}
DEFAULT_START_DELAY = 0
# Start from the pose the bones hold now, not from the rest pose
DEFAULT_KEEP_POSE = True

# Auto re-zero: when every driven sensor holds still this long, the current
# pose becomes the new zero, so slow yaw drift does not build up
DEFAULT_AUTO_ZERO = True
STILL_TIME = 1.5
STILL_RESET_ANGLE = math.radians(2.0)

# Recording: while a stream runs, every new timeline frame gets a key on
# every driven bone, paced to the scene frame rate. The take is held in
# memory and written when recording stops, so it never pulls the live pose
# back while the take runs.
recording_active = False
record_start_time = 0.0
record_start_frame = 0
record_last_frame = 0
record_keys = 0
record_removed = 0
record_take = []

def parse_line(line):
    """Return the floats on a serial line, or None when it is not a sample.

    A sample is a whole number of quaternions, four floats per sensor, so the
    number of sensors is the length of the list divided by four.
    """
    parts = line.split(',')
    if len(parts) < 4 or len(parts) % 4:
        return None
    if len(parts) > MAX_SENSORS * 4:
        return None
    try:
        values = [float(v) for v in parts]
    except ValueError:
        return None
    if not all(math.isfinite(v) for v in values):
        return None
    return values

def split_samples(values):
    """Turn a flat list of floats into one (w, x, y, z) quaternion per sensor."""
    return [tuple(values[i:i + 4]) for i in range(0, len(values), 4)]

def list_serial_ports():
    """Every serial port the system reports right now."""
    if serial is None:
        return []
    try:
        return list(serial.tools.list_ports.comports())
    except Exception:
        return []

def list_serial_devices():
    """Every serial port name the system reports right now."""
    return [port.device for port in list_serial_ports()]

def known_sensor_count(device):
    """The sensor count last seen on one port, or 0 when it is not known."""
    if not device or device == "NONE":
        return 0
    count = port_sensors.get(device, 0)
    if not count and device == detected_port:
        count = detected_sensors
    return max(0, min(MAX_SENSORS, int(count)))

def remember_sensors(device, count):
    """Keep the sensor count seen on a port for the next port choice."""
    if not device or device == "NONE":
        return
    count = max(0, min(MAX_SENSORS, int(count)))
    if count:
        port_sensors[device] = count

def probe_port(device, baud=None, timeout=AUTO_READ_TIMEOUT, stop=None):
    """Look for samples on one port and report what it sends.

    Returns (lines, sensors, sent_bytes). A port that sends no bytes is left
    after AUTO_EMPTY_TIMEOUT seconds, so a port from another device costs one
    short look and never holds the board back.
    """
    if not baud:
        baud = BAUD_RATE
    connection = None
    good = 0
    sensors = 0
    sent = False
    try:
        connection = serial.Serial()
        connection.port = device
        connection.baudrate = baud
        connection.timeout = 0.05
        try:
            # Leave the control lines low so opening the port does not reset the board
            connection.dtr = False
            connection.rts = False
        except Exception:
            pass
        try:
            connection.open()
        except Exception:
            if stop is not None and stop.is_set():
                return 0, 0, False
            # A board that is still coming back can refuse the port for a moment
            time.sleep(0.1)
            try:
                connection.open()
            except Exception:
                return 0, 0, False

        # The empty clock starts after open, because a slow driver open is not
        # the same thing as a port that sends nothing
        empty_deadline = time.monotonic() + AUTO_EMPTY_TIMEOUT
        deadline = time.monotonic() + timeout
        while good < AUTO_ENOUGH_LINES and time.monotonic() < deadline:
            if stop is not None and stop.is_set():
                break
            if not sent and time.monotonic() >= empty_deadline:
                break
            try:
                raw = connection.readline()
            except Exception:
                break
            if not raw:
                continue
            sent = True
            values = parse_line(raw.decode('utf-8', errors='ignore').strip())
            if values is not None and all(abs(v) <= MAX_QUAT for v in values):
                good += 1
                sensors = max(sensors, len(values) // 4)
    finally:
        try:
            if connection is not None and connection.is_open:
                connection.close()
        except Exception:
            pass
    return good, sensors, sent

def probe_devices(devices, timeout=AUTO_READ_TIMEOUT, stop=None):
    """Probe every port at once and return the first one sending samples.

    Every port drops out by itself when it sends no bytes, so a silent port
    never holds the board back. The wait ends as soon as one port sends enough
    samples, or as soon as every probe has finished.
    """
    results = {}
    lock = threading.Lock()
    done = threading.Event()
    pending = [len(devices)]

    def worker(device):
        count, sensors, _sent = probe_port(device, stop=stop)
        with lock:
            results[device] = (count, sensors)
            pending[0] -= 1
            if count >= AUTO_ENOUGH_LINES or pending[0] <= 0:
                done.set()

    for device in devices:
        threading.Thread(target=worker, args=(device,), daemon=True).start()

    # A stuck driver must not hold detection open
    done.wait(timeout + 0.5)

    with lock:
        found = dict(results)
    best_device, best_count, best_sensors = "", 0, 0
    for device in sorted(found):
        count, sensors = found[device]
        if count >= AUTO_MIN_LINES:
            remember_sensors(device, sensors)
        if count > best_count:
            best_device, best_count, best_sensors = device, count, sensors
    if best_count < AUTO_MIN_LINES:
        return "", 0
    return best_device, best_sensors

def cancel_port_preview():
    """Stop the one-time look at a picked port and free the port."""
    global preview_token, preview_pending, preview_stop
    preview_token += 1
    preview_pending = False
    if preview_stop is not None:
        preview_stop.set()
    preview_stop = None

def stop_port_preview(device):
    """End a look at this port and wait until the port is closed."""
    global preview_sensors, preview_stop, preview_done
    if preview_port != device or preview_stop is None:
        return
    stop = preview_stop
    done = preview_done
    cancel_port_preview()
    if done is not None:
        # The read loop checks the stop flag every 0.05 seconds
        done.wait(1.0)

def preview_port_once(device):
    """Read a picked port once and publish its sensor count."""
    global preview_port, preview_sensors, preview_pending
    global preview_token, preview_stop, preview_done

    cancel_port_preview()
    token = preview_token
    stop = threading.Event()
    done = threading.Event()
    preview_stop = stop
    preview_done = done
    preview_port = device
    preview_sensors = known_sensor_count(device)
    preview_pending = True
    # The timer adds the rows on the main thread, so the scene is never
    # touched from this worker
    _ensure_auto_timer()

    def worker():
        global preview_sensors, preview_pending, preview_result
        try:
            found, sensors, sent = "", 0, False
            # A port the watcher is reading refuses the open for a moment,
            # so wait and try again instead of giving up at once
            for _ in range(AUTO_PORT_TRIES + 2):
                good, seen, wrote = probe_port(device, stop=stop)
                sent = sent or wrote
                if good >= AUTO_MIN_LINES:
                    found, sensors = device, seen
                    break
                if wrote:
                    # Bytes but no quaternion line, so it is not a board
                    break
                if stop.wait(0.4):
                    break
            if preview_token == token and not stop.is_set():
                count = known_sensor_count(device)
                if found == device and sensors:
                    count = sensors
                    remember_sensors(device, sensors)
                elif sent:
                    count = 0
                    port_sensors.pop(device, None)
                preview_sensors = count
                preview_pending = False
                preview_result += 1
        except Exception:
            # Never leave the panel waiting on a read that failed
            if preview_token == token:
                preview_pending = False
        finally:
            done.set()

    threading.Thread(target=worker, daemon=True).start()

def _auto_detect_worker():
    """Find the board's port once, then watch only for a change.

    Each port is tested when it first appears. A port that sends no samples
    is dropped after AUTO_PORT_TRIES short looks, so a port from another
    device never slows the board down again. A port that leaves the list is
    tested fresh when it comes back, so unplugging and replugging the board
    starts over. The idle clock restarts whenever the board is still plugged
    in or while a stream runs, so it only runs out after AUTO_IDLE_TIMEOUT
    seconds with no board seen at all. The loop then clears the port it left
    behind and stops, and the next Start Stream starts it again.
    """
    global auto_watch_active, auto_last_seen, auto_pending
    global auto_ports, auto_gone, auto_tries
    global detected_port, detected_sensors

    known = None
    while auto_watch_active:
        if serial is None:
            break

        devices = list_serial_devices()
        auto_ports = devices
        if known is None:
            known = devices
        if known != devices:
            gone = [device for device in known if device not in devices]
            if gone:
                auto_gone = gone
                auto_pending = True
        known = devices

        # A port that left the bus gets a fresh start when it returns
        for device in list(auto_tries):
            if device not in devices:
                del auto_tries[device]

        if detected_port:
            if detected_port in devices:
                auto_last_seen = time.monotonic()
            else:
                # Its port is gone, so the timer can clear it and its rows
                detected_port, detected_sensors = "", 0
                auto_pending = True

        if streaming_active:
            # The stream owns the port, so the board is plainly still there
            auto_last_seen = time.monotonic()
            time.sleep(AUTO_WATCH_INTERVAL)
            continue

        if not detected_port:
            fresh = [
                device for device in devices
                if auto_tries.get(device, 0) < AUTO_PORT_TRIES
            ]
            if fresh:
                port, sensors = probe_devices(fresh)
                if port:
                    detected_port, detected_sensors = port, sensors
                    remember_sensors(port, sensors)
                    auto_last_seen = time.monotonic()
                    auto_pending = True
                else:
                    for device in fresh:
                        auto_tries[device] = auto_tries.get(device, 0) + 1

        if time.monotonic() - auto_last_seen >= AUTO_IDLE_TIMEOUT:
            break

        time.sleep(AUTO_WATCH_INTERVAL if detected_port else AUTO_POLL_INTERVAL)

def _auto_apply_timer():
    """Main-thread timer that adopts the port the watcher found.

    It also forgets a port whose board has gone and drops the sensor rows that
    board left behind, so an unplug leaves nothing stale in the panel. The
    watcher publishes the port list, so this timer never blocks on the ports.
    """
    global auto_pending, auto_gone, detected_port, detected_sensors, latest_samples
    global preview_sensors, preview_pending, preview_result, preview_applied

    scene = getattr(bpy.context, "scene", None)
    pending = auto_pending
    auto_pending = False
    gone = auto_gone
    auto_gone = []

    if scene is not None and not streaming_active:
        current = getattr(scene, "mpu_com_port", "")
        if preview_result != preview_applied and preview_port == current:
            # A read of the picked port finished, so the rows now match
            # the line that port sends
            preview_applied = preview_result
            set_slots(scene, preview_sensors)
            tag_view3d_redraw(bpy.context)
        # A port keeps the count it last sent, so its rows are back
        # as soon as it is picked, before the stream starts
        count = known_sensor_count(current)
        if count and len(scene.bb_sensors) < count:
            ensure_slots(scene, count)
            tag_view3d_redraw(bpy.context)

        if pending and detected_port and (current in ("", "NONE") or current not in auto_ports):
            # Take over an empty choice or a port that is no longer there, so
            # a port picked by hand is left alone
            try:
                scene.mpu_com_port = detected_port
            except Exception:
                pass
            if detected_sensors:
                set_slots(scene, detected_sensors)
        elif current not in ("", "NONE") and current in gone:
            # The board was unplugged: clear its port but keep its rows,
            # so the bone picks and axis choices are ready next time
            try:
                scene.mpu_com_port = ""
            except Exception:
                pass
            detected_port, detected_sensors = "", 0
            latest_samples = []

    if auto_watch_active or preview_pending:
        return AUTO_UI_INTERVAL
    return None

def _ensure_auto_timer():
    if not bpy.app.timers.is_registered(_auto_apply_timer):
        bpy.app.timers.register(_auto_apply_timer, first_interval=0.1, persistent=True)

def start_auto_detect():
    """Start watching the ports so the board's port stays known."""
    global auto_watch_active, auto_watch_thread, auto_last_seen, auto_pending, auto_gone

    if serial is None:
        return False

    _ensure_auto_timer()
    # A manual start tests every port again, even one that was dropped
    auto_tries.clear()
    if auto_watch_active and auto_watch_thread is not None and auto_watch_thread.is_alive():
        return True

    auto_watch_active = True
    auto_pending = False
    auto_gone = []
    auto_last_seen = time.monotonic()
    auto_watch_thread = threading.Thread(target=_auto_detect_worker, daemon=True)
    auto_watch_thread.start()
    return True

def stop_auto_detect():
    """Stop the watcher, for example when the add-on is disabled."""
    global auto_watch_active, auto_pending
    auto_watch_active = False
    auto_pending = False
    try:
        if bpy.app.timers.is_registered(_auto_apply_timer):
            bpy.app.timers.unregister(_auto_apply_timer)
    except Exception:
        pass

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

def set_slots(scene, count):
    """Make the sensor rows match one port's sensor count exactly."""
    count = max(0, min(MAX_SENSORS, count))
    while len(scene.bb_sensors) > count:
        scene.bb_sensors.remove(len(scene.bb_sensors) - 1)
    while len(scene.bb_sensors) < count:
        scene.bb_sensors.add()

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

def sensor_mapping(slot):
    """Axis indices and signs for one sensor row."""
    return (
        int(slot.map_roll), float(slot.sign_roll),
        int(slot.map_pitch), float(slot.sign_pitch),
        int(slot.map_yaw), float(slot.sign_yaw),
    )

def sensor_smoothing(slot):
    """Step toward the newest reading, as a fraction of the remaining arc.

    The slider is a smoothness amount: a high value moves a bone slowly
    and smooth, and a low value follows the sensor fast. The step keeps a
    floor so a bone always reaches the target in the end.
    """
    smooth = max(0.01, min(1.0, slot.smoothing_factor))
    return max(0.02, 1.0 - smooth)

def quat_normalize(q):
    """Return a unit quaternion, or None when its length is too small."""
    length = math.sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3])
    if length < 1e-8:
        return None
    return (q[0] / length, q[1] / length, q[2] / length, q[3] / length)

def quat_multiply(a, b):
    """Hamilton product of two (w, x, y, z) quaternions."""
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return (
        aw * bw - ax * bx - ay * by - az * bz,
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
    )

def quat_conjugate(q):
    """The inverse rotation of a unit quaternion."""
    return (q[0], -q[1], -q[2], -q[3])

def quat_slerp(a, b, t):
    """Turn from a to b by t along the shortest arc."""
    a = quat_normalize(a)
    b = quat_normalize(b)
    if a is None or b is None:
        return None
    dot = sum(x * y for x, y in zip(a, b))
    if dot < 0.0:
        # q and -q are the same rotation, so use the nearer copy
        b = (-b[0], -b[1], -b[2], -b[3])
        dot = -dot
    if dot > 0.9995:
        blended = tuple(x + (y - x) * t for x, y in zip(a, b))
        return quat_normalize(blended)
    theta = math.acos(max(-1.0, min(1.0, dot)))
    sin_theta = math.sin(theta)
    first = math.sin((1.0 - t) * theta) / sin_theta
    second = math.sin(t * theta) / sin_theta
    return tuple(a[i] * first + b[i] * second for i in range(4))

def quat_from_matrix(matrix):
    """Return the unit quaternion of a 3x3 rotation matrix."""
    trace = matrix[0][0] + matrix[1][1] + matrix[2][2]
    if trace > 0.0:
        scale = math.sqrt(trace + 1.0) * 2.0
        w = 0.25 * scale
        x = (matrix[2][1] - matrix[1][2]) / scale
        y = (matrix[0][2] - matrix[2][0]) / scale
        z = (matrix[1][0] - matrix[0][1]) / scale
    elif matrix[0][0] > matrix[1][1] and matrix[0][0] > matrix[2][2]:
        scale = math.sqrt(1.0 + matrix[0][0] - matrix[1][1] - matrix[2][2]) * 2.0
        w = (matrix[2][1] - matrix[1][2]) / scale
        x = 0.25 * scale
        y = (matrix[0][1] + matrix[1][0]) / scale
        z = (matrix[0][2] + matrix[2][0]) / scale
    elif matrix[1][1] > matrix[2][2]:
        scale = math.sqrt(1.0 + matrix[1][1] - matrix[0][0] - matrix[2][2]) * 2.0
        w = (matrix[0][2] - matrix[2][0]) / scale
        x = (matrix[0][1] + matrix[1][0]) / scale
        y = 0.25 * scale
        z = (matrix[1][2] + matrix[2][1]) / scale
    else:
        scale = math.sqrt(1.0 + matrix[2][2] - matrix[0][0] - matrix[1][1]) * 2.0
        w = (matrix[1][0] - matrix[0][1]) / scale
        x = (matrix[0][2] + matrix[2][0]) / scale
        y = (matrix[1][2] + matrix[2][1]) / scale
        z = 0.25 * scale
    return quat_normalize((w, x, y, z))

def axis_quaternion(slot):
    """The rotation that turns sensor axes into the bone axes of one row.

    The pickers and signs are a signed permutation. A permutation with a
    negative determinant mirrors the frame, so it is not a rotation. The
    negated matrix has the same axes and is a real rotation, which keeps
    combined rotations in the same order.
    """
    r_idx, r_sign, p_idx, p_sign, y_idx, y_sign = sensor_mapping(slot)
    order = (p_idx, r_idx, y_idx)
    signs = [p_sign, r_sign, y_sign]
    inversions = 0
    for first in range(3):
        for second in range(first + 1, 3):
            if order[first] > order[second]:
                inversions += 1
    determinant = signs[0] * signs[1] * signs[2]
    if inversions % 2:
        determinant = -determinant
    if determinant < 0.0:
        signs = [-value for value in signs]
    matrix = [[0.0, 0.0, 0.0] for _ in range(3)]
    for row in range(3):
        matrix[row][order[row]] = signs[row]
    return quat_from_matrix(matrix)

def axis_remap(q, slot):
    """Move one sensor quaternion into the bone axes of one row.

    The pickers and signs build a signed axis swap, and the whole quaternion
    is turned by it. A component swap alone breaks when two rotations
    combine, because a quaternion component is not an independent angle.
    """
    q = quat_normalize(q)
    if q is None:
        return None
    axis = axis_quaternion(slot)
    if axis is None:
        return None
    return quat_normalize(quat_multiply(quat_multiply(axis, q), quat_conjugate(axis)))

def bone_quaternion(sample, slot, reference=None, base=None):
    """The quaternion one bone takes from one sensor reading.

    With a reference, the sample is turned into the movement since that
    reference in the sensor's own frame. A base pose is added on top, so the
    bone moves from the pose it had at the reference instead of snapping back
    to rest.
    """
    q = quat_normalize(sample)
    if q is None:
        return None
    if reference is not None:
        ref = quat_normalize(reference)
        if ref is not None:
            q = quat_multiply(quat_conjugate(ref), q)
    q = quat_normalize(axis_remap(q, slot))
    if q is None or base is None:
        return q
    pose = quat_normalize(base)
    if pose is None:
        return q
    return quat_normalize(quat_multiply(pose, q))

def resolve_targets(context, slots):
    """Pair every assigned slot with its bone.

    Only a row with a bone assigned drives a bone. An empty row is read and
    ignored, so a stream never moves a bone that nobody picked on a row.
    """
    targets = []
    armature = find_armature(context)
    if armature is not None:
        for index, slot in enumerate(slots):
            name = slot.bone_name
            if name and name in armature.pose.bones:
                targets.append((index, armature.pose.bones[name]))
    return targets

def record_frame(start_frame, elapsed, fps, fps_base):
    """The timeline frame for a moment in a recording.

    Keys are paced to the scene frame rate, so a take of N seconds gets N
    seconds of keys no matter how often the timer ticks.
    """
    rate = fps / fps_base if fps_base else fps
    if rate <= 0:
        return start_frame
    return start_frame + int(round(elapsed * rate))

def animation_playing(context):
    """True while the timeline plays the scene back."""
    screen = getattr(context, "screen", None)
    if screen is None:
        return False
    try:
        return bool(screen.is_animation_playing)
    except Exception:
        return False

def bone_fcurves(bone):
    """Every F-curve the action holds for this bone's owner.

    Blender 4.4 and later keep curves on an action slot, and Blender 5.0
    removed action.fcurves. Try the old list, then the slot helper, then
    the layer and channelbag walk.
    """
    owner = getattr(bone, "id_data", None)
    animation = getattr(owner, "animation_data", None)
    action = getattr(animation, "action", None)
    if action is None:
        return []

    curves = getattr(action, "fcurves", None)
    if curves is not None:
        try:
            found = list(curves)
        except Exception:
            found = []
        if found:
            return found

    try:
        from bpy_extras import anim_utils
        bag = anim_utils.action_get_channelbag_for_slot(
            action, getattr(animation, "action_slot", None)
        )
        if bag is not None:
            return list(bag.fcurves)
    except Exception:
        pass

    found = []
    for layer in getattr(action, "layers", []):
        for strip in getattr(layer, "strips", []):
            for bag in getattr(strip, "channelbags", []):
                found.extend(bag.fcurves)
    return found

def bone_curve_path(bone):
    return f'pose.bones["{bone.name}"].rotation_quaternion'

def bone_has_keys(bone):
    """True when this bone already has rotation keys in its action."""
    path = bone_curve_path(bone)
    for curve in bone_fcurves(bone):
        if curve.data_path == path and len(curve.keyframe_points):
            return True
    return False

def driven_bones_with_keys(context, slots):
    """Names of the driven bones that already hold rotation keys."""
    names = []
    for _, bone in resolve_targets(context, slots):
        if bone_has_keys(bone):
            names.append(bone.name)
    return names

def linear_bone_frame(bone, frame):
    """Make the keys just inserted on this bone use linear interpolation."""
    path = bone_curve_path(bone)
    for curve in bone_fcurves(bone):
        if curve.data_path != path:
            continue
        for point in curve.keyframe_points:
            if abs(point.co[0] - frame) < 0.5:
                point.interpolation = 'LINEAR'

def rotation_curves(bone):
    """This bone's four rotation curves, in W, X, Y and Z order.

    The list is shorter when a channel has no curve yet.
    """
    path = bone_curve_path(bone)
    found = {}
    for curve in bone_fcurves(bone):
        if curve.data_path != path:
            continue
        index = getattr(curve, "array_index", -1)
        if 0 <= index < 4:
            found[index] = curve
    return [found[index] for index in range(4) if index in found]

def clear_curve_range(curves, start, end):
    """Delete every key from start to end and keep the keys outside."""
    removed = 0
    for curve in curves:
        points = curve.keyframe_points
        for point in reversed(list(points)):
            if start <= point.co[0] <= end:
                points.remove(point)
                removed += 1
        try:
            curve.update()
        except Exception:
            pass
    return removed

def replace_bone_take(bone, start, end, keys):
    """Write a take over this bone's old keys in the take's frame range.

    Keys before start and after end stay, so a short take replaces only the
    part of the animation it covers. When the curves exist, the points are
    added directly, so a long take is written at once.
    """
    if not keys:
        return 0
    curves = rotation_curves(bone)
    removed = clear_curve_range(curves, start, end)
    if len(curves) != 4:
        # A bone with no action yet needs Blender to create the curves
        for frame, quaternion in keys:
            record_bone(bone, frame, quaternion)
        return removed
    bone.rotation_mode = 'QUATERNION'
    for frame, quaternion in keys:
        for index, curve in enumerate(curves):
            point = curve.keyframe_points.insert(
                frame, quaternion[index], options={'FAST'}
            )
            point.interpolation = 'LINEAR'
    for curve in curves:
        try:
            curve.update()
        except Exception:
            pass
    return removed

def record_bone(bone, frame, quaternion=None, restore=None):
    """Key one bone's rotation at one frame.

    A quaternion keys that value and restore puts the displayed pose back
    after the key. Recording passes the raw sensor pose, so Smooth stays a
    viewport effect and its lag never lands in the take.
    """
    if quaternion is not None:
        bone.rotation_mode = 'QUATERNION'
        bone.rotation_quaternion = quaternion
    try:
        bone.keyframe_insert(
            data_path="rotation_quaternion",
            frame=frame,
            group=bone.name,
        )
    finally:
        if quaternion is not None and restore is not None:
            bone.rotation_quaternion = restore
    # A take moves in a straight line between keys instead of a Bezier
    # overshoot. This is cosmetic, so a failure never stops the key.
    try:
        linear_bone_frame(bone, frame)
    except Exception:
        pass
    return True

def still_angle(before, after):
    """Largest change between two sets of pose quaternions, in radians."""
    moved = 0.0
    for index, quaternion in after.items():
        start = before.get(index)
        if start is None:
            return math.pi
        delta = quat_normalize(quat_multiply(quat_conjugate(start), quaternion))
        if delta is None:
            return math.pi
        angle = 2.0 * math.acos(min(1.0, abs(delta[0])))
        if angle > moved:
            moved = angle
    return moved

def rezero_pose(samples, pose_updates):
    """Make the current pose the new zero without moving the bones."""
    global reference_data, base_pose
    reference_data = [tuple(s) for s in samples]
    for index, bone, _, _ in pose_updates:
        base_pose[index] = tuple(bone.matrix_basis.to_quaternion())

def stop_recording(context=None):
    """End a take and write it over the old keys in its frame range."""
    global recording_active, record_take, record_removed
    if not recording_active:
        return
    recording_active = False
    frames = record_take
    record_take = []
    record_removed = 0
    if not frames:
        return
    if context is None:
        context = bpy.context
    armature = find_armature(context)
    if armature is None:
        return

    names = []
    for _frame, values in frames:
        for name in values:
            if name not in names:
                names.append(name)

    for name in names:
        bone = armature.pose.bones.get(name)
        if bone is None:
            continue
        keys = [
            (frame, values[name])
            for frame, values in frames
            if name in values
        ]
        record_removed += replace_bone_take(
            bone, record_start_frame, record_last_frame, keys
        )

def serial_worker(port, baud):
    global ser_connection, latest_samples, streaming_active, sample_count, stream_lost
    global last_sample_time, stream_bad_lines
    if serial is None:
        print("BoneBridge: pyserial is not available, so the stream cannot start")
        streaming_active = False
        return
    connection = None
    lost = False
    try:
        connection = serial.Serial(port, baud, timeout=0.1)
        ser_connection = connection
        while streaming_active:
            # A blocking read keeps the thread idle between samples
            raw = connection.readline()
            if not raw:
                continue
            line = raw.decode('utf-8', errors='ignore').strip()
            if not line:
                continue
            values = parse_line(line)
            if values is None:
                stream_bad_lines += 1
                continue
            latest_samples = split_samples(values)
            last_sample_time = time.monotonic()
            sample_count += 1
    except Exception as e:
        print(f"Serial error: {e}")
        # A user stop closes the port too, so only a connection that was open
        # counts as the board dropping off
        lost = streaming_active and connection is not None
    finally:
        try:
            if connection is not None and connection.is_open:
                connection.close()
        except Exception:
            pass
        if ser_connection is connection:
            ser_connection = None
            streaming_active = False
            # _drop_stream may have already flagged the loss on this thread's
            # behalf, so never clear the flag here
            stream_lost = stream_lost or lost

def get_serial_ports(self, context):
    items = [("", "No port selected", "Leave it empty and let auto detect find the board")]
    for port in list_serial_ports():
        items.append((port.device, port.device, port.description))
    return items

# Each row maps the three bone rotation channels to the three sensor angles.
# The pickers therefore hold a permutation, and changing one picker swaps the
# channel that already uses the chosen angle.
AXIS_IDS = ('0', '1', '2')
_axes_guard = False

def _axis_values(slot):
    return [int(slot.map_roll), int(slot.map_pitch), int(slot.map_yaw)]

def _write_axis(slot, index, axis):
    current = _axis_values(slot)
    if current[index] == axis:
        return
    value = AXIS_IDS[axis]
    if index == 0:
        slot.map_roll = value
    elif index == 1:
        slot.map_pitch = value
    else:
        slot.map_yaw = value

def repair_axes(slot):
    """Make a row a full Roll/Pitch/Yaw mapping again.

    Rows saved before the pickers swapped could hold the same angle twice and
    miss another. The first occurrence of each angle stays where it is and the
    free channels take the missing angles in channel order.
    """
    global _axes_guard
    if _axes_guard:
        return
    values = _axis_values(slot)
    if sorted(values) == [0, 1, 2]:
        return

    seen = set()
    result = []
    for value in values:
        if value in seen:
            result.append(None)
        else:
            seen.add(value)
            result.append(value)
    missing = [axis for axis in (0, 1, 2) if axis not in seen]
    for index, value in enumerate(result):
        if value is None:
            result[index] = missing.pop(0)

    _axes_guard = True
    try:
        for index, value in enumerate(result):
            _write_axis(slot, index, value)
    finally:
        _axes_guard = False

def _axis_changed(slot, changed):
    """Swap the channel that already uses the angle just picked.

    The three channels are a permutation, so changing one to an angle another
    channel uses moves that channel to the angle this one left. One click then
    turns a duplicate into a full mapping instead of leaving a dead channel.
    """
    global _axes_guard
    if _axes_guard:
        return
    _axes_guard = True
    try:
        values = _axis_values(slot)
        picked = values[changed]
        others = [index for index in range(3) if index != changed]
        duplicate = next((index for index in others if values[index] == picked), None)
        if duplicate is not None:
            untouched = {values[index] for index in others}
            old = next((axis for axis in (0, 1, 2) if axis not in untouched), None)
            if old is not None:
                _write_axis(slot, duplicate, old)
    finally:
        _axes_guard = False
    repair_axes(slot)

def _roll_changed(slot, context):
    _axis_changed(slot, 0)

def _pitch_changed(slot, context):
    _axis_changed(slot, 1)

def _yaw_changed(slot, context):
    _axis_changed(slot, 2)

# The six full mappings, ordered so one step always swaps two channels.
# The refresh button walks this list, so no click can repeat an angle.
AXIS_ORDER = (
    (0, 1, 2),
    (1, 0, 2),
    (1, 2, 0),
    (2, 1, 0),
    (2, 0, 1),
    (0, 2, 1),
)

def cycle_axes(slot):
    """Try the next full Roll/Pitch/Yaw mapping on one row.

    Each click moves one step through the six mappings, and the current
    mapping decides the next one, so the row never holds two of the same
    angle. A picker set by hand continues the cycle from where it is.
    """
    global _axes_guard
    values = tuple(_axis_values(slot))
    if values not in AXIS_ORDER:
        repair_axes(slot)
        values = tuple(_axis_values(slot))
    next_values = AXIS_ORDER[(AXIS_ORDER.index(values) + 1) % len(AXIS_ORDER)]
    _axes_guard = True
    try:
        for index, value in enumerate(next_values):
            _write_axis(slot, index, value)
    finally:
        _axes_guard = False

axis_items = [('0', 'Roll', ''), ('1', 'Pitch', ''), ('2', 'Yaw', '')]
sign_items = [('1', '+', ''), ('-1', '-', '')]

class BB_SensorSlot(bpy.types.PropertyGroup):
    bone_name: bpy.props.StringProperty(
        name="Bone",
        description="Pose bone driven by this sensor"
    )
    map_roll: bpy.props.EnumProperty(
        name="Map Roll",
        description="Sensor axis for the bone's roll channel; picking one swaps it with the channel that already uses it",
        items=axis_items,
        default='0',
        update=_roll_changed,
    )
    sign_roll: bpy.props.EnumProperty(name="Sign Roll", items=sign_items, default='1')
    map_pitch: bpy.props.EnumProperty(
        name="Map Pitch",
        description="Sensor axis for the bone's pitch channel; picking one swaps it with the channel that already uses it",
        items=axis_items,
        default='1',
        update=_pitch_changed,
    )
    sign_pitch: bpy.props.EnumProperty(name="Sign Pitch", items=sign_items, default='1')
    map_yaw: bpy.props.EnumProperty(
        name="Map Yaw",
        description="Sensor axis for the bone's yaw channel; picking one swaps it with the channel that already uses it",
        items=axis_items,
        default='2',
        update=_yaw_changed,
    )
    sign_yaw: bpy.props.EnumProperty(name="Sign Yaw", items=sign_items, default='1')
    smoothing_factor: bpy.props.FloatProperty(
        name="Smoothing",
        description="Higher is smoother and slower, lower follows the sensor faster",
        default=DEFAULT_SMOOTHING,
        min=0.01,
        max=1.0,
        precision=2
    )

class MPU_OT_SetPort(bpy.types.Operator):
    bl_idname = "object.mpu_set_port"
    bl_label = "Set Serial Port"
    bl_options = {'INTERNAL'}

    port: bpy.props.EnumProperty(
        name="Port",
        description="Serial port to stream from",
        items=get_serial_ports,
    )

    def execute(self, context):
        scene = getattr(context, "scene", None)
        if scene is None:
            return {'CANCELLED'}
        scene.mpu_com_port = self.port
        # The rows always show the list of the selected port
        set_slots(scene, known_sensor_count(self.port))
        if self.port:
            preview_port_once(self.port)
        else:
            cancel_port_preview()
        tag_view3d_redraw(context)
        return {'FINISHED'}

class MPU_OT_StartStream(bpy.types.Operator):
    bl_idname = "object.mpu_start_stream"
    bl_label = "Start BoneBridge Stream"

    _timer = None
    _state = 'STREAMING'
    _port = ""
    _last_rx = 0.0
    _next_port_check = 0.0
    _seen_samples = 0
    _start_delay = 0
    _keep_pose = DEFAULT_KEEP_POSE
    _auto_zero = DEFAULT_AUTO_ZERO
    _still_ref = None
    _still_since = 0.0
    _still_done = False
    _health_time = 0.0
    _health_samples = 0
    _pose_paused = False

    def _open_port(self, context, port):
        global streaming_active, stream_lost, ser_connection, latest_samples
        global smoothed_data, reference_data, capture_reference, reference_due
        global base_pose, stream_rate, stream_bad_lines, last_sample_time, zero_pending

        try:
            if ser_connection is not None and hasattr(ser_connection, 'is_open') and ser_connection.is_open:
                ser_connection.close()
        except Exception:
            pass

        latest_samples = []
        stream_lost = False
        streaming_active = True
        stream_rate = 0.0
        stream_bad_lines = 0
        last_sample_time = 0.0
        zero_pending = False
        self._port = port
        self._last_rx = time.monotonic()
        self._next_port_check = 0.0
        self._seen_samples = sample_count
        self._health_time = time.monotonic()
        self._health_samples = sample_count
        threading.Thread(target=serial_worker, args=(port, BAUD_RATE), daemon=True).start()

        stop_recording(context)
        smoothed_data = []
        reference_data = None
        base_pose = {}
        reference_due = time.monotonic() + self._start_delay
        capture_reference = True
        if self._start_delay:
            self.report({'INFO'}, f"BoneBridge stream started on {port}, capture pose in {self._start_delay} s.")
        else:
            self.report({'INFO'}, f"BoneBridge stream started on {port}.")

    def _remove_timer(self, context):
        if self._timer is not None:
            try:
                context.window_manager.event_timer_remove(self._timer)
            except Exception:
                pass
            self._timer = None

    def _drop_stream(self):
        """Stop a stream whose port has gone."""
        global streaming_active, stream_lost, ser_connection
        streaming_active = False
        stream_lost = True
        try:
            if ser_connection is not None and hasattr(ser_connection, 'is_open') and ser_connection.is_open:
                ser_connection.close()
        except Exception:
            pass

    def _clear_lost_sensors(self, context):
        """End a stream whose board dropped, and keep its rows for next time."""
        global stream_lost, detected_port, detected_sensors, latest_samples
        if not stream_lost:
            return
        stream_lost = False
        detected_port, detected_sensors = "", 0
        latest_samples = []
        try:
            context.scene.mpu_com_port = ""
        except Exception:
            pass
        self.report({'WARNING'}, "Board disconnected: stream stopped.")

    def execute(self, context):
        if serial is None:
            self.report({'ERROR'}, MISSING_SERIAL)
            return {'CANCELLED'}

        if streaming_active:
            return {'CANCELLED'}

        wm = context.window_manager
        scene = context.scene
        if scene is None:
            return {'CANCELLED'}
        self._start_delay = max(0, int(scene.bb_start_delay))
        self._keep_pose = bool(scene.bb_keep_pose)
        self._auto_zero = bool(scene.bb_auto_zero)
        self._still_ref = None
        self._still_since = 0.0
        self._still_done = False
        devices = list_serial_devices()
        port = scene.mpu_com_port if scene.mpu_com_port in devices else ""
        if port:
            stop_port_preview(port)
            self._state = 'STREAMING'
            self._open_port(context, port)
        else:
            # Nothing usable selected: forget a port whose board has gone and
            # wait for the watcher to find the board
            try:
                scene.mpu_com_port = ""
            except Exception:
                pass
            if not devices:
                self.report({'ERROR'}, "No serial ports found. Plug the board in and try again.")
                return {'CANCELLED'}
            start_auto_detect()
            self._state = 'SCANNING'

        self._timer = wm.event_timer_add(0.02, window=context.window)
        wm.modal_handler_add(self)
        return {'RUNNING_MODAL'}

    def modal(self, context, event):
        global streaming_active, smoothed_data, capture_reference, reference_data
        global reference_due
        global base_pose, zero_pending
        global recording_active, record_keys, record_last_frame
        global record_start_time, record_start_frame, record_take
        global stream_rate

        if event.type != 'TIMER':
            return {'PASS_THROUGH'}

        if self._state == 'SCANNING':
            if not detected_port:
                if auto_watch_active:
                    return {'PASS_THROUGH'}
                self._remove_timer(context)
                self.report({'ERROR'}, "No BoneBridge board answered on any port.")
                return {'CANCELLED'}
            wm = context.window_manager
            self._remove_timer(context)
            try:
                context.scene.mpu_com_port = detected_port
            except Exception:
                pass
            ensure_slots(context.scene, detected_sensors)
            self._open_port(context, detected_port)
            self._state = 'STREAMING'
            self._timer = wm.event_timer_add(0.02, window=context.window)
            return {'PASS_THROUGH'}

        if not streaming_active:
            stop_recording(context)
            self._remove_timer(context)
            self._clear_lost_sensors(context)
            return {'FINISHED'}

        samples = latest_samples
        scene = context.scene
        now = time.monotonic()

        if sample_count != self._seen_samples:
            self._seen_samples = sample_count
            self._last_rx = now
        elif now - self._last_rx > DISCONNECT_GRACE and now >= self._next_port_check:
            # A silent stream whose port is gone is over even when the driver
            # keeps the dead handle open instead of raising
            self._next_port_check = now + PORT_CHECK_INTERVAL
            if self._port not in list_serial_devices():
                self._drop_stream()
                self._remove_timer(context)
                self._clear_lost_sensors(context)
                return {'FINISHED'}

        if not samples or scene is None:
            tag_view3d_redraw(context)
            return {'PASS_THROUGH'}

        # The checkbox stays live, so Auto Re-Zero can be turned off in the
        # middle of a take without stopping the stream
        auto_zero = bool(scene.bb_auto_zero)
        if auto_zero and not self._auto_zero:
            self._still_ref = None
        self._auto_zero = auto_zero
        if now - self._health_time >= 1.0:
            stream_rate = (sample_count - self._health_samples) / (now - self._health_time)
            self._health_samples = sample_count
            self._health_time = now

        # A sensor appeared on the line, so give it a row to be assigned
        remember_sensors(self._port, len(samples))
        if len(samples) > len(scene.bb_sensors):
            ensure_slots(scene, len(samples))

        targets = resolve_targets(context, scene.bb_sensors)
        if not targets:
            tag_view3d_redraw(context)
            return {'PASS_THROUGH'}

        # Animation playback owns the pose while it runs. The stream keeps
        # reading, so stopping playback gives the live pose back at once and
        # the user does not need to capture the pose again.
        if animation_playing(context):
            if not self._pose_paused:
                self._pose_paused = True
                self._pose_pause_time = now
            tag_view3d_redraw(context)
            return {'PASS_THROUGH'}
        if getattr(self, "_pose_paused", False):
            self._pose_paused = False
            if capture_reference:
                # The capture delay counts only time that the live pose ran
                reference_due += now - self._pose_pause_time
            smoothed_data = []
            if recording_active and record_last_frame >= record_start_frame:
                # Continue the take after the last frame it wrote
                fps = getattr(scene.render, "fps", 24)
                fps_base = getattr(scene.render, "fps_base", 1.0)
                rate = fps / fps_base if fps_base else fps
                if rate > 0:
                    record_start_time = now - (
                        (record_last_frame + 1 - record_start_frame) / rate
                    )

        if capture_reference:
            if now >= reference_due:
                reference_data = [tuple(s) for s in samples]
                # With Keep Final Pose on, the pose the bones have now is the base
                # for the new reference, so they hold it instead of snapping
                # to rest. With it off the base stays empty, so the new
                # reference is the rest pose.
                base_pose.clear()
                if self._keep_pose:
                    for index, bone in targets:
                        if index < len(samples):
                            base_pose[index] = tuple(bone.matrix_basis.to_quaternion())
                capture_reference = False
                # A recording pressed during the capture delay starts with
                # the first frame of movement, not with the countdown
                if recording_active and record_keys == 0:
                    record_start_frame = scene.frame_current
                    record_start_time = now
            else:
                # Hold the current pose until the capture delay ends
                tag_view3d_redraw(context)
                return {'PASS_THROUGH'}

        while len(smoothed_data) < len(samples):
            smoothed_data.append(None)

        pose_updates = []

        for index, bone in targets:
            if index >= len(samples):
                continue

            slot = scene.bb_sensors[index]
            reference = None
            if reference_data is not None and index < len(reference_data):
                reference = reference_data[index]

            base = base_pose.get(index)
            target = bone_quaternion(samples[index], slot, reference, base)
            if target is None:
                continue

            state = smoothed_data[index]
            if state is None:
                state = target
            else:
                moved = quat_slerp(state, target, sensor_smoothing(slot))
                if moved is None:
                    continue
                state = moved
            smoothed_data[index] = state

            bone.rotation_mode = 'QUATERNION'
            bone.rotation_quaternion = state

            # A take keeps the raw sensor pose. Smoothing stays a viewport
            # effect, so its lag never lands in the keys.
            pose_updates.append((index, bone, target, state))

        # Zero Now is handled here, on the main thread, so the next sample is
        # measured from the pose the bones hold right now
        if zero_pending:
            zero_pending = False
            rezero_pose(samples, pose_updates)
            self._still_ref = None
            self._still_since = now
            self._still_done = False

        if recording_active:
            fps = getattr(scene.render, "fps", 24)
            fps_base = getattr(scene.render, "fps_base", 1.0)
            frame = record_frame(
                record_start_frame,
                now - record_start_time,
                fps,
                fps_base,
            )
            if frame > record_last_frame:
                # Hold the raw sensor pose for this frame. The take is
                # written when recording stops, so the action cannot pull
                # the bone back to an older pose while the stream runs.
                values = {}
                for _index, bone, target, _state in pose_updates:
                    values[bone.name] = tuple(target)
                if values:
                    record_take.append((frame, values))
                    record_last_frame = frame
                    record_keys += len(values)

        # When every driven sensor holds still, rebase the mapping on the
        # current pose. The bones stay where they are, and the yaw error
        # that built up during the last move is gone.
        if self._auto_zero and pose_updates:
            raw = {index: target for index, _, target, _ in pose_updates}
            if self._still_ref is None:
                self._still_ref = raw
                self._still_since = now
                self._still_done = False
            else:
                moved = still_angle(self._still_ref, raw)
                if moved > STILL_RESET_ANGLE:
                    self._still_ref = raw
                    self._still_since = now
                    self._still_done = False
                elif not self._still_done and now - self._still_since >= STILL_TIME:
                    rezero_pose(samples, pose_updates)
                    self._still_done = True

        tag_view3d_redraw(context)
        return {'PASS_THROUGH'}

    def cancel(self, context):
        global streaming_active
        stop_recording(context)
        streaming_active = False
        self._remove_timer(context)


class MPU_OT_StopStream(bpy.types.Operator):
    bl_idname = "object.mpu_stop_stream"
    bl_label = "Stop BoneBridge Stream"

    def execute(self, context):
        global streaming_active, ser_connection
        stop_recording(context)
        streaming_active = False
        try:
            if ser_connection is not None and hasattr(ser_connection, 'is_open') and ser_connection.is_open:
                ser_connection.close()
        except Exception:
            pass
        self.report({'INFO'}, "BoneBridge stream stopped.")
        return {'FINISHED'}

class MPU_OT_RecordStream(bpy.types.Operator):
    bl_idname = "object.mpu_record_stream"
    bl_label = "Record BoneBridge Stream"
    bl_description = (
        "Key every driven bone on each new frame until recording is stopped; "
        "the stream must be running"
    )

    def invoke(self, context, event):
        if recording_active or not streaming_active:
            return self.execute(context)
        scene = context.scene
        if scene is None:
            return self.execute(context)
        names = driven_bones_with_keys(context, scene.bb_sensors)
        if not names:
            return self.execute(context)
        return context.window_manager.invoke_confirm(
            self,
            event,
            title="Existing animation",
            message=(
                f"{len(names)} driven bone(s) already have keys. "
                "This take replaces keys between its start and stop frames "
                "and can change that animation. Press I know to continue, "
                "or Cancel to keep the take you have."
            ),
            confirm_text="I know",
            icon='WARNING',
        )

    def execute(self, context):
        global recording_active, record_start_time, record_start_frame
        global record_last_frame, record_keys, record_take, record_removed

        if not streaming_active:
            self.report({'ERROR'}, "Start the stream before recording.")
            return {'CANCELLED'}

        if recording_active:
            stop_recording(context)
            if record_removed:
                self.report(
                    {'INFO'},
                    f"Recording stopped, {record_keys} keys added, "
                    f"{record_removed} old keys replaced.",
                )
            else:
                self.report({'INFO'}, f"Recording stopped, {record_keys} keys added.")
            return {'FINISHED'}

        scene = context.scene
        if scene is None:
            return {'CANCELLED'}

        recording_active = True
        record_take = []
        record_removed = 0
        record_start_frame = scene.frame_current
        record_start_time = time.monotonic()
        record_last_frame = record_start_frame - 1
        record_keys = 0
        self.report({'INFO'}, f"Recording from frame {record_start_frame}.")
        return {'FINISHED'}

class MPU_OT_CycleAxes(bpy.types.Operator):
    bl_idname = "object.mpu_cycle_axes"
    bl_label = "Next Axis Mapping"
    bl_description = "Axis corrector: try the next full Roll, Pitch and Yaw mapping on this sensor"

    index: bpy.props.IntProperty(name="Sensor", default=0, min=0)

    def execute(self, context):
        scene = context.scene
        if scene is None or self.index >= len(scene.bb_sensors):
            return {'CANCELLED'}
        cycle_axes(scene.bb_sensors[self.index])
        tag_view3d_redraw(context)
        return {'FINISHED'}


class MPU_OT_ZeroNow(bpy.types.Operator):
    bl_idname = "object.mpu_zero_now"
    bl_label = "Zero Now"
    bl_description = "Make the pose the bones hold now the new zero without moving them"

    def execute(self, context):
        global zero_pending
        if not streaming_active:
            self.report({'ERROR'}, "Start the stream before zeroing.")
            return {'CANCELLED'}
        zero_pending = True
        return {'FINISHED'}


class MPU_OT_CopyDiagnostics(bpy.types.Operator):
    bl_idname = "object.mpu_copy_diagnostics"
    bl_label = "Copy BoneBridge Diagnostics"

    def execute(self, context):
        scene = context.scene
        if scene is None:
            return {'CANCELLED'}
        version = ".".join(str(part) for part in bl_info["version"])
        armature = find_armature(context)
        lines = [
            f"BoneBridge {version}",
            f"Blender {bpy.app.version_string}",
            f"Python {sys.version.split()[0]}",
            f"Platform {sys.platform}",
            f"Port {scene.mpu_com_port or 'none'}",
            f"Streaming {streaming_active}",
            f"Recording {recording_active}",
            f"Samples {sample_count}",
            f"Lines/s {stream_rate:.1f}",
            f"Bad lines {stream_bad_lines}",
            f"Sensors on line {len(latest_samples)}",
            f"Detected port {detected_port or 'none'} ({detected_sensors} sensors)",
            f"Auto detect {auto_watch_active}",
            f"Armature {getattr(armature, 'name', 'none')}",
        ]
        for index, slot in enumerate(scene.bb_sensors):
            lines.append(
                f"S{index + 1} bone={slot.bone_name or '-'} "
                f"map={slot.map_roll},{slot.map_pitch},{slot.map_yaw} "
                f"sign={slot.sign_roll},{slot.sign_pitch},{slot.sign_yaw} "
                f"smooth={slot.smoothing_factor:.2f}"
            )
        context.window_manager.clipboard = "\n".join(lines)
        self.report({'INFO'}, "Diagnostics copied.")
        return {'FINISHED'}


class MPU_PT_Panel(bpy.types.Panel):
    bl_label = "BoneBridge"
    bl_idname = "VIEW3D_PT_mpu_linker"
    bl_space_type = 'VIEW_3D'
    bl_region_type = 'UI'
    bl_category = "BoneBridge"

    def draw(self, context):
        layout = self.layout
        scene = context.scene
        slots = scene.bb_sensors
        port = scene.mpu_com_port

        if serial is None:
            box = layout.box()
            box.label(text="pyserial is missing", icon='ERROR')
            box.label(text="Reinstall the full zip")

        if streaming_active:
            layout.operator("object.mpu_stop_stream", icon='PAUSE', text="Stop Stream")
            row = layout.row(align=True)
            if recording_active:
                row.operator("object.mpu_record_stream", icon='PAUSE', text="Stop Recording")
                row.label(text=f"{record_keys} keys", icon='KEYFRAME')
            else:
                row.operator("object.mpu_record_stream", icon='REC', text="Record")
            if capture_reference:
                remaining = max(0, int(math.ceil(reference_due - time.monotonic())))
                layout.label(text=f"Hold the pose, capture in {remaining} s", icon='SORTTIME')
            else:
                layout.label(text="Start pose captured, movement is live", icon='CHECKMARK')
            layout.label(text="Status: Streaming Active...", icon='REC')
            layout.label(text=f"Sensors on the line: {len(latest_samples)}", icon='DRIVER')
            layout.label(text=f"Port: {port}", icon='PLUGIN')

            if last_sample_time:
                age = max(0.0, time.monotonic() - last_sample_time)
                icon = 'CHECKMARK' if age < 1.0 else 'ERROR'
                layout.label(
                    text=f"Health: {stream_rate:.1f} lines/s, {age:.1f} s ago",
                    icon=icon,
                )
            else:
                layout.label(text="Health: waiting for the first sample", icon='SORTTIME')
            if stream_bad_lines:
                layout.label(text=f"Skipped lines: {stream_bad_lines}", icon='INFO')

            row = layout.row(align=True)
            row.prop(scene, "bb_auto_zero", text="Auto Re-Zero")
            row.operator("object.mpu_zero_now", text="Zero Now", icon='ORIENTATION_GLOBAL')
        else:
            row = layout.row(align=True)
            row.label(text="Port")
            row.operator_menu_enum(
                "object.mpu_set_port", "port",
                text=port or "No port selected",
            )
            if preview_pending and preview_port == port:
                layout.label(text="Reading the port for sensors", icon='SORTTIME')
            elif auto_watch_active:
                layout.label(text="Auto detect: watching the ports", icon='SORTTIME')
            elif detected_port:
                layout.label(text="Auto detect: board found", icon='CHECKMARK')
            else:
                layout.label(text="Auto detect: paused, no board for 20 min", icon='PAUSE')

            row = layout.row(align=True)
            row.prop(scene, "bb_start_delay", text="Capture Delay (s)")

            row = layout.row(align=True)
            row.prop(scene, "bb_keep_pose", text="Keep Final Pose")

            row = layout.row(align=True)
            row.prop(scene, "bb_auto_zero", text="Auto Re-Zero When Still")

            if port and port != "NONE":
                layout.operator("object.mpu_start_stream", icon='PLAY', text="Start Stream")
            else:
                layout.operator("object.mpu_start_stream", icon='PLAY', text="Start Stream (Auto Port)")
            layout.label(text="Status: Ready", icon='INFO')

        box = layout.box()
        box.label(text="Serial", icon='PLUGIN')
        box.label(text=f"Baud {BAUD_RATE}, fixed in the sketch")
        box.label(text=f"I2C address {SENSOR_ADDRESS} or {SENSOR_ADDRESS_ALTERNATE}, set by PS0")
        box.label(text="Both are read-only in this panel", icon='INFO')

        box = layout.box()
        box.label(text="Sensor Bones", icon='BONE_DATA')
        armature = find_armature(context)
        count = known_sensor_count(port)
        if not count and not port:
            count = detected_sensors
        if count and not streaming_active:
            box.label(text=f"Detected: {count} sensor(s)", icon='VIEWZOOM')
        if not slots:
            box.label(text="No sensors yet, waiting for the board", icon='INFO')
        for index, slot in enumerate(slots):
            row = box.row(align=True)
            row.label(text=f"S{index + 1}")
            if armature is not None:
                row.prop_search(slot, "bone_name", armature.pose, "bones", text="")
            else:
                row.label(text="No armature", icon='ERROR')
            op = row.operator("object.mpu_cycle_axes", text="Axes", icon='FILE_REFRESH')
            op.index = index
            row = box.row(align=True)
            row.prop(slot, "smoothing_factor", text="Smooth", slider=True)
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

        box = layout.box()
        box.label(text="Diagnostics", icon='CONSOLE')
        box.operator("object.mpu_copy_diagnostics", text="Copy Diagnostics", icon='DUPLICATE')

classes = [
    BB_SensorSlot,
    MPU_OT_SetPort,
    MPU_OT_StartStream,
    MPU_OT_StopStream,
    MPU_OT_RecordStream,
    MPU_OT_CycleAxes,
    MPU_OT_ZeroNow,
    MPU_OT_CopyDiagnostics,
    MPU_PT_Panel,
]

def repair_scene_axes():
    """Repair every saved sensor row in the file."""
    for scene in bpy.data.scenes:
        slots = getattr(scene, "bb_sensors", None)
        if slots is None:
            continue
        for slot in slots:
            repair_axes(slot)

def _repair_axes_timer():
    repair_scene_axes()
    return None

def _schedule_axis_repair():
    """Queue the repair for after Blender hands bpy.data back.

    bpy.data is a _RestrictData object while an add-on registers, and a file
    load can run the handler before the data is readable, so never touch
    scenes from register() or load_post directly.
    """
    if not bpy.app.timers.is_registered(_repair_axes_timer):
        bpy.app.timers.register(_repair_axes_timer, first_interval=0.1, persistent=True)

@bpy.app.handlers.persistent
def _on_load_post(*args):
    _schedule_axis_repair()

def register():
    # These live on the scene, so the port and the options are saved in the
    # .blend and come back when the file is opened
    bpy.types.Scene.bb_start_delay = bpy.props.IntProperty(
        name="Pose Capture Delay",
        description="Seconds to wait after Start Stream before the start pose is captured",
        default=DEFAULT_START_DELAY,
        min=0,
        max=60,
    )
    bpy.types.Scene.bb_keep_pose = bpy.props.BoolProperty(
        name="Keep Final Pose",
        description="Start from the final pose the bones hold instead of snapping them back to rest",
        default=DEFAULT_KEEP_POSE,
    )
    bpy.types.Scene.bb_auto_zero = bpy.props.BoolProperty(
        name="Auto Re-Zero When Still",
        description="After the sensors hold still, make the current pose the new zero so yaw drift does not build up",
        default=DEFAULT_AUTO_ZERO,
    )
    # A string, not a dynamic enum: the port list changes when a board is
    # unplugged, and a stored enum index would point at another port
    bpy.types.Scene.mpu_com_port = bpy.props.StringProperty(
        name="Port",
        description="Serial port to stream from; leave it empty to let the add-on find the board",
        default="",
    )
    for cls in classes:
        bpy.utils.register_class(cls)

    bpy.types.Scene.bb_sensors = bpy.props.CollectionProperty(type=BB_SensorSlot)

    # Saved rows may predate the swap behavior and hold duplicate angles
    _schedule_axis_repair()
    if _on_load_post not in bpy.app.handlers.load_post:
        bpy.app.handlers.load_post.append(_on_load_post)

    # Start looking for the board as soon as the add-on is enabled
    start_auto_detect()

def unregister():
    global streaming_active, ser_connection
    try:
        bpy.app.handlers.load_post.remove(_on_load_post)
    except ValueError:
        pass
    if bpy.app.timers.is_registered(_repair_axes_timer):
        bpy.app.timers.unregister(_repair_axes_timer)
    stop_auto_detect()
    stop_recording()
    streaming_active = False
    try:
        if ser_connection is not None and hasattr(ser_connection, 'is_open') and ser_connection.is_open:
            ser_connection.close()
    except Exception:
        pass
    del bpy.types.Scene.bb_sensors
    for cls in reversed(classes):
        bpy.utils.unregister_class(cls)
    del bpy.types.Scene.bb_start_delay
    del bpy.types.Scene.bb_keep_pose
    del bpy.types.Scene.bb_auto_zero
    del bpy.types.Scene.mpu_com_port

if __name__ == "__main__":
    register()
