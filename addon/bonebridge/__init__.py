bl_info = {
    "name": "BoneBridge Add-on",
    "author": "BoneBridge contributors",
    "version": (1, 12, 0),
    "blender": (4, 0, 0),
    "location": "View3D > Sidebar > BoneBridge Add-on",
    "description": "Drives pose bone rotation from up to 2 IMU sensors streamed over serial",
    "category": "Animation",
}

import bpy
import math
import os
import subprocess
import sys
import time

# The manifest lists the bundled pyserial wheel, so Blender extracts it into
# the extension's site-packages and a plain import finds it.
try:
    import serial
    import serial.tools.list_ports
except ImportError:
    serial = None

MISSING_SERIAL = (
    "pyserial could not be loaded from the bundled wheel. Reinstall the full "
    "bonebridge.zip, or run pip install pyserial in Blender's Python."
)

# The serial reader runs in its own Python process, so Blender never blocks
# on a port and no thread runs inside Blender
stream_proc = None
stream_buf = b""
stream_open = False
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

# A line carries four floats per sensor. The Free edition stops at two.
MAX_SENSORS = 2

# A stream that goes silent this long is checked for a port that has gone
DISCONNECT_GRACE = 2.0
PORT_CHECK_INTERVAL = 1.0

auto_watch_active = False
auto_next_poll = 0.0
probe_jobs = []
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
preview_proc = None
preview_buf = b""
# Bumped when a read of the picked port finishes, so the timer puts
# the row count in step with that port
preview_result = 0
preview_applied = 0

# Stream start: every stream captures one orientation per sensor after
# the capture delay. The Free edition starts each stream from the rest pose.
sample_count = 0
# Stream health, shown in the panel while a stream runs
last_sample_time = 0.0
stream_rate = 0.0
stream_bad_lines = 0

reference_data = None
reference_due = 0.0
capture_reference = False
DEFAULT_START_DELAY = 0

# Recording: while a stream runs, every new timeline frame gets a key on
# every driven bone, paced to the scene frame rate. The take is held in
# memory and written when recording stops, so it never pulls the live pose
# back while the take runs. A take stops by itself after this many seconds.
RECORD_MAX_SECONDS = 30.0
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

def _python_executable():
    """Python interpreter for the serial helper process.

    Blender bundles Python. On some builds sys.executable is the Blender
    binary, so fall back to the bundled interpreter next to it.
    """
    exe = sys.executable
    if exe and os.path.basename(exe).lower().startswith("python"):
        return exe
    candidates = []
    prefix = sys.prefix
    if prefix:
        bin_dir = os.path.join(prefix, "bin")
        candidates.append(os.path.join(bin_dir, "python.exe"))
        candidates.append(os.path.join(bin_dir, "python3"))
        candidates.append(os.path.join(bin_dir, "python3.%d" % bpy.app.version[1]))
    try:
        base = bpy.utils.resource_path('LOCAL')
    except Exception:
        base = ""
    if base:
        bin_dir = os.path.join(base, "python", "bin")
        candidates.append(os.path.join(bin_dir, "python.exe"))
        candidates.append(os.path.join(bin_dir, "python3"))
        candidates.append(os.path.join(bin_dir, "python3.%d" % bpy.app.version[1]))
    for path in candidates:
        if os.path.isfile(path):
            return path
    return ""


def _pyserial_dir():
    """Folder that holds the pyserial package, so the helper can import it."""
    path = getattr(serial, "__file__", "") if serial is not None else ""
    if not path:
        return ""
    return os.path.dirname(os.path.dirname(os.path.abspath(path)))


def _spawn_helper(args):
    """Start the serial helper process and return it, or None."""
    python = _python_executable()
    helper = os.path.join(os.path.dirname(os.path.abspath(__file__)), "bb_serial_helper.py")
    if not python or not os.path.isfile(helper):
        return None
    command = [python]
    command.extend(getattr(bpy.app, "python_args", ()))
    command.extend([helper, "--pyserial", _pyserial_dir()])
    command.extend(args)
    options = {}
    if os.name == "nt":
        # Keep the helper's console window hidden
        options["creationflags"] = 0x08000000
    try:
        return subprocess.Popen(
            command,
            stdin=subprocess.DEVNULL,
            stdout=subprocess.PIPE,
            stderr=subprocess.DEVNULL,
            bufsize=0,
            **options,
        )
    except Exception as e:
        print(f"BoneBridge: the serial helper did not start: {e}")
        return None


def _read_pipe(proc):
    """Bytes waiting on a child process stdout, or b"" when none are ready.

    The read never blocks, so it is safe to call from a Blender timer.
    """
    if proc is None or proc.stdout is None:
        return b""
    try:
        fileno = proc.stdout.fileno()
    except Exception:
        return b""
    try:
        if os.name == "nt":
            import ctypes
            import msvcrt
            from ctypes import wintypes
            available = wintypes.DWORD(0)
            handle = msvcrt.get_osfhandle(fileno)
            ok = ctypes.windll.kernel32.PeekNamedPipe(
                handle, None, 0, None, ctypes.byref(available), None
            )
            if not ok or available.value == 0:
                return b""
            return os.read(fileno, available.value)
        import select
        ready, _, _ = select.select([fileno], [], [], 0)
        if not ready:
            return b""
        return os.read(fileno, 65536)
    except Exception:
        return b""


def _stop_process(proc, wait=1.0):
    """End a helper process and close its pipe."""
    if proc is None:
        return
    try:
        if proc.poll() is None:
            proc.terminate()
            try:
                proc.wait(timeout=wait)
            except Exception:
                proc.kill()
                try:
                    proc.wait(timeout=wait)
                except Exception:
                    pass
    except Exception:
        pass
    try:
        if proc.stdout is not None:
            proc.stdout.close()
    except Exception:
        pass


def _close_probe_job(job):
    """Free one finished probe job."""
    job["done"] = True
    _stop_process(job["proc"])


def _stop_probe_jobs():
    """End every running probe and forget them."""
    global probe_jobs
    for job in probe_jobs:
        if not job["done"]:
            _stop_process(job["proc"])
    probe_jobs = []


def _start_probe_job(device):
    """Start one short probe process for a port."""
    proc = _spawn_helper(["probe", device, str(BAUD_RATE)])
    if proc is None:
        return False
    probe_jobs.append({
        "proc": proc,
        "device": device,
        "buf": b"",
        "good": 0,
        "sensors": 0,
        "done": False,
    })
    return True


def _read_probe_job(job):
    """Read one probe job without blocking. Returns True when it is done."""
    if job["done"]:
        return True
    proc = job["proc"]
    data = _read_pipe(proc)
    if data:
        job["buf"] += data
    if proc.poll() is None:
        return False
    data = _read_pipe(proc)
    if data:
        job["buf"] += data
    job["done"] = True
    for raw in job["buf"].split(b"\n"):
        line = raw.decode("utf-8", errors="ignore").strip()
        if line.startswith("RESULT "):
            parts = line.split()
            if len(parts) >= 4:
                try:
                    job["good"] = int(parts[1])
                    job["sensors"] = int(parts[2])
                except ValueError:
                    pass
    return True


def _poll_probe_jobs(devices):
    """Start probes for new ports, collect the results and pick a port."""
    global probe_jobs, auto_tries, auto_last_seen, auto_pending
    global detected_port, detected_sensors

    for job in probe_jobs:
        _read_probe_job(job)

    known = {job["device"] for job in probe_jobs}
    fresh = [
        device for device in devices
        if auto_tries.get(device, 0) < AUTO_PORT_TRIES and device not in known
    ]
    for device in fresh:
        if not _start_probe_job(device):
            auto_tries[device] = auto_tries.get(device, 0) + 1

    enough = any(job["done"] and job["good"] >= AUTO_ENOUGH_LINES for job in probe_jobs)
    all_done = bool(probe_jobs) and all(job["done"] for job in probe_jobs)
    if not probe_jobs or not (enough or all_done):
        return

    results = {}
    for job in probe_jobs:
        results[job["device"]] = (job["good"], job["sensors"])
        _close_probe_job(job)
    probe_jobs = []

    best_device, best_count, best_sensors = "", 0, 0
    for device in sorted(results):
        count, sensors = results[device]
        if count >= AUTO_MIN_LINES:
            remember_sensors(device, sensors)
        if count > best_count:
            best_device, best_count, best_sensors = device, count, sensors
    if best_count >= AUTO_MIN_LINES:
        detected_port, detected_sensors = best_device, best_sensors
        auto_last_seen = time.monotonic()
        auto_pending = True
    else:
        for device in results:
            auto_tries[device] = auto_tries.get(device, 0) + 1


def _auto_detect_step():
    """One non-blocking step of the port watcher, called from a timer.

    Each port is probed in its own short helper process, so ports never block
    Blender. A port that sends no samples is dropped after AUTO_PORT_TRIES
    looks. A port that leaves the list is tested fresh when it comes back.
    The idle clock restarts whenever the board is still plugged in or while a
    stream runs, so the watcher stops only after AUTO_IDLE_TIMEOUT seconds
    with no board seen.
    """
    global auto_watch_active, auto_last_seen, auto_pending, auto_gone
    global auto_ports, auto_tries, auto_next_poll
    global detected_port, detected_sensors

    if not auto_watch_active or serial is None:
        return

    now = time.monotonic()
    if now < auto_next_poll:
        return
    auto_next_poll = now + (AUTO_WATCH_INTERVAL if detected_port else AUTO_POLL_INTERVAL)

    devices = list_serial_devices()
    gone = [device for device in auto_ports if device not in devices]
    if gone:
        auto_gone = gone
        auto_pending = True
    auto_ports = devices

    # A port that left the bus gets a fresh start when it returns
    for device in list(auto_tries):
        if device not in devices:
            del auto_tries[device]

    if detected_port:
        if detected_port in devices:
            auto_last_seen = now
        else:
            # Its port is gone, so the timer can clear it and its rows
            detected_port, detected_sensors = "", 0
            auto_pending = True

    if streaming_active:
        # The stream owns the port, so the board is plainly still there
        auto_last_seen = now
        _stop_probe_jobs()
        return

    if not detected_port:
        _poll_probe_jobs(devices)

    if now - auto_last_seen >= AUTO_IDLE_TIMEOUT:
        auto_watch_active = False
        _stop_probe_jobs()


def _stop_preview_process():
    """End the peek at a picked port and wait until the port is closed."""
    global preview_proc, preview_buf
    proc = preview_proc
    preview_proc = None
    preview_buf = b""
    _stop_process(proc, wait=1.0)


def cancel_port_preview():
    """Stop the one-time look at a picked port and free the port."""
    global preview_pending
    preview_pending = False
    _stop_preview_process()


def stop_port_preview(device):
    """End a look at this port and wait until the port is closed."""
    if preview_port != device or preview_proc is None:
        return
    cancel_port_preview()


def preview_port_once(device):
    """Read a picked port once and publish its sensor count."""
    global preview_port, preview_sensors, preview_pending, preview_proc, preview_buf

    cancel_port_preview()
    preview_port = device
    preview_sensors = known_sensor_count(device)
    preview_pending = True
    preview_buf = b""
    # The timer adds the rows on the main thread, so Blender data is never
    # touched from the helper process
    _ensure_auto_timer()
    preview_proc = _spawn_helper(["preview", device, str(BAUD_RATE)])
    if preview_proc is None:
        preview_pending = False


def _poll_preview():
    """Publish the sensor count when the peek at the picked port finishes."""
    global preview_proc, preview_buf, preview_sensors, preview_pending, preview_result
    proc = preview_proc
    if proc is None:
        return
    data = _read_pipe(proc)
    if data:
        preview_buf += data
    if proc.poll() is None:
        return
    data = _read_pipe(proc)
    if data:
        preview_buf += data
    preview_proc = None
    try:
        if proc.stdout is not None:
            proc.stdout.close()
    except Exception:
        pass
    good, sensors, sent = 0, 0, False
    for raw in preview_buf.split(b"\n"):
        line = raw.decode("utf-8", errors="ignore").strip()
        if line.startswith("RESULT "):
            parts = line.split()
            if len(parts) >= 4:
                try:
                    good = int(parts[1])
                    sensors = int(parts[2])
                    sent = parts[3] == "1"
                except ValueError:
                    pass
    preview_buf = b""
    device = preview_port
    count = known_sensor_count(device)
    if good >= AUTO_MIN_LINES and sensors:
        count = sensors
        remember_sensors(device, sensors)
    elif sent:
        count = 0
        port_sensors.pop(device, None)
    preview_sensors = count
    preview_pending = False
    preview_result += 1


def _auto_apply_timer():
    """Main-thread timer for the port watcher and the picked-port preview.

    It steps the watcher, reads helper output, adopts the port the watcher
    found, forgets a port whose board has gone and drops the sensor rows that
    board left behind. All of it runs without blocking.
    """
    global auto_pending, auto_gone, detected_port, detected_sensors, latest_samples
    global preview_sensors, preview_pending, preview_result, preview_applied

    _auto_detect_step()
    _poll_preview()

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
    global auto_watch_active, auto_last_seen, auto_pending, auto_gone, auto_next_poll

    if serial is None:
        return False

    # A manual start tests every port again, even one that was dropped
    auto_tries.clear()
    if auto_watch_active:
        _ensure_auto_timer()
        return True

    auto_watch_active = True
    auto_pending = False
    auto_gone = []
    auto_next_poll = 0.0
    auto_last_seen = time.monotonic()
    _ensure_auto_timer()
    return True


def stop_auto_detect():
    """Stop the watcher, for example when the add-on is disabled."""
    global auto_watch_active, auto_pending
    auto_watch_active = False
    auto_pending = False
    _stop_probe_jobs()
    try:
        if bpy.app.timers.is_registered(_auto_apply_timer):
            bpy.app.timers.unregister(_auto_apply_timer)
    except Exception:
        pass


def tag_view3d_redraw(context):
    for window in context.window_manager.windows:
        for area in window.screen.areas:
            if area.type == 'VIEW_3D':
                # Tag the whole area so the sidebar panel redraws too
                area.tag_redraw()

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

def bone_quaternion(sample, slot, reference=None):
    """The quaternion one bone takes from one sensor reading.

    With a reference, the sample is turned into the movement since that
    reference in the sensor's own frame.
    """
    q = quat_normalize(sample)
    if q is None:
        return None
    if reference is not None:
        ref = quat_normalize(reference)
        if ref is not None:
            q = quat_multiply(quat_conjugate(ref), q)
    return quat_normalize(axis_remap(q, slot))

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

def _stream_line(line):
    """Apply one protocol line from the serial helper process."""
    global stream_open, streaming_active, stream_lost
    global latest_samples, last_sample_time, sample_count, stream_bad_lines
    if not line:
        return
    if line == "OPEN":
        stream_open = True
        return
    if line.startswith("ERR "):
        print(f"Serial error: {line[4:]}")
        streaming_active = False
        # A user stop closes the port too, so only a connection that was open
        # counts as the board dropping off
        stream_lost = stream_lost or stream_open
        return
    if line.startswith("DATA "):
        values = parse_line(line[5:].strip())
        if values is None:
            stream_bad_lines += 1
            return
        latest_samples = split_samples(values)
        last_sample_time = time.monotonic()
        sample_count += 1


def _poll_stream_process():
    """Read the stream helper process without blocking, for the modal timer."""
    global stream_proc, stream_buf, streaming_active, stream_lost, stream_open
    proc = stream_proc
    if proc is None:
        return
    data = _read_pipe(proc)
    if data:
        stream_buf += data
    if proc.poll() is not None:
        data = _read_pipe(proc)
        if data:
            stream_buf += data
    lines = stream_buf.split(b"\n")
    stream_buf = lines.pop()
    for raw in lines:
        _stream_line(raw.decode("utf-8", errors="ignore").strip())
    if proc.poll() is not None:
        stream_proc = None
        try:
            if proc.stdout is not None:
                proc.stdout.close()
        except Exception:
            pass
        if streaming_active:
            streaming_active = False
            stream_lost = stream_lost or stream_open
        stream_open = False


def _start_stream_process(port):
    """Start the helper process that reads one port."""
    global stream_proc, stream_buf, stream_open, streaming_active
    _stop_stream_process()
    stream_buf = b""
    stream_open = False
    stream_proc = _spawn_helper(["stream", port, str(BAUD_RATE)])
    if stream_proc is None:
        print("BoneBridge: the serial helper did not start, so the stream cannot start")
        streaming_active = False
        return False
    return True


def _stop_stream_process():
    """End the helper process and release the port."""
    global stream_proc, stream_buf, stream_open
    proc = stream_proc
    stream_proc = None
    stream_buf = b""
    stream_open = False
    _stop_process(proc, wait=1.5)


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
    _health_time = 0.0
    _health_samples = 0
    _pose_paused = False

    def _open_port(self, context, port):
        global streaming_active, stream_lost, latest_samples
        global smoothed_data, reference_data, capture_reference, reference_due
        global stream_rate, stream_bad_lines, last_sample_time

        _stop_stream_process()
        latest_samples = []
        stream_lost = False
        streaming_active = True
        stream_rate = 0.0
        stream_bad_lines = 0
        last_sample_time = 0.0
        self._port = port
        self._last_rx = time.monotonic()
        self._next_port_check = 0.0
        self._seen_samples = sample_count
        self._health_time = time.monotonic()
        self._health_samples = sample_count
        _start_stream_process(port)

        stop_recording(context)
        smoothed_data = []
        reference_data = None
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
        global streaming_active, stream_lost
        streaming_active = False
        stream_lost = True
        _stop_stream_process()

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
        global recording_active, record_keys, record_last_frame
        global record_start_time, record_start_frame, record_take
        global stream_rate

        if event.type != 'TIMER':
            return {'PASS_THROUGH'}

        _poll_stream_process()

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

            target = bone_quaternion(samples[index], slot, reference)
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

        if recording_active:
            fps = getattr(scene.render, "fps", 24)
            fps_base = getattr(scene.render, "fps_base", 1.0)
            elapsed = now - record_start_time
            reached_limit = elapsed >= RECORD_MAX_SECONDS
            if reached_limit:
                # A take ends by itself at the 30 second limit
                elapsed = RECORD_MAX_SECONDS
            frame = record_frame(
                record_start_frame,
                elapsed,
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
            if reached_limit:
                stop_recording(context)
                self.report({'INFO'}, "Recording stopped at the 30 second limit.")

        tag_view3d_redraw(context)
        return {'PASS_THROUGH'}

    def cancel(self, context):
        global streaming_active
        stop_recording(context)
        streaming_active = False
        _stop_stream_process()
        self._remove_timer(context)


class MPU_OT_StopStream(bpy.types.Operator):
    bl_idname = "object.mpu_stop_stream"
    bl_label = "Stop BoneBridge Stream"

    def execute(self, context):
        global streaming_active
        stop_recording(context)
        streaming_active = False
        _stop_stream_process()
        self.report({'INFO'}, "BoneBridge stream stopped.")
        return {'FINISHED'}

class MPU_OT_RecordStream(bpy.types.Operator):
    bl_idname = "object.mpu_record_stream"
    bl_label = "Record BoneBridge Stream"
    bl_description = (
        "Key every driven bone on each new frame until recording is stopped "
        "or 30 seconds is reached; the stream must be running"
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


class MPU_PT_Panel(bpy.types.Panel):
    bl_label = "BoneBridge Add-on (free version)"
    bl_idname = "VIEW3D_PT_mpu_linker"
    bl_space_type = 'VIEW_3D'
    bl_region_type = 'UI'
    bl_category = "BoneBridge Add-on"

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
                left = RECORD_MAX_SECONDS - (time.monotonic() - record_start_time)
                row.label(
                    text=f"{max(0, int(math.ceil(left)))} s left",
                    icon='KEYFRAME',
                )
            else:
                row.operator("object.mpu_record_stream", icon='REC', text="Record")
            if capture_reference:
                remaining = max(0, int(math.ceil(reference_due - time.monotonic())))
                layout.label(text=f"Hold the pose, capture in {remaining} s", icon='SORTTIME')
        else:
            row = layout.row(align=True)
            row.label(text="Port")
            row.operator_menu_enum(
                "object.mpu_set_port", "port",
                text=port or "No port selected",
            )
            if preview_pending and preview_port == port:
                layout.label(text="Reading the port for sensors", icon='SORTTIME')

            row = layout.row(align=True)
            row.prop(scene, "bb_start_delay", text="Capture Delay (s)")

            if port and port != "NONE":
                layout.operator("object.mpu_start_stream", icon='PLAY', text="Start Stream")
            else:
                layout.operator("object.mpu_start_stream", icon='PLAY', text="Start Stream (Auto Port)")
            layout.label(text="Status: Ready", icon='INFO')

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

classes = [
    BB_SensorSlot,
    MPU_OT_SetPort,
    MPU_OT_StartStream,
    MPU_OT_StopStream,
    MPU_OT_RecordStream,
    MPU_OT_CycleAxes,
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
    global streaming_active
    try:
        bpy.app.handlers.load_post.remove(_on_load_post)
    except ValueError:
        pass
    if bpy.app.timers.is_registered(_repair_axes_timer):
        bpy.app.timers.unregister(_repair_axes_timer)
    stop_auto_detect()
    stop_recording()
    streaming_active = False
    _stop_stream_process()
    cancel_port_preview()
    del bpy.types.Scene.bb_sensors
    for cls in reversed(classes):
        bpy.utils.unregister_class(cls)
    del bpy.types.Scene.bb_start_delay
    del bpy.types.Scene.mpu_com_port

if __name__ == "__main__":
    register()
