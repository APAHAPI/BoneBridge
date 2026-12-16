# BoneBridge Free: Project Overview

BoneBridge Free is a Blender 4.x add-on that drives pose bones from up to 2 BNO085 IMU sensors over a serial port. A small ESP32-S3 firmware reads the sensors and prints one unit quaternion per sensor per sample as `w,x,y,z`. The add-on reads that line, applies per-sensor smoothing and axis mapping, and writes the rotation to the chosen pose bones in real time. It can also record the live motion as keyframes on the armature.

The repo is `APAHAPI/BoneBridge` on GitHub, MIT licensed, branch `main`. The last single-edition release is commit `4a5154f Buffer takes during recording and pause live pose on playback` (1.10.2). The current version is 1.11.0, BoneBridge Free. The Premium edition moved to a separate local repo at `C:\Users\Apahapi\Desktop\Source codes\BoneBridge - Premium`. This repo now holds only the Free edition. The user plans to close the public repo and has stopped pushes to it; do not push unless the user asks.

## Scope

BoneBridge is strictly for 3D rotation. It writes bone rotation quaternions only. It never writes bone location, so it has no translation and no acceleration output.

The only supported setup is a BNO085 on an ESP32-S3, over I2C or SPI. There are no plans to support other sensors or boards. The two sketches in `firmware/` are examples to adapt, not a supported hardware list.

The serial line is the real contract. Any microcontroller or program that prints the same line can drive bones. The add-on only knows the serial format.

The project needs only one serial port. Free accepts up to 2 sensors on that one line. The current firmware sketches send one sensor each.

Free is a standalone Blender add-on with its own ID (`bone_bridge_free`), name (`BoneBridge Free`), folder `addon/bone_bridge_free/`, zip `addon/bone_bridge_free.zip`, and panel title **BoneBridge Free**. Free keeps Capture Delay, Zero Now, recording, axis mapping, smoothing, port detection, and diagnostics. It has no Keep Final Pose and no Auto Re-Zero When Still. It does not register `bb_keep_pose` or `bb_auto_zero`, and every stream starts from the rest pose.

## The serial contract

- Speed: 115200 baud. On the ESP32-S3 native USB port this speed is ignored, but the sketches and the add-on still use it. Behind a USB to serial chip the speed must match.
- One line per sample, plain text, no labels, headers, or debug text on data lines.
- Each sensor is four comma-separated floats: `w,x,y,z`, a unit quaternion with `w` first.
- Several sensors are placed back to back on the same line: `w1,x1,y1,z1,w2,x2,y2,z2`.
- Sensor order is fixed. Sensor 1 is the first quaternion, sensor 2 is the second.
- The add-on counts sensors by dividing the number of values on a line by four. A line with a count that is not a multiple of four is dropped, not guessed at. Lines with non-numeric text, non-finite values, or more than 8 values (2 sensors) are also dropped.
- Free rejects a line with more than two quaternions. It does not cut the line down to two sensors.
- Startup banners such as "BNO085 found successfully via I2C!" are harmless because they fail the parse and are skipped.

Limits: a single sensor at 115200 baud was observed at about 62 lines per second. The Free limit is two sensors, or eight values per line.

## Repository contents

```text
README.md                                     User guide: setup, usage, troubleshooting, roadmap
LICENSE                                       MIT license
BoneBridge.md                                 This project overview
addon/bone_bridge_free/__init__.py            Free add-on source, about 1892 lines
addon/bone_bridge_free/blender_manifest.toml  Free manifest, id bone_bridge_free
addon/bone_bridge_free/wheels/                Bundled pyserial 3.5 wheel and a README
addon/bone_bridge_free.zip                    Installable Free zip built from that folder
firmware/I2C/esp32s3_bno085_I2C/              I2C Arduino sketch (.ino) and an older copy (.txt)
firmware/SPI/esp32s3_bno085_SPI/              SPI Arduino sketch (.ino) and an older copy (.txt)
tests/test_recording.py                       Recording tests, 15 cases
tests/test_axis_mapping.py                    Axis mapping tests, 2 cases
tests/test_port_detection.py                  Port detection tests, 8 cases
tests/test_free_edition.py                    Free edition tests, 5 cases
```

There is no build script in the repository. The Free zip is built by hand from its source folder. The Premium source, Premium zip, the 1.10.2 backup, and the auto re-zero tests moved to the separate Premium repo and are not part of this repo.

## Firmware

Both sketches target ESP32-S3, use the Adafruit BNO08x library, ask for the game rotation vector at 50 Hz (report interval 20000 microseconds), normalize the quaternion, and print five decimals per value at 115200 baud. The game rotation vector fuses the accelerometer and gyroscope only. It does not use the magnetometer, so magnets and steel do not disturb the quaternion. Before streaming, the sensor must stay still for a few seconds after power on while the gyroscope calibrates. In the Arduino IDE the board setting **USB CDC On Boot** must be enabled, or `Serial` never reaches the S3 native USB port.

### I2C sketch

- Stemma QT wiring: red 3.3V to 3V3 (never 5V), black GND, blue SDA to GPIO 8, yellow SCL to GPIO 9.
- Uses `Wire.begin(8, 9)` and `bno08x.begin_I2C()`. The default BNO085 I2C address is 0x4A; the PS0 and PS1 pins can change it to 0x4B.
- Prints `Initializing BNO085 over I2C...`, then `BNO085 found successfully via I2C!`, then one line per sample.
- The report runs at 50 Hz and `loop()` polls every 1 ms so no report is missed. The latest normalized quaternion is printed whenever a report arrives.

### SPI sketch

- Wiring: CS GPIO 10, INT GPIO 9, RST GPIO 8, plus 3V3, GND, SCK, MOSI, MISO on the board's default SPI pins.
- PS0 and PS1 must be tied HIGH to select SPI protocol.
- Uses `bno.begin_SPI(BNO_CS, BNO_INT)`. The sketch keeps the last quaternion in four globals and prints it every loop with `delay(20)`, so it always prints 50 lines per second, even between sensor reports.
- Built with `#define BNO_CS 10`, `#define BNO_INT 9`, `#define BNO_RST 8`.

### Mounting and magnets

Because the sketch uses the game rotation vector, magnets and ferromagnetic metal do not change the quaternion at all. Three sensors can sit 30 mm from the ESP32-S3 steel shield can with no effect. Metal only matters if the sketch is changed to `SH2_ROTATION_VECTOR`, which uses the magnetometer for absolute yaw. The README lists safe distances for that case: small neodymium magnets and motors 30 cm, steel plate or tool 20 cm, steel screw or zipper 3 cm to 5 cm, a steel shield can 10 mm to 30 mm. Only ferromagnetic metals matter: iron, steel, nickel, cobalt, and 400-series stainless. Aluminium, brass, copper, titanium, plastic, and carbon fibre do not affect a steady magnetic field.

## Blender add-on

### Installation

- Blender 4.2 or later. The add-on is a Blender 4.2+ extension with `schema_version = "1.0.0"`, id `bone_bridge_free`, and name `BoneBridge Free`. The `bl_info` block reports version (1, 11, 0) and Blender (4, 0, 0).
- Install from disk with `addon/bone_bridge_free.zip`, then enable **BoneBridge Free**. The panel appears in the 3D Viewport sidebar (`N`) under the **BoneBridge** tab, and the panel title is **BoneBridge Free**.
- The manifest declares `pyserial` as a bundled wheel (`wheels/pyserial-3.5-py2.py3-none-any.whl`). Blender installs it into the extension's own site-packages. If that does not happen, for example with a legacy add-on install or a copy run from the source folder, the add-on loads the wheel straight from its `wheels` folder by adding the wheel path to `sys.path`.
- If pyserial still cannot load, the panel shows "pyserial is missing" and "Reinstall the full zip". The README also has a manual recovery snippet that installs pyserial into Blender's own user scripts modules folder with Blender's Python.
- The zip has five flat members, sorted: `__init__.py`, `blender_manifest.toml`, `wheels/`, `wheels/README.txt`, `wheels/pyserial-3.5-py2.py3-none-any.whl`. The zip must stay byte-identical to its source folder. At version 1.11.0 the Free zip is 107,134 bytes.

### Panel layout

The panel is a single column with several boxes:

- When not streaming: a **Port** menu, a status line, **Capture Delay (s)**, and **Start Stream** (or **Start Stream (Auto Port)** when no port is selected). The status line reports whether the add-on is reading a picked port, watching the ports, has found a board, or has paused auto detect. Free has no Keep Final Pose or Auto Re-Zero checkboxes.
- When streaming: **Stop Stream**, **Record** (or **Stop Recording** with a key count), a capture countdown or "Start pose captured, movement is live", status "Streaming Active...", sensors on the line, the port, a health line with lines per second and seconds since the last sample, a skipped-lines count when non-zero, and **Zero Now**.
- A **Serial** box shows two read-only lines: "Baud 115200, fixed in the sketch" and "I2C address 0x4A or 0x4B, set by PS0". The add-on does not open the port with any other speed and never edits the address. It states both are read-only in the panel.
- A **Sensor Bones** box shows one row per sensor, up to 2 rows. Each row has the sensor number (S1, S2), a bone search field against the active armature's pose bones, an **Axes** refresh button, a **Smooth** slider, and three lines of **Roll**, **Pitch**, **Yaw** pickers each with a **+/-** sign button. With no armature selected the box says "Select an armature to pick bones". A detected count is shown when known.
- A **Diagnostics** box with **Copy Diagnostics**.

The port menu lists "No port selected" plus every serial port the system reports, with its device name and description.

### Scene settings stored in the .blend

- `bb_start_delay` (Pose Capture Delay): integer seconds, 0 to 60, default 0.
- `mpu_com_port`: string, default empty. It is a string, not an enum, because the port list changes when a device is unplugged and a stored enum index would point at another port.
- `bb_sensors`: a collection of sensor rows (`BB_SensorSlot`). Each row holds `bone_name` (string), `smoothing_factor` (float 0.01 to 1.0, default 0.75), three axis pickers `map_roll`, `map_pitch`, `map_yaw` (each one of Roll, Pitch, Yaw as strings `0`, `1`, `2`), and three signs `sign_roll`, `sign_pitch`, `sign_yaw` (`+1` or `-1`).

Free does not register `bb_keep_pose` or `bb_auto_zero`. The port and options are saved per .blend file and come back when the file is opened. Rows survive an unplug so bone picks and axis settings are still there when the board returns. Rows are created and sized from the data, with no Add Sensor or Remove button. Picking a port shows the count that port last sent immediately, then reads the port once and sets the rows to the number of quaternions on its line, capped at 2. A port that sends no quaternion line shows zero rows. Picking another port builds that port's rows instead.

### Reading the serial line

- A background daemon thread (`serial_worker`) opens the port at 115200 and blocks on `readline()`. It parses each line, stores the newest sample list in `latest_samples`, and updates `sample_count` and `last_sample_time`. Blender never blocks on the port; only the newest line is kept.
- `parse_line` rejects lines that are short, not a multiple of four floats, longer than `MAX_SENSORS * 4` floats (8 in Free), non-numeric, or non-finite. `split_samples` cuts the flat list into `(w, x, y, z)` tuples.
- `MAX_SENSORS` is 2 in Free. It caps `parse_line`, row sizing, and the stored sensor count for a port.
- `MAX_QUAT = 1.05`: a probe accepts a sample only when every value is at or below this.
- Bad lines are counted in `stream_bad_lines` and shown in the panel when non-zero.

### Port detection

Automatic port detection runs in the background for the whole session, started when the add-on registers and again when Start Stream finds no usable port.

- Every port is tested once when it appears. Probing all ports runs in parallel, one thread per port.
- A port that sends no bytes is dropped after 0.6 seconds (`AUTO_EMPTY_TIMEOUT`). A port that sends bytes but no valid sample line is dropped after 2 seconds (`AUTO_READ_TIMEOUT`). Two valid lines are the minimum to accept a port, and three end the probe at once (`AUTO_MIN_LINES = 2`, `AUTO_ENOUGH_LINES = 3`).
- A port that fails is tried at most twice (`AUTO_PORT_TRIES = 2`), then left alone until it is unplugged and plugged back in. A port that leaves the port list gets a fresh start when it returns.
- While no board is found, the port list is checked every 0.5 seconds. Once a board is found, the watcher checks for unplug once per second. The panel updates on the main thread from a timer every 0.2 seconds.
- The watcher stops after 20 minutes (`AUTO_IDLE_TIMEOUT`) with no board seen. The idle clock restarts whenever the board is plugged in or a stream runs, so a connected board keeps the watcher alive indefinitely. When the clock runs out, the panel shows "Auto detect: paused, no board for 20 min", the saved port is cleared, and Start Stream starts the watcher again.
- A port picked by hand is left alone. A saved port that is no longer in the system port list is ignored and replaced when Start Stream runs.
- A manual port pick triggers a one-time preview read (`preview_port_once`) in a worker thread. It retries a few times with 0.4 s pauses because the watcher may hold the port for a moment. Its result is applied on the main thread, never from the worker.
- When a board is unplugged, its port is cleared but its sensor rows are kept.
- The watcher publishes the port list and results through globals, so the main-thread timer never blocks on serial calls.

Probing opens the port with DTR and RTS held low, so opening does not reset the board. Opening a port can still reset an ESP32, and the board starts sending again by itself. A stream that goes silent for 2 seconds (`DISCONNECT_GRACE`) is checked against the system port list once per second; if its port is gone, the stream ends and the panel reports "Board disconnected: stream stopped." This also catches a driver that keeps a dead handle open without raising an error.

### Starting a stream

Start Stream opens the selected port, or waits in a scanning state for auto detect to find one. If no serial ports exist at all, it reports "No serial ports found. Plug the board in and try again." If no port answers, it reports "No BoneBridge board answered on any port."

On open:

- Any running recording is stopped and written.
- Smoothing state, the reference orientation, and the base pose are cleared.
- A capture reference is scheduled for `now + capture delay`. During the delay, the bones hold still and the panel counts down. When the delay ends, the newest sample list becomes `reference_data`.
- Free has no Keep Final Pose, so `base_pose` stays empty. Every stream starts from the rest pose: the captured orientation becomes zero while the bones sit at rest.
- A recording pressed during the capture delay and still holding no keys is moved to start at the captured moment.
- Stream start is reported as "BoneBridge stream started on <port>." or, with a delay, "BoneBridge stream started on <port>, capture pose in N s."

Stop Stream ends any take, closes the port, and leaves the bones where they are. Stop and start again does not need a new pose capture beyond the normal reference capture, and the next start goes back to the rest pose.

### Live pose update

The stream runs on a modal operator with a 0.02 second event timer, so the live pose updates at up to 50 Hz regardless of the scene frame rate. On each tick:

1. If the stream thread has stopped, finish, stop recording, and report a lost board if needed.
2. If no new sample has arrived for 2 seconds, check whether the port is still connected.
3. Compute the stream rate every second for the health line.
4. Remember the sensor count for the port and grow the rows if a longer line appears, capped at 2.
5. Find the driven bones: only rows with a bone name that exists in the active armature are driven. An empty row is read and ignored, so the stream never moves a bone that was not assigned.
6. If animation is playing, pause the live pose (see below).
7. Before the reference is captured, wait. After it is captured, compute each bone's target.
8. For each driven sensor, compute the target quaternion from the sample, reference, axis mapping, and base pose. Then move the displayed pose one smoothing step toward the target along the shortest arc. The bone is set to quaternion rotation mode and gets that smoothed rotation.
9. Handle Zero Now if requested.
10. If recording, append the raw (unsmoothed) target pose for every driven bone when a new timeline frame is due.
11. Tag the 3D viewports to redraw.

Smoothing uses `quat_slerp(state, target, step)` with `step = max(0.02, 1.0 - smooth)`. The **Smooth** slider is a smoothness amount: a high value moves slowly and smooth, a low value follows fast. The minimum step keeps a slow bone reaching its target eventually. Each sensor has its own state and own factor. Filter state is cleared when a stream starts. Recording keys the raw target, so smoothing adds no lag to recorded keys.

### Quaternion math

- Quaternions are `(w, x, y, z)` tuples. Helpers cover normalize, Hamilton product, conjugate, slerp, and matrix to quaternion.
- `bone_quaternion(sample, slot, reference, base)` normalizes the sample, turns it into movement since the reference with `conjugate(ref) * sample`, remaps axes, then applies `base * q`. Every result is normalized.
- `quat_slerp` takes the shortest arc by flipping the sign of one quaternion when the dot product is negative. Near-parallel quaternions (dot over 0.9995) use normalized linear blending.
- The whole rotation path is quaternion based, so pitch near 90 degrees has no gimbal lock. An older Euler sketch was replaced; the README troubleshooting table notes that a bone that flips or spins near 90 degrees of pitch is running an old Euler sketch and needs the bundled quaternion sketch with add-on 1.8.0 or later.

### Axis mapping

Sensor axes are not bone axes. Local bone axes depend on how the armature was built, so each sensor row has its own mapping.

- Roll, Pitch, and Yaw pickers choose which sensor axis (Roll, Pitch, or Yaw, stored as 0, 1, 2) feeds each bone channel. Each has a sign button (`+` or `-`).
- The three pickers form a permutation. Picking an axis that another channel already uses swaps the two channels, so a row always holds one of each.
- The signed permutation becomes a rotation. If the permutation and signs make a mirror (negative determinant), all three signs are negated. The axes are unchanged and the result is a real rotation, which keeps combined rotations in the right order.
- `axis_remap` applies the mapping to the whole quaternion as `axis * q * conjugate(axis)`, not by swapping quaternion components. A component swap would break when two rotations combine, because a quaternion component is not an independent angle.
- The **Axes** refresh button cycles through the six full mappings in `AXIS_ORDER`: (0,1,2), (1,0,2), (1,2,0), (2,1,0), (2,0,1), (0,2,1). Each click swaps two axes and never repeats an axis.
- Saved files from before the swap behavior could hold duplicate axes. `repair_axes` keeps the first occurrence of each axis and fills missing axes in channel order. It runs for every scene on add-on register and on file load, through a timer because `bpy.data` is restricted while an add-on registers.
- A mirrored mapping makes the bone turn the other way; flipping one sign turns it back into a true rotation.

### Zero Now

The game rotation vector slowly drifts in yaw. Free has no automatic re-zero. It has no still detection, no `STILL_TIME` or `STILL_RESET_ANGLE`, no `still_angle`, and no `bb_auto_zero` setting.

**Zero Now** is a Free feature. It sets a flag that the main timer handles; it re-zeros immediately using the newest samples and current bone poses, and reports an error if the stream is not running. It sets the reference to the newest samples and each base pose to the bone's current rotation, so the bones stay where they are and the accumulated yaw error is removed. For drift, the user can press **Zero Now**, or press **Stop Stream** and **Start Stream** to start again from the rest pose.

### Recording

Recording is available only while a stream runs. **Record** starts a take at the current scene frame and **Stop Recording** ends it. The stream must be running; otherwise Record reports "Start the stream before recording."

If any driven bone already has rotation keys in the active action, a confirmation dialog appears first, titled "Existing animation", telling how many bones have keys. **I know** starts the take and **Cancel** keeps the old animation.

How a take works:

- The take is buffered in memory as `record_take`, a list of `(frame, {bone_name: (w, x, y, z)})` entries. Nothing is written to the action while the take runs. This keeps the viewport showing the live motion: the old action cannot pull the bone away from the live pose, and the timeline does not move during the take.
- Keys are paced to the scene frame rate. On each timer tick, `record_frame(start, elapsed, fps, fps_base)` computes `start + round(elapsed * fps / fps_base)` (fractions such as 23.976 fps use `fps_base`). When that frame is newer than the last keyed frame, one key is buffered per driven bone with the raw sensor target (not the smoothed pose) and the in-memory key count grows.
- The frame calculation is clock based, not tick based, so a take of N seconds gets N seconds of keys regardless of the timer rate. The first tick stays on the start frame.
- **Stop Recording** (or Stop Stream, stream loss, cancel, or add-on unregister) calls `stop_recording`. The buffer is copied out and cleared, then for each bone that has keys in the take, `replace_bone_take` is called with the take's start frame and last keyed frame.
- `replace_bone_take` first deletes every key in the range from the start frame to the stop frame on that bone's four rotation curves, then inserts the new keys directly with `keyframe_points.insert(frame, value, options={'FAST'})`, sets each new point to `LINEAR` interpolation, and updates the curves. Keys before the start frame and after the stop frame stay. A short take therefore replaces only the part of the animation it covers.
- If the bone does not yet have all four rotation curves, the function falls back to one `record_bone` call per key, which creates the curves through Blender's normal keyframe insert. `record_bone` keys the raw pose, restores the displayed pose, then makes the inserted keys linear.
- A bone with no keys in the current action gets an action through Blender's normal keying, on the armature object, the same as a manual key. Keys show in the Dope Sheet and Graph Editor.
- The panel reports "Recording from frame N.", and on stop reports "Recording stopped, N keys added." or "Recording stopped, N keys added, M old keys replaced." The Record button shows the current key count.
- Keys for the four channels are in W, X, Y, Z order. The add-on works across Blender 4.x and 5.x: it reads curves from `action.fcurves` when present, then from the action slot channel bag through `bpy_extras.anim_utils.action_get_channelbag_for_slot`, then by walking action layers, strips, and channel bags.
- If playback starts during a take, the take pauses and continues when playback stops (see below).
- After stopping, press stop then scrub or play the timeline to review the keys. The timeline does not move during the take.

History note: version 1.10.1 tried writing keys live with `scene.frame_set` on each timer tick. That froze the live viewport and let the action override the live pose, so 1.10.2 replaced it with the in-memory take buffer.

### Playback pause and resume

While the timeline plays, the action owns the pose. The add-on checks `context.screen.is_animation_playing` on each timer tick. When it is true:

- The serial thread keeps reading, and the reference and base pose stay in memory.
- The timer sets a pause flag and returns without writing any bone and without adding any take key.
- The panel shows the live pose paused; the action plays alone.

When playback stops:

- The pause flag clears, smoothing state is cleared so the first live frame snaps to the new target instead of dragging from an old one, and the live pose resumes at once without a new stream or a new start pose.
- If the capture delay has not finished yet, its deadline is pushed forward by the pause time, so the delay counts only live time.
- If a take is running and already has keys, the take time base is shifted to `now - ((last_frame + 1 - start_frame) / rate)`, so the next key continues right after the last frame already written.

Playback pause is not Stop Stream. The stream stays active and the port stays open.

### Stream health and diagnostics

While streaming the panel shows the count of sensors on the current line, the port, and a health line: lines per second (computed once per second from `sample_count`), seconds since the last sample, and a check mark when the newest sample is less than 1 second old or a red warning icon when the line has gone quiet. Skipped line count appears when it is non-zero.

**Copy Diagnostics** writes a plain text report to the clipboard: edition and version, Blender version, Python version, platform, port, streaming state, recording state, sample count, lines per second, bad lines, sensors on the line, detected port and its sensor count, auto detect state, armature name, and one line per sensor row with bone, mapping, signs, and smoothing value. The first line reads "BoneBridge Free 1.11.0".

### Build compatibility

- Blender 4.2+ extension, also works as a legacy add-on (the `bl_info` block is present and modules register through `bpy.utils.register_class`).
- `bpy.data` is restricted while an add-on registers, and a file load handler can run before data is readable, so scene access from register and `load_post` is deferred through a short persistent timer.
- `_on_load_post` is registered with `bpy.app.handlers.persistent`.
- All background work uses daemon threads. All `bpy` scene access happens on the main thread in operators or timers.
- The wheel fallback in `_load_serial` adds the bundled `.whl` path to `sys.path`, invalidates import caches, and retries the import.

### Operator reference

- `object.mpu_set_port` (**Set Serial Port**): internal operator used by the port menu. Sets `scene.mpu_com_port`, sizes rows to the known count for that port, starts or cancels the one-time preview, and redraws.
- `object.mpu_start_stream` (**Start BoneBridge Stream**): modal operator. Opens the selected port or scans via auto detect, opens the serial worker, manages the 0.02 s timer, live pose, capture delay, smoothing, recording buffer, playback pause, and disconnect handling.
- `object.mpu_stop_stream` (**Stop BoneBridge Stream**): stops any take, closes the port, reports "BoneBridge stream stopped."
- `object.mpu_record_stream` (**Record BoneBridge Stream**): starts or stops a take. Shows the existing-keys confirmation dialog on invoke when needed.
- `object.mpu_cycle_axes` (**Next Axis Mapping**): applies the next full axis mapping to one sensor row.
- `object.mpu_zero_now` (**Zero Now**): requests an immediate re-zero on the next main timer tick.
- `object.mpu_copy_diagnostics` (**Copy BoneBridge Diagnostics**): copies the diagnostics report.
- `VIEW3D_PT_mpu_linker` (panel titled **BoneBridge Free**): draws the panel described above.

## Tests

The four test files run from the repository root with plain Python, with no Blender installed:

```sh
python tests/test_recording.py
python tests/test_axis_mapping.py
python tests/test_port_detection.py
python tests/test_free_edition.py
```

Current result: 15 recording tests, 2 axis-mapping tests, 8 port-detection tests, and 5 free-edition tests pass, 30 in total.

The tests stub `bpy` in `sys.modules` and load `addon/bone_bridge_free/__init__.py` with `importlib`. `tests/test_recording.py` exposes `_load_addon(package="bone_bridge_free")`, which the other test files reuse. Covered behavior includes:

- Recording: frame pacing including fractional frame rates, key insert bounds and restore of the smoothed view, linear interpolation on only the intended bone and frame, existing key detection, `animation_playing` reading the screen flag, `replace_bone_take` deleting only keys in the range and keeping keys outside, the no-curves fallback, and `stop_recording` writing the buffer and clearing state.
- Axis mapping: combined rotations matching mapped parts, and a turn using the picked axis.
- Port detection: parallel probe ending at once on a match, silent port give-up, silent port dropped after two looks, preview publishing the sensor count for two sensors, known count following the port and clamping to 2, rows following the selected port and clamping to 2, preview dropping a port with no sample line, and a new port found after a silent port.
- Free edition: two sensors allowed, three rejected, sensor count and rows capped at two, premium-only constants and `still_angle` absent, and Zero Now still works.

The auto re-zero tests and the 1.10.2 backup moved to the Premium repo. No automated test covers real Blender UI, live viewport motion, recording in Blender, or playback pause. There is no Blender on the development machine, so behavior changes were checked by the user in Blender.

## Project conventions

- Files use CRLF line endings.
- README and code avoid en and em dashes.
- `schema_version` stays `"1.0.0"` in the manifest.
- Baud 115200 and I2C address are read-only display text, not settings.
- `addon/bone_bridge_free.zip` must stay byte-identical to `addon/bone_bridge_free/`.
- This repo holds the Free edition only. Do not add Premium files, the Premium manifest, the 1.10.2 backup, or `bb_keep_pose` / `bb_auto_zero` back into it.
- Version bumps go in `bl_info["version"]` and the manifest `version`.
- The user decides when to commit and push. The public repo has stopped receiving pushes; do not rewrite pushed history.
- Zip build rules: flat sorted member names, skip `__pycache__` and `.pyc`, timestamp (2026, 1, 1, 0, 0, 0), directory attrs `(0o40755 << 16) | 0x10`, file attrs `0o644 << 16`, `ZIP_DEFLATED`, `create_system = 3`. The archive holds five members and passes `testzip()`.

## Version history

Current version 1.11.0: Free edition. The 1.11.0 split created BoneBridge Free and BoneBridge Premium, then the Premium files moved to the separate Premium repo. This repo now keeps only the Free add-on, its zip, shared firmware, and Free tests.

Recent commits on `main`, newest first:

- 1.11.0 Free-only commit: removes the old single add-on and the Premium files, adds BoneBridge Free, updates README, tests, and this overview.
- `4a5154f` Buffer takes during recording and pause live pose on playback (1.10.2).
- `15d8ee2` Hold the steel shield can 10 to 30 mm from a sensor (README magnet guidance).
- `cfc1d9a` Add project files from Freebuff.
- `38f7a0f` Add pose capture delay and port previews.
- `bbf0d6c` Improve axis mapping and serial detection.
- `fe66b9e` Add quaternion-based IMU streaming.
- `e255674` Add per-sensor controls and background detection.
- `dee1f55` Add multi-sensor bone streaming support.

README roadmap marks these Free features done: BNO085 on ESP32-S3 over I2C and SPI, background port detection with idle cutoff, rows sized from data, several sensors on several bones, per-sensor axis remapping with signs and swap pickers, the Axes cycle button, per-sensor smoothing, capture delay, recording as keyframes, Zero Now, quaternion transport, read-only serial values, stream health, linear interpolation, saved port and options, the existing-animation warning, and Copy Diagnostics. A take replaces old keys only in its frame range, and live pose pauses during playback.

## Known limits and open plans

- Firmware is single-sensor per board. Free accepts up to 2 quaternions on one line. For two sensors, each sketch would need to read its own sensor and print one quaternion per sensor on the same line in fixed order, with only one board connected over USB. Shared I2C hardware (mux, INT aggregation, WAKE/NRST routing, power) is still undecided.
- There is no CSV mode and no binary receiver. Serial is text only.
- The timer tick is 0.02 s and live view updates at up to 50 Hz. Recording keys one key per scene frame.
- README roadmap open items for Free: Copy Rotation constraint driving with a warning before it changes animated bones; a new action per take with a warning before it replaces an action; two ports at once; Bluetooth port; headless Blender check.
- Free has no auto re-zero. Use Zero Now for yaw drift, or stop and start the stream to set a new zero from the rest pose.
- Premium roadmap items (sensor names, multiple saved sensor setup presets) are tracked in the separate Premium repo.
