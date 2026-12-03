# BoneBridge

**Drive Blender bones with BNO085 sensors over serial.**

BoneBridge is a Blender 4.x add-on that reads orientation from one or more IMU sensors over a serial port and writes it to pose bones. This repo maintains one setup: a BNO085 on an ESP32-S3, over I2C or SPI. The add-on only understands the serial line, so a different board can be made to work by adapting the sketch.

## Scope

BNO085 on an ESP32-S3 is the reference setup and the only one this repo maintains. There are no plans to add other sensors or boards; the two sketches in `firmware/` are examples to adapt, not a supported hardware list.

The serial line is the contract: three floats per sensor at **115200 baud**, all on one line. Anything that prints that line drives a bone. If your hardware is different, read [You have a different board?](#you-have-a-different-board).

## How it works

```
 BNO085 x N ── I2C or SPI ──▶ ESP32-S3 firmware ──▶ USB serial 115200 ──▶ Blender add-on
                                              "roll1,pitch1,yaw1,roll2,pitch2,yaw2"
```

1. **Firmware** reads the sensors, converts each fused rotation vector to degrees, and prints one line per sample: three comma-separated floats per sensor, no labels. Sensor 1 comes first, then sensor 2, and so on.
2. **The add-on** splits the line into triplets, so the sensor count is just the number of values divided by three. A line that is not a whole number of triplets, or that carries non-numeric text, is skipped, which is how startup banners and debug logs stay out of the data. The background thread keeps only the latest line, so Blender never blocks on `readline()`.
3. **A modal timer** fires every 20 ms while the **Rotation** channel is on, then writes each sensor's triplet to its own bone. Smoothing is shared by every sensor, and axis mapping and sign flips come from the shared controls unless a row turns on its own mapping.
4. **Bone axes are not sensor axes.** Each bone receives `(pitch, roll, yaw)` in radians: sensor roll drives the bone's local Y, pitch drives X. Local bone axes depend on how the armature was built, so the panel gives each rotation a source channel and a sign flip. Use those controls to align the motion in Blender instead of editing the sketch.
5. **The port is found by listening.** When no port is selected, the add-on opens every serial port at once for a couple of seconds and picks the one sending lines shaped like triplets. The scan also counts the triplets, so it learns how many sensors are on the board before a stream starts.

## Multiple sensors and bones

The line carries one triplet per sensor, back to back:

```text
sensor 1            sensor 2
roll,pitch,yaw, roll,pitch,yaw
2,4,5,            6,5,7
```

Two sensors means six values, three sensors means nine, and so on up to sixteen. The add-on does not need to be told the count: it reads the line, divides by three, and that is the sensor count. Mixed lengths are a sign of a broken line, so lines that are not a clean multiple of three are dropped rather than guessed at.

Numbering follows wire order. The first triplet is **S1**, the second is **S2**, and each row in the panel drives exactly one bone.

**Sensor Bones** in the panel holds the assignment list:

- Each row has a sensor number, a **bone field**, an **Axes** toggle and a remove button.
- The bone field searches the pose bones of the active armature. Select the armature in Pose Mode first, then click the field and pick a bone by name.
- **Add Sensor** adds a row by hand. Rows are also created automatically the first time a scan or a stream reports more sensors, so plugging in a second board is enough to get a second row.
- **Remove** deletes the row. A sensor with no bone is read and ignored, which is handy while only some sensors are mounted.
- A row whose bone no longer exists, for example after renaming the bone, is skipped rather than guessed at.
- **Axes** gives that one sensor its own axis mapping and sign flips. It starts from whatever the shared **Axis & Sign Mapping** controls are set to, so you only change the axes that differ. Rows that leave it off keep following the shared controls.

Per-sensor mapping is what lets two boards mounted differently drive their bones in the same direction. Turn **Axes** on for one row and change only the channels and signs that board needs, and every other row keeps following the shared controls. Turning it back off returns that row to the shared mapping. The choices are saved with the scene, so a rigged pair keeps its alignment between sessions.

The bone pick is a name, not a reference, so a row keeps working after the armature is saved, reloaded or replaced, as long as a bone with that name is still there.

If no row has a bone assigned, the add-on falls back to the old single-bone behavior: the active pose bone follows sensor 1. That means an existing setup keeps working with no rows at all, and rows only take over once you assign something.

## Bundled firmware

| Sensor | Board | Bus | Firmware |
| --- | --- | --- | --- |
| BNO085 | ESP32-S3 | I2C | [`firmware/I2C/esp32s3_bno085_I2C`](firmware/I2C/esp32s3_bno085_I2C) |
| BNO085 | ESP32-S3 | SPI | [`firmware/SPI/esp32s3_bno085_SPI`](firmware/SPI/esp32s3_bno085_SPI) |

Both sketches are single-sensor examples and both print `roll,pitch,yaw`, so one board is one sensor and one row.

For several boards, each sketch needs to read its own sensor and print one triplet per sensor on the same line, in a fixed order. Only one board should be connected over USB; the add-on opens one port and expects every sensor on that line.

## Setup

### 1. Install the add-on

Edit → Preferences → Add-ons → dropdown (top right) → **Install from Disk…** → choose `addon/bone_bridge.zip` → enable **BoneBridge**.

The zip is a Blender 4.2+ extension. It carries `pyserial` in its own `wheels/` folder and puts that folder on `sys.path` when it loads, so nothing has to be installed into Blender's Python by hand. The readable source lives in `addon/bone_bridge/` if you want to read or change it.

The panel appears in the 3D Viewport sidebar (`N`) as the **BoneBridge** tab.

### 2. Flash the firmware

Both sketches target an ESP32-S3 and a BNO085. Arduino IDE 2.x:

1. **Boards Manager** → install *esp32* by Espressif Systems.
2. **Library Manager** → install *Adafruit BNO08x* and *Adafruit BusIO*.
3. Open the sketch for your wiring, from `firmware/I2C/` or `firmware/SPI/`.
4. Select board **ESP32S3 Dev Module** and your port.
5. Set **USB CDC On Boot: Enabled**. Without it, `Serial` does not reach the S3's native USB and Blender reads nothing.
6. Upload.

Wiring, I2C with a Stemma QT cable:

| Wire | Function | ESP32-S3 pin |
| --- | --- | --- |
| Red | 3.3V | 3V3 (never 5V) |
| Black | GND | GND |
| Blue | SDA | GPIO 8 |
| Yellow | SCL | GPIO 9 |

Wiring, SPI:

| Signal | ESP32-S3 pin |
| --- | --- |
| CS | GPIO 10 |
| INT | GPIO 9 |
| RST | GPIO 8 |

The SPI sketch also needs 3V3, GND, SCK, MOSI and MISO on the board's default SPI pins. Pins are constants at the top of each sketch, so change them there if your board is wired differently.

Both sketches stream at 115200 baud, which is what the add-on expects.

## Using it

1. Put the armature in **Pose Mode** and select it, so the bone fields can list its bones.
2. Open the sidebar (`N`) → **BoneBridge**.
3. **Sensor Bones** lists one row per sensor. Give each row a bone. If you have not scanned or streamed yet, press **Add Sensor** to make rows, or let the scan create them.
4. Under **Channels**, the **Rotation** toggle switches every bone on and off at once. Turn it off to freeze the pose while the stream keeps reading, then back on to pick up the current orientation.
5. Leave **Port** on *Select Port...* to let the add-on find the board, or pick a port yourself if you have several devices attached. **Detect** scans the ports, fills in the dropdown and reports how many sensors the board is sending.
6. Optional: under **Axis & Sign Mapping**, choose which incoming channel feeds each bone rotation and flip any axis. Selecting a channel that is already in use swaps the two rather than duplicating it. The mapping is shared by every sensor; press **Axes** on a sensor row to give that one its own.
7. Optional: drag the **Smoothing** factor left or right, or click it to type a value. It runs from `0.01` (very smooth, very laggy) to `1.00` (no smoothing) and starts at `0.25`. The box stays visible while streaming, so you can tune it against the motion you see.
8. Choose what happens at the start of a stream, under **Start Behavior**:
   - **IMU Initial Pose**: the orientation each sensor has at that moment becomes zero. Every bone holds its rest pose and only movement since then is applied, so you can point the sensors where the rest pose should be and then press start.
   - **IMU Data Directly**: the angles the firmware sends are written straight to the bones. Each bone jumps to its sensor's absolute orientation as soon as data arrives, and smoothing eases the jump instead of removing it.
9. **Start Stream**. With no port selected the button reads **Start Stream (Auto Port)**: it scans first, picks the board, and starts on it. **Stop Stream** ends the session; starting again re-reads the port list.

While streaming the panel shows **Sensors on the line**, which is the count the add-on is currently reading from each incoming line.

The scan opens every port, and opening a port can reset an ESP32. That is expected: the scan keeps reading until the board comes back and starts sending.

Smoothing is an exponential filter: each frame moves a bone part of the way to the newest reading instead of snapping to it. Lower is smoother but laggier, higher is snappier but noisier. Filter state is cleared when a stream starts, so every take begins from rest. Mounting matters more than filtering. A sensor taped loosely to a prop will shimmy no matter what.

Start Behavior is read when you press **Start Stream**, so pick it before starting. In *IMU Initial Pose* mode each offset is taken from the first sample that arrives after start, not from the pose the bone already had, and the bones hold still until that sample lands.

The add-on only rotates bones. It never writes a bone's location, so bones you have moved or animated stay where you put them.

Streaming only sets the live pose; nothing is keyed. Turn on **Auto Key** and play the timeline to capture a take.

## You have a different board?

This repo keeps one example and does not plan expansions to other IMUs, MPUs or boards. Adapting it is still possible, because the only thing the add-on cares about is the printed line. The firmware is the part that changes; the Blender side stays as it is.

The fastest route is to have an AI coding agent write the sketch for you. Copy the prompt below, replace the bracketed parts, and paste it in. Attaching the sensor datasheet or the library name helps if the agent does not know the chip.

```text
Write an Arduino sketch that streams orientation from [NUMBER] x [SENSOR MODEL] on a [MICROCONTROLLER BOARD] over serial for the BoneBridge Blender add-on.

The add-on expects exactly this protocol:
- 115200 baud, one line per sample, no headers, labels or debug text on the data lines.
- Each line holds three floats per sensor, back to back, in a fixed sensor order: roll1,pitch1,yaw1,roll2,pitch2,yaw2 and so on, for all [NUMBER] sensors.
- Every line must have exactly [NUMBER] x 3 comma-separated floats. The add-on counts sensors by dividing the values on a line by three, so a short or long line is discarded.
- Angles are degrees. Do not print radians, and do not print quaternions.

Requirements:
- Use each sensor's own fused orientation (quaternion or Euler). Do not integrate gyro data by hand and do not derive yaw from an accelerometer.
- Read the sensors over [I2C or SPI] with the [LIBRARY NAME] library.
- Print continuously from loop() without blocking, and never print anything else while streaming.
- Use a fixed sensor order that never changes between lines, and name each sensor in a comment so the Blender side can match row 1, row 2 and so on.
- Wait for the serial port before streaming, and if a sensor does not answer, print a plain-text error and stop instead of sending zeros.
- Put the wiring for the [MICROCONTROLLER BOARD] at the top of the file as a comment block, and keep every pin in a named constant.
- If the board is an ESP32-S3, remind me to enable USB CDC On Boot in the Arduino IDE.

Return the complete .ino file, ready to paste into the Arduino IDE.
```

Whatever the agent writes, check it in the Serial Monitor at 115200 first: you should see plain lines of numbers and nothing else. Count the values on a line to confirm it matches your sensor count times three. Close the monitor before starting a stream, because only one program can hold the port.

## Troubleshooting

| Symptom | Cause / fix |
| --- | --- |
| "No Ports Found" | Charge-only USB cable, or missing driver. Many ESP32-S3 boards need CP210x or CH340 drivers. |
| `Serial error: could not open port ...` | The port is held by another program, usually the Arduino Serial Monitor or Plotter. Close it. |
| "No BoneBridge device found" | Nothing on any port is sending sample lines. Check the Serial Monitor, confirm the **USB CDC On Boot** setting, and make sure the sketch prints bare comma-separated numbers with no labels. |
| `ModuleNotFoundError: No module named 'serial'` | The bundled wheel did not come along with the install, usually because an older zip was enabled. Reinstall `addon/bone_bridge.zip`, restart Blender, and if it still fails use [If `pyserial` still will not load](#if-pyserial-still-will-not-load). |
| `import serial` works in a terminal but not in Blender | The add-on does not use a system Python, so a copy installed there does not help. The zip brings its own copy, so reinstall it. |
| Port listed, nothing moves | `USB CDC On Boot` is disabled, or it is the wrong port. Open the Serial Monitor at 115200 to see whether numbers arrive, then close it. |
| Bone never moves | Armature is not in Pose Mode, the row has no bone, the named bone does not exist, or the **Rotation** channel is off. |
| Only one bone moves | The other rows have no bone assigned. The add-on falls back to the active pose bone when no row is assigned. |
| An extra sensor row appeared | The sketch prints more triplets than you have sensors. Delete the extra row or trim the sketch's output to one triplet per sensor. |
| Sensors on the line shows 0 or 1 | The line is not a clean multiple of three, so it is being dropped. Count the values in the Serial Monitor. |
| Rows swapped between bones | Rows follow wire order. Row 1 is the first triplet on the line, so swap the bone fields or reorder the sketch's output. |
| Wrong axes / mirrored motion | Fix it with Axis & Sign Mapping, or turn on **Axes** on that sensor row so that board is mapped on its own. |
| Bone stays at rest while the sensor moves | **Start Behavior** is on *IMU Initial Pose* and the IMU has barely moved since start. The offset is taken from the first sample after start, so keep the sensor still in the rest pose for a moment, or use *IMU Data Directly*. |
| Jittery motion | Mount the sensors rigidly, lower the **Smoothing** factor, or add a `delay(20)` to the sketch's loop for a lower sample rate. |

### If `pyserial` still will not load

The add-on should never need this, but if Blender still reports the module missing, install a copy into Blender's own Python from the **Python Console**, then restart Blender:

```python
import bpy, subprocess, sys

target = bpy.utils.user_resource('SCRIPTS', path='modules', create=True)
subprocess.check_call([
    sys.executable, '-m', 'pip', 'install', '--upgrade', '--target', target, 'pyserial'
])
```

The snippet asks Blender where its Python lives, then installs `pyserial` into Blender's user scripts `modules` folder. That folder is writable even when Blender itself sits in a protected location such as `C:\Program Files\WindowsApps`. Confirm it with `import serial; print(serial.__version__)` in the console.

## Roadmap

- [x] BNO085 on ESP32-S3 over I2C
- [x] BNO085 on ESP32-S3 over SPI
- [x] Automatic port detection
- [x] Several sensors driving several bones
- [x] Axis remapping with per-axis sign flips
- [x] Smoothing exposed in the panel
- [x] Start Behavior: IMU initial pose or direct data
- [x] Rotation toggled on and off while streaming
- [x] Per-sensor axis mapping
- [ ] Bake the live stream to keyframes
- [ ] Quaternion transport (no gimbal lock)
- [ ] Baud rate and sensor address exposed in the panel

## Contributing

Firmware for other sensors and boards is not planned here. Bug reports and Blender-side fixes are welcome, and if you adapt the serial line to your own hardware, keep it in your fork.

## License

MIT. See [LICENSE](LICENSE).
