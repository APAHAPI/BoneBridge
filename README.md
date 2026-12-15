# BoneBridge

**Drive Blender bones with BNO085 sensors over serial.**

BoneBridge is a Blender 4.x add-on that reads orientation from one or more IMU sensors over a serial port and writes it to pose bones. This repo maintains one setup: a BNO085 on an ESP32-S3, over I2C or SPI. The add-on only understands the serial line, so a different board can be made to work by adapting the sketch.

## Scope

BNO085 on an ESP32-S3 is the reference setup and the only one this repo maintains. There are no plans to add other sensors or boards; the two sketches in `firmware/` are examples to adapt, not a supported hardware list.

The serial line is the contract: four floats per sensor, one unit quaternion, at **115200 baud**, all on one line. Anything that prints that line drives a bone. If your hardware is different, read [You have a different board?](#you-have-a-different-board).

## How it works

```
 BNO085 x N ── I2C or SPI ──▶ ESP32-S3 firmware ──▶ USB serial 115200 ──▶ Blender add-on
                                              "w1,x1,y1,z1,w2,x2,y2,z2"
```

1. **Firmware** reads the sensors, turns each fused rotation vector into a unit quaternion, and prints one line per sample: four comma-separated floats per sensor, no labels. Sensor 1 comes first, then sensor 2, and so on.
2. **The add-on** splits the line into quaternions, so the sensor count is just the number of values divided by four. A line that is not a whole number of quaternions, or that carries non-numeric text, is skipped, which is how startup banners and debug logs stay out of the data. The background thread keeps only the latest line, so Blender never blocks on `readline()`.
3. **A modal timer** fires every 20 ms, then writes each sensor's quaternion to its own bone. Each sensor is smoothed with its own factor, and every sensor row carries its own axis mapping and sign flips. The rows show the selected port: its last count is there at once, and a read of the port sets the rows to the number of values on its line divided by four.
4. **Bone axes are not sensor axes.** Each bone receives the sensor quaternion, and every sensor row chooses a signed swap of the sensor axes. The add-on turns the whole quaternion by that swap, so a rotation that mixes two axes keeps the right order. Local bone axes depend on how the armature was built, so use those controls to align the motion in Blender instead of editing the sketch. The bone rotation is a quaternion all the way, so pitch near 90 degrees cannot cause gimbal lock.
5. **The port is found in the background.** Nothing has to be pressed: the add-on looks at each serial port once as soon as it is enabled and keeps the one that is sending quaternions, then keeps watching so a board that is plugged in later is picked up. A port that sends no bytes is dropped after 0.6 seconds and is not looked at again while it stays plugged in, so a port from another device, such as the COM port of an Intel chip, cannot delay the board. A port that appears later is tested at once, and a found port reaches the panel in about 0.2 seconds. The 20 minute clock only runs while no board is seen, so a board that is sitting there keeps the watcher alive indefinitely. When the clock does run out, the watcher clears the port it had found and stops, so **Start Stream** can never wait on a board that is gone, and an idle Blender stops touching the ports.

## Features

- One serial line carries every sensor, up to 16, as `w,x,y,z` quaternions. The add-on counts sensors by dividing the values on a line by four.
- BNO085 on an ESP32-S3 over I2C or SPI, with both sketches in this repo.
- Automatic port detection in the background, a manual port menu, and a saved port that clears itself when the board is gone.
- One panel row per sensor, sized from the line. Each row has its own bone, **Smooth** value, **Roll**, **Pitch** and **Yaw** pickers, signs, and **Axes** cycle.
- Quaternion rotation all the way to the bone, so pitch near 90 degrees has no gimbal lock.
- **Capture Delay**, **Keep Final Pose**, **Auto Re-Zero When Still**, and **Zero Now**.
- A stream health line with lines per second, the age of the last sample, and the count of skipped lines.
- Recording writes one key on each new timeline frame for every driven bone, uses the raw sensor pose, and sets linear interpolation. Old keys between the take's start and stop frames are replaced when it ends, and keys outside that range stay. If a driven bone already has keys, a warning asks first and offers **I know** and **Cancel**.
- Port and options are saved in the .blend.
- **Copy Diagnostics** copies the version, port, stream state, sample rate, skipped lines, and every sensor row.
- Serial settings are read-only in the panel: 115200 baud, and an I2C address of 0x4A or 0x4B set by PS0.
- No translation and no acceleration. The add-on writes rotation only.

## Multiple sensors and bones

The line carries one quaternion per sensor, back to back:

```text
sensor 1                sensor 2
w,x,y,z,                w,x,y,z
1,0,0,0,                0.707,0,0.707,0
```

Two sensors means eight values, three sensors means twelve, and so on up to sixteen. The add-on does not need to be told the count: it reads the line, divides by four, and that is the sensor count. Mixed lengths are a sign of a broken line, so lines that are not a clean multiple of four are dropped rather than guessed at.

Numbering follows wire order. The first quaternion is **S1**, the second is **S2**, and each row in the panel drives exactly one bone.

**Sensor Bones** in the panel holds the assignment list:

- Each row has a sensor number and a **bone field**, with a **Smooth** slider underneath.
- The bone field searches the pose bones of the active armature. Select the armature in Pose Mode first, then click the field and pick a bone by name.
- Rows are created from the data and follow the selected port: picking a port shows the count it last sent at once, then reads the port and sets the rows to the number of quaternions on its line, which is the number of values divided by four. A port that sends no quaternion line shows no rows. Picking a different port builds that port's list instead. The rows stay when the board is unplugged, so its bone picks and axis choices are still there when you pick its port again. There is no Add Sensor or Remove button to press.
- A sensor with no bone is read and ignored, which is handy while only some sensors are mounted.
- A row whose bone no longer exists, for example after renaming the bone, is skipped rather than guessed at.
- **Smooth** is that sensor's own smoothing amount, from `0.01` (no smoothing, follows fast) to `1.00` (very smooth, very laggy). It starts at `0.75` and stays visible while streaming, so each board can be tuned against the motion you see.
- **Roll**, **Pitch** and **Yaw** choose which sensor axis feeds each bone axis, and the **+/-** button beside each one flips that axis. Picking an axis that another channel already uses swaps the two, so the row always keeps one of each. The three choices make a signed axis swap, and the add-on applies it to the whole quaternion, so combined rotations stay correct. Some axis and sign combinations are a mirror, not a rotation; the bone then turns the other way, so flip one sign to make the mapping a real rotation.
- The **Axes** button with the refresh icon is the axis corrector. Each click swaps two of the three axes and tries the next full mapping, so you can keep the one that looks right or click again for the next. There are six mappings, and no click repeats an axis.

Per-row mapping is what lets two boards mounted differently drive their bones in the same direction: give each row the channels and signs that board needs. Smoothing works the same way: every row keeps its own value, so a loose board can be calmed down without dulling the ones that are mounted well. Both live with the row, so **Stop Stream** and an unplug keep them. Picking another port builds that port's rows instead.

The bone pick is a name, not a reference, so a row keeps working after the armature is saved, reloaded or replaced, as long as a bone with that name is still there.

Bones only move when a row has a bone assigned. An empty row is read and ignored, so the stream never drives the active pose bone or any bone you did not pick on a row.

## Mounting near metal and magnets

The sketch asks the BNO085 for the game rotation vector. That output fuses the accelerometer and the gyroscope only, so it does not read the magnetometer. Magnets and metal therefore do not change the quaternion, and three sensors can sit 30 mm from the ESP32-S3 shield can with no effect.

Metal only matters if you change the sketch to `SH2_ROTATION_VECTOR`, which uses the magnetometer for absolute yaw. These distances then apply:

| Source | Safe distance |
| --- | --- |
| Small neodymium magnet | 30 cm or more |
| Speaker magnet, motor, phone, laptop | 30 cm or more |
| Steel plate, tool, table frame | 20 cm |
| Steel screw, zipper, buckle | 3 cm to 5 cm |
| ESP32-S3 shield can, steel | 10 mm to 30 mm |
| Aluminium, brass, copper, titanium, plastic | No limit |

Only ferromagnetic metal matters: iron, steel, nickel, cobalt, and 400-series stainless. Aluminium, copper, brass, titanium, most 300-series stainless, plastic and carbon fibre do not change a steady magnetic field at any distance.

A steel part that never moves relative to the sensor gives a fixed offset, and the BNO085 calibration can remove that offset. A part that moves, such as a buckle or a tool in a pocket, cannot be removed, so keep it away. The 7 mm figure from NXP is for a low-permeability shield, such as nickel-silver or aluminium. A steel can gives a stronger offset, so keep it 10 mm to 30 mm away. The worst spot is directly above or below the centre of a shield can, so offset the sensor sideways, not only upward.

Even with the current sketch, keep magnets and motors 30 cm from a sensor, so the suit also works if you test absolute yaw later. Use brass or nylon standoffs, not steel screws, within 5 cm of a sensor.

## Bundled firmware

| Sensor | Board | Bus | Firmware |
| --- | --- | --- | --- |
| BNO085 | ESP32-S3 | I2C | [`firmware/I2C/esp32s3_bno085_I2C`](firmware/I2C/esp32s3_bno085_I2C) |
| BNO085 | ESP32-S3 | SPI | [`firmware/SPI/esp32s3_bno085_SPI`](firmware/SPI/esp32s3_bno085_SPI) |

Both sketches are single-sensor examples and both print `w,x,y,z`, so one board is one sensor and one row.

For several boards, each sketch needs to read its own sensor and print one quaternion per sensor on the same line, in a fixed order. Only one board should be connected over USB; the add-on opens one port and expects every sensor on that line.

## Setup

### 1. Install the add-on

Edit → Preferences → Add-ons → dropdown (top right) → **Install from Disk…** → choose `addon/bone_bridge.zip` → enable **BoneBridge**.

The zip is a Blender 4.2+ extension. It declares `pyserial` as a bundled wheel, so Blender installs it into the extension's own `site-packages` when the zip is installed. If Blender does not run that step, for example for a legacy add-on install, the add-on loads the wheel from its own `wheels` folder, so nothing has to be added to Blender's Python by hand. The readable source lives in `addon/bone_bridge/` if you want to read or change it.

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

Both sketches stream at 115200 baud, which is what the add-on expects. That speed matters only behind a USB to serial chip, because the ESP32-S3 native USB port ignores it.

## Using it

1. Put the armature in **Pose Mode** and select it, so the bone fields can list its bones.
2. Open the sidebar (`N`) → **BoneBridge**.
3. **Sensor Bones** lists one row per sensor, already sized from what the board sends. Give each row a bone.
4. Set each row's **Smooth** value. It runs from `0.01` to `1.00` and starts at `0.75`; `0.01` follows the sensor at once, and `1.00` is the smoothest. Each sensor is filtered on its own, so a noisy board can be calmed without adding lag to the others.
5. Leave **Port** on *No port selected* to let the add-on find the board on its own, or open the port menu and pick one if you have several devices attached. Picking a port puts its rows back at once, then reads the port, so there is one row per quaternion on its line before you start. A port that sends no quaternion line has no rows. The line under the menu says whether it is reading the port, watching the ports, or has already found a board.
The **Serial** box under the button shows the two serial settings. Both are read-only, because the sketch sets them. **Baud** is 115200, which is what both sketches pass to `Serial.begin()`. The add-on opens and probes the port at that speed. The ESP32-S3 native USB port ignores this speed. It matters for a board behind a USB to serial chip, where it must match the sketch. **I2C address** is `0x4A` with PS0 low or `0x4B` with PS0 high. The address never travels on the serial line, so the panel only shows it. Use `0x4B` for a second BNO085 on the same I2C bus. The bundled sketches read one sensor per board, so each board can keep `0x4A`. Row order follows the order of the quaternions on the line, not the I2C address.
6. Optional: on each sensor row, choose which sensor axis feeds each bone axis and flip any sign with **+/-**. Picking an axis that another channel already uses swaps the two, so the row always keeps a full mapping. The signed swap is applied to the whole quaternion, so rotations that mix axes stay correct. If the bone turns the other way, the axes and signs make a mirror; flip one sign to make a real rotation. If you are not sure which axes match, click the **Axes** refresh button on that row and keep clicking until the bone follows the sensor. Every row keeps its own mapping, so two boards mounted differently can still match.
7. Set **Capture Delay (s)** above the button. This is the number of seconds between **Start Stream** and the moment each sensor's orientation becomes zero. Every bone holds still during the delay and only movement after it is applied, so use the delay to put the sensors where the new start pose should be. It starts at 0, so the first sample after **Start Stream** is the start pose.
**Keep Final Pose** sits below it: leave it on to start from the pose the bones hold now, or turn it off to start from the rest pose.
**Auto Re-Zero When Still** sits below that. It is on by default. When every driven sensor holds still for 1.5 s, the current pose becomes the new zero and the bones do not move. This removes the slow yaw drift that builds up during a long stream. Turn it off for very slow, continuous motion. The checkbox also appears while streaming, and **Zero Now** makes the current pose the new zero at once.
8. **Start Stream**. With no port selected the button reads **Start Stream (Auto Port)**: it waits for the port watcher to find the board, then starts on it. A saved port whose board has been unplugged is cleared on its own, so the button falls back to the auto path instead of failing to open it. **Stop Stream** ends the session; starting again re-reads the port list. The panel counts down the capture delay, then the newest sample becomes the start pose and the bones start to move from the pose they hold. **Stop Stream** does not change the bones. With **Keep Final Pose** on, the next start makes the current pose the new start pose, so the bones do not snap back to rest. With it off, the next start puts the bones at rest and the angle at that moment becomes zero.
9. **Record** appears only while the stream runs. Press it at the start of the take and the panel shows the key count; the button turns into **Stop Recording**. Each new frame gets a key on every driven bone, starting at the frame where you pressed it. Keys use linear interpolation. The take is held in memory while it runs, so the viewport keeps showing the live motion. **Stop Recording** writes the keys and deletes the old keys between the start and stop frames; keys outside that range stay. If a driven bone already has keys, a warning asks first: **I know** replaces the keys in that range and **Cancel** keeps the old animation. **Stop Stream** ends the take too. The timeline does not move with the take. Press **Stop Recording**, then play or scrub the timeline to review the keys.

While streaming the panel shows **Sensors on the line**, which is the count the add-on is currently reading from each incoming line. It also shows a health line: lines per second, seconds since the last sample, and how many lines were skipped. A check mark means a sample arrived within the last second. A red warning means the line has gone quiet.

Probing opens every port, one short look per port. A port that sends no bytes is dropped after 0.6 seconds, and a port that sends bytes but no samples is dropped after 2 seconds. Each port is tried twice, then left alone until it is unplugged; a board that is plugged into a new port is tested at once, without scanning the ports that already answered. Opening a port can reset an ESP32, and the board starts sending again by itself. Probing runs on every port at once, and one port that sends samples ends the wait at once, so a second port cannot delay the board.

Smoothing is a spherical filter: each frame turns a bone part of the way to the newest orientation along the shortest arc instead of snapping to it. Higher is smoother but laggier, lower is snappier but noisier. Every sensor has its own factor, so two boards that shake differently can be tuned separately. Filter state is cleared when a stream starts, so each take starts from the pose the bones already have. Mounting matters more than filtering. A sensor taped loosely to a prop will shimmy no matter what.

The **Diagnostics** box at the bottom has **Copy Diagnostics**. It copies the add-on version, Blender version, port, stream state, sample count, lines per second, skipped lines, detected port, armature name, and every sensor row with its bone, axes, signs and **Smooth** value. Paste it into a bug report.

The capture delay is read when you press **Start Stream**, so set it before starting. It starts at 0, so the first sample becomes the start pose. The start orientation is taken from the newest sample after the delay ends. **Keep Final Pose** decides what the bones do at that moment: it is on by default, so each bone keeps the pose it has and a stop and start continues from the current pose. Turn it off and the captured angle becomes zero while the bones go to rest, which matches a fresh take. The delay and the option are read when you press **Start Stream**. Auto Re-Zero can be changed at any time while the stream runs. The bones hold still until the delay ends. The port and the options are stored in the .blend, so they come back when you open the file.

The add-on only rotates bones. It never writes a bone's location, so bones you have moved or animated stay where you put them.

Recording keys only the bones that have a row and a bone pick. It writes an action on the armature object, the same as a manual key, so the keys show in the Dope Sheet and the Graph Editor. The key holds the raw sensor pose, so **Smooth** adds no lag to the take. While a take runs, the viewport shows the live smoothed pose, so **Smooth** keeps working. New keys use linear interpolation, so a gap between keys moves in a straight line instead of a Bezier overshoot. If a driven bone already has keys in the active action, Blender asks first. The dialog says how many bones have keys and has **I know** and **Cancel**. **Cancel** adds no keys and keeps the animation you already have. Auto re-zero can run during a take. The key at that moment uses the old zero, and the next key uses the new one. The sensors are still, so the change is too small to see. The take waits in memory and is written when the take stops, so the playhead does not move and the action cannot pull the bone away from the live pose. At stop, old keys between the start frame and the stop frame are deleted and the new take takes their place. Keys before the start frame and after the stop frame stay, so a short take replaces only the part it covers. Press **Stop Recording**, then scrub or play the timeline to review the keys.

While the timeline plays, live sensor pose pauses. The action plays alone, and the live pose comes back as soon as playback stops. The stream stays on, so you do not need to take the start pose again. This is not **Stop Stream**. If playback starts during a take, the take pauses and continues when playback stops.

## You have a different board?

This repo keeps one example and does not plan expansions to other IMUs, MPUs or boards. Adapting it is still possible, because the only thing the add-on cares about is the printed line. The firmware is the part that changes; the Blender side stays as it is.

The fastest route is to have an AI coding agent write the sketch for you. Copy the prompt below, replace the bracketed parts, and paste it in. Attaching the sensor datasheet or the library name helps if the agent does not know the chip.

```text
Write an Arduino sketch that streams orientation from [NUMBER] x [SENSOR MODEL] on a [MICROCONTROLLER BOARD] over serial for the BoneBridge Blender add-on.

The add-on expects exactly this protocol:
- 115200 baud, one line per sample, no headers, labels or debug text on the data lines.
- Each line holds four floats per sensor, back to back, in a fixed sensor order: w1,x1,y1,z1,w2,x2,y2,z2 and so on, for all [NUMBER] sensors.
- Every line must have exactly [NUMBER] x 4 comma-separated floats. The add-on counts sensors by dividing the values on a line by four, so a short or long line is discarded.
- Each quaternion is a unit rotation, w first. Normalize it before printing, and do not print Euler angles.

Requirements:
- Use each sensor's own fused rotation quaternion. Do not integrate gyro data by hand and do not derive yaw from an accelerometer.
- Read the sensors over [I2C or SPI] with the [LIBRARY NAME] library.
- Print continuously from loop() without blocking, and never print anything else while streaming.
- Use a fixed sensor order that never changes between lines, and name each sensor in a comment so the Blender side can match row 1, row 2 and so on.
- Wait for the serial port before streaming, and if a sensor does not answer, print a plain-text error and stop instead of sending zeros.
- Put the wiring for the [MICROCONTROLLER BOARD] at the top of the file as a comment block, and keep every pin in a named constant.
- If the board is an ESP32-S3, remind me to enable USB CDC On Boot in the Arduino IDE.

Return the complete .ino file, ready to paste into the Arduino IDE.
```

Whatever the agent writes, check it in the Serial Monitor at 115200 first: you should see plain lines of numbers and nothing else. Count the values on a line to confirm it matches your sensor count times four. Close the monitor before starting a stream, because only one program can hold the port.

## Troubleshooting

| Symptom | Cause / fix |
| --- | --- |
| No ports in the port menu | Charge-only USB cable, or missing driver. Many ESP32-S3 boards need CP210x or CH340 drivers. |
| `Serial error: could not open port ...` | The port is held by another program, usually the Arduino Serial Monitor or Plotter. Close it. |
| "No BoneBridge board answered on any port" | Nothing on any port is sending sample lines. Check the Serial Monitor, confirm the **USB CDC On Boot** setting, and make sure the sketch prints bare comma-separated numbers with no labels. |
| "Auto detect: paused" | The watcher stopped after 20 minutes with no board seen, and cleared the port it had found. Press **Start Stream** to start it again. |
| `ModuleNotFoundError: No module named 'serial'` | The add-on could not load its bundled wheel, usually because the zip was installed without its `wheels` folder. Reinstall `addon/bone_bridge.zip`, restart Blender, and if it still fails use [If `pyserial` still will not load](#if-pyserial-still-will-not-load). |
| `import serial` works in a terminal but not in Blender | The add-on does not use a system Python, so a copy installed there does not help. The zip brings its own copy, so reinstall it. |
| Port listed, nothing moves | `USB CDC On Boot` is disabled, or it is the wrong port. Open the Serial Monitor at 115200 to see whether numbers arrive, then close it. |
| Bone never moves | Armature is not in Pose Mode, the row has no bone, or the named bone does not exist. |
| Only one bone moves | The other rows have no bone assigned, so they are ignored. Pick a bone in each row. |
| An extra sensor row appeared | The sketch prints more quaternions than you have sensors. Trim the sketch's output to one quaternion per sensor, because the rows follow the line. |
| Rows stay after unplugging | Expected: the rows and their bone picks are kept, so picking the port again needs no new setup. The dead port clears itself. |
| Sensors on the line shows 0 or 1 | The line is not a clean multiple of four, so it is being dropped. Count the values in the Serial Monitor. |
| Rows swapped between bones | Rows follow wire order. Row 1 is the first quaternion on the line, so swap the bone fields or reorder the sketch's output. |
| Wrong axes / mirrored motion | Click the **Axes** refresh button on that sensor row to try the next full mapping, or fix it by hand with the **Roll**, **Pitch** and **Yaw** channels and their **+/-** buttons. Picking an axis another channel already uses swaps the two channels, so the row stays a full mapping. The signed swap is applied to the whole quaternion, so combined rotations stay correct. Axis and sign combinations that make a mirror turn the bone the other way; flip one sign to make a real rotation. |
| Bone flips or spins near 90 degrees of pitch | The board is still running the old Euler sketch. Reflash the bundled quaternion sketch and use add-on 1.8.0 or later. |
| Bone stays at rest while the sensor moves | The IMU has barely moved since the start pose was captured. Stop and start the stream, hold the sensor at the pose that should be the new zero during the capture delay, then move. |
| Jittery motion | Mount the sensors rigidly, raise the **Smooth** value on that sensor's row, or raise the report interval in `enableReport` for a lower sample rate. |
| Recording warns about existing keys | The driven bones already have keys in the active action. **Cancel** keeps them, and **I know** replaces the keys between the take's start and stop frames. |
| Live pose stops while the animation plays | Expected: live sensor pose pauses during playback and returns when playback stops. The stream stays on. |
| Health line shows 0.0 lines/s | No quaternion line has arrived yet, or another program holds the port. Check the Serial Monitor and close it. |
| Port or options reset in another file | Port and options are saved per .blend. Save the file to keep them. |
| Bone slowly turns while the sensors are still | Yaw drift from the game rotation vector. Leave **Auto Re-Zero When Still** on, press **Zero Now**, or press **Stop Stream** and **Start Stream** to set a new zero. |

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
- [x] Automatic port detection, running in the background with an idle cutoff
- [x] Sensor rows sized from the data, so nothing has to be added by hand
- [x] Several sensors driving several bones
- [x] Axis remapping with per-axis sign flips, per sensor
- [x] Axis pickers that swap instead of leaving duplicate channels
- [x] Axis refresh button that tries each full mapping, one click at a time
- [x] Per-sensor smoothing
- [x] Pose capture delay before the stream start pose
- [x] Stop and start keeps the current pose as the new start pose
- [x] Option to keep the current pose or start from the rest pose
- [x] Record the live stream as keyframes
- [x] Auto re-zero while the sensors hold still
- [x] Quaternion transport (no gimbal lock)
- [x] Baud rate and I2C address shown in the panel as read-only values
- [x] Auto re-zero controls in the panel, with Zero Now
- [x] Stream health line
- [x] Linear interpolation on recorded keys
- [x] Port and options saved in the .blend
- [x] Warning before a take adds keys to animated bones
- [x] Copy Diagnostics button
- [ ] Copy Rotation constraint driving, with a warning before it changes animated bones
- [ ] New action per take, with a warning before it replaces an action
- [ ] Two ports at once
- [ ] Bluetooth port
- [ ] Headless Blender check

## Contributing

Firmware for other sensors and boards is not planned here. Bug reports and Blender-side fixes are welcome, and if you adapt the serial line to your own hardware, keep it in your fork.

## License

MIT. See [LICENSE](LICENSE).
