# BoneBridge

**Drive Blender pose bones with BNO085 IMU sensors over serial.**

BoneBridge is a Blender 4.2+ add-on (extension id `bonebridge_free`, version 1.11.0) under GPL-3.0-or-later. This repo is the free, open-source edition. It reads orientation from up to 2 IMU sensors over a serial port and writes it to pose bones. The reference setup is a BNO085 on an ESP32-S3 over I2C or SPI, and it is the only setup maintained here.

BoneBridge is also the name of the project, the company, and the hardware and paid ecosystem around this add-on. The paid tier is a separate product and is not in this repo.

The add-on only rotates bones. It does not read translation or acceleration.

## Free vs paid

| Feature | Free (this repo) | Paid |
| --- | --- | --- |
| Sensors per stream | 2 | 16 |
| Serial line: `w,x,y,z` per sensor, 115200 baud, one line per sample | Yes | Yes |
| One row per sensor with bone, **Smooth**, **Roll**/**Pitch**/**Yaw**, signs and **Axes** cycle | Yes | Yes |
| Quaternion rotation to the bone, no gimbal lock | Yes | Yes |
| Automatic port detection, manual port menu, saved port that clears itself | Yes | Yes |
| **Capture Delay** | Yes | Yes |
| Recording to keyframes with linear interpolation, replaces old keys in the take range, warns on animated bones | Yes, 30 s limit | Yes |
| Port and options saved in the .blend | Yes | Yes |
| **Zero Now** | No | Yes |
| **Auto Re-Zero When Still** | No | Yes |
| **Keep Final Pose** | No | Yes |
| Stream health line: lines per second, sample age, skipped lines | No | Yes |
| **Copy Diagnostics** | No | Yes |
| License | GPL-3.0-or-later | Separate paid product |

## Serial contract

One line per sample at **115200 baud**. Each sensor prints four comma-separated floats, `w,x,y,z`, as a unit quaternion. Sensor order is fixed. The add-on counts sensors by dividing the values on a line by four, so a line that is not a clean multiple of four, or that holds non-numeric text, is skipped.

The free add-on caps at 2 sensors (8 values) and skips a longer line. It opens one serial port, so every sensor must be on that line. The background thread keeps only the latest line, and a 20 ms modal timer writes each sensor's quaternion to its bone.

```
BNO085 x N -- I2C or SPI --> ESP32-S3 firmware -- USB serial 115200 --> Blender add-on
```

N is the number of sensors on the line. In the free build N is at most 2.

## Features

- Automatic port detection in the background, a manual port menu, and a saved port that clears itself when the board is gone.
- Sensor rows sized from the line. Each row drives one bone and has its own **Smooth**, **Roll**, **Pitch** and **Yaw** pickers, **+/-** signs, and **Axes** cycle.
- **Smooth** runs from `0.01` (follows fast) to `1.00` (very smooth) and starts at `0.75`. It is a spherical filter per sensor.
- The axis pickers build a signed swap of the sensor axes. The add-on applies it to the whole quaternion, so mixed rotations stay correct. Picking an axis another channel uses swaps the two. **Axes** cycles the six full mappings.
- **Capture Delay** holds the bones still before the start pose is taken. Each stream starts from the rest pose.
- **Record** writes one key on each new timeline frame for every driven bone, from the raw sensor pose, with linear interpolation. A take stops by itself after 30 seconds. Old keys between the take's start and stop frames are replaced; keys outside that range stay. If a driven bone already has keys, a warning offers **I know** and **Cancel**. Live pose pauses while the timeline plays.
- Port and options are saved in the .blend.
- **DONATE** and **BUY FULL VERSION** buttons open Ko-fi and Gumroad. See [Links](#links).

## Bundled firmware

| Sensor | Board | Bus | Firmware |
| --- | --- | --- | --- |
| BNO085 | ESP32-S3 | I2C | [`firmware/I2C/esp32s3_bno085_I2C`](firmware/I2C/esp32s3_bno085_I2C) |
| BNO085 | ESP32-S3 | SPI | [`firmware/SPI/esp32s3_bno085_SPI`](firmware/SPI/esp32s3_bno085_SPI) |

Both sketches are single-sensor examples. They print `w,x,y,z` at 115200 baud with 5 decimals, request a report every 20 ms (50 Hz), and poll the sensor every 1 ms.

| Sketch | Pins in the sketch | Notes |
| --- | --- | --- |
| `esp32s3_bno085_I2C` | `SDA_PIN 8`, `SCL_PIN 9` | Default I2C address `0x4A`. No reset pin (`BNO08X_RESET -1`). |
| `esp32s3_bno085_SPI` | `BNO_CS 10`, `BNO_INT 9`, `BNO_RST 8` | `SCL`, `SDA` and `DI` use the ESP32-S3 default SPI pins: SCK 12, MISO 13, MOSI 11. P0 and P1 (PS0 and PS1) must be tied HIGH to 3V3. |

For more than one sensor, adapt the sketch to read every sensor and print one quaternion per sensor on the same line in a fixed order. Connect only one board over USB.

## Setup

### 1. Install the add-on

Edit → Preferences → Add-ons → dropdown (top right) → **Install from Disk…** → choose `addon/bonebridge.zip` → enable **BoneBridge**.

The zip declares `pyserial` as a bundled wheel, so Blender installs it into the extension's own `site-packages`. The source is in `addon/bonebridge/`. The panel is in the 3D Viewport sidebar (`N`) under the **BoneBridge** tab, with the title **BoneBridge (free version)**.

### 2. Flash the firmware

Arduino IDE 2.x:

1. **Boards Manager** → install *esp32* by Espressif Systems.
2. **Library Manager** → install *Adafruit BNO08x* and *Adafruit BusIO*.
3. Open the sketch for your wiring, from `firmware/I2C/` or `firmware/SPI/`.
4. Select board **ESP32S3 Dev Module** and your port.
5. Set **USB CDC On Boot: Enabled**. Without it, `Serial` does not reach the S3 native USB and Blender reads nothing.
6. Upload.

I2C wiring (Stemma QT cable):

| Wire | Function | ESP32-S3 pin |
| --- | --- | --- |
| Red | 3.3V | 3V3 (never 5V) |
| Black | GND | GND |
| Blue | SDA | GPIO 8 |
| Yellow | SCL | GPIO 9 |

SPI wiring:

| Signal | ESP32-S3 pin |
| --- | --- |
| 3.3V/VIN | 3V3 (never 5V) |
| GND | GND |
| SDA (MISO, DO) | GPIO 13 |
| SCL (SCK) | GPIO 12 |
| DI (MOSI) | GPIO 11 |
| CS | GPIO 10 |
| INT | GPIO 9 |
| RST | GPIO 8 |
| P0 (PS0) | 3V3 |
| P1 (PS1) | 3V3 |

P0 and P1 (PS0 and PS1 on the BNO085) must be HIGH for SPI mode. If they are low, the sensor stays in I2C mode. Both sketches keep their pins in named constants at the top.

Both sketches stream at 115200 baud. The ESP32-S3 native USB port ignores this speed. It matters only behind a USB to serial chip.

## Using it

1. Select the armature in **Pose Mode**, then open the sidebar (`N`) → **BoneBridge**.
2. **Sensor Bones** lists one row per sensor, sized from the line. Give each row a bone.
3. Set each row's **Smooth** value (`0.01` to `1.00`, default `0.75`).
4. Leave **Port** on *No port selected* for automatic detection, or pick a port. Picking a port shows its rows at once, then reads the port to set the count. The **Sensor Bones** box shows **Detected: N sensor(s)**.
5. Optional: set each row's **Roll**, **Pitch** and **Yaw** channels and **+/-** signs, or click **Axes** until the bone follows the sensor. If the bone turns the wrong way, flip one sign.
6. Set **Capture Delay (s)**. The bones hold still during the delay, then the newest sample becomes the start pose. The delay is read when you press **Start Stream**.
7. Press **Start Stream**. With no port it reads **Start Stream (Auto Port)** and waits for the watcher. A saved port whose board is gone clears itself. **Stop Stream** keeps the bones where they are.
8. Press **Record** while streaming. **Stop Recording** writes the keys and deletes old keys between the start and stop frames. The timeline does not move during the take. Press **Stop Recording**, then play or scrub to review the keys.

A port that sends no bytes is dropped after 0.6 seconds, and a port that sends bytes but no samples is dropped after 2 seconds. The watcher stops after 20 minutes with no board seen and clears the found port; press **Start Stream** to start it again. Probing opens a port that can reset the ESP32; the board starts sending again by itself.

The port and options are saved in the .blend. Filter state is cleared when a stream starts. During timeline playback the live pose pauses and returns when playback stops; the stream stays on. If playback starts during a take, the take pauses too.

## You have a different board?

Only the printed line matters, so the firmware is the part that changes and the Blender side stays as it is. Repo hardware support stays at the BNO085 on ESP32-S3, so keep other hardware in your fork.

The fastest route is to have an AI coding agent write the sketch. Copy the prompt, replace the bracketed parts, and attach the sensor datasheet or library name.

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

Check the sketch in the Serial Monitor at 115200: plain lines of numbers only, with your sensor count times four values. Close the monitor before starting a stream.

## Troubleshooting

| Symptom | Cause / fix |
| --- | --- |
| No ports in the port menu | Charge-only USB cable, or missing CP210x or CH340 driver. |
| `Serial error: could not open port ...` | Another program holds the port, usually the Arduino Serial Monitor or Plotter. Close it. |
| "No BoneBridge board answered on any port" | No port sends sample lines. Check the Serial Monitor, **USB CDC On Boot**, and that the sketch prints bare comma-separated numbers. |
| `ModuleNotFoundError: No module named 'serial'` | The bundled wheel did not load. Reinstall `addon/bonebridge.zip`, restart Blender, then use [If `pyserial` still will not load](#if-pyserial-still-will-not-load). |
| Port listed, nothing moves | **USB CDC On Boot** is off, or it is the wrong port. Check the Serial Monitor, then close it. |
| Bone never moves | Armature is not in Pose Mode, the row has no bone, or the bone name does not exist. |
| Only one bone moves | Other rows have no bone assigned. Pick a bone in each row. |
| An extra sensor row appeared | The sketch prints more quaternions than you have sensors. Trim its output. Free skips lines with more than 8 values. |
| Rows swapped between bones | Rows follow wire order. Swap the bone fields or reorder the sketch's output. |
| Wrong axes or mirrored motion | Click **Axes** to try the next mapping, or fix it with **Roll**, **Pitch**, **Yaw** and **+/-**. Flip one sign if the mapping is a mirror. |
| Bone flips near 90 degrees of pitch | The board runs an old Euler sketch. Reflash the bundled quaternion sketch and use add-on 1.8.0 or later. |
| Bone stays at rest | The IMU has barely moved since the start pose. Stop and start the stream, hold the sensor at the new zero pose during the delay, then move. |
| Jittery motion | Mount the sensor rigidly, raise **Smooth**, or raise the report interval in `enableReport`. |
| Live pose stops while the animation plays | Expected. Live pose pauses during playback and returns when playback stops. The stream stays on. |
| Recording stops by itself | A take is limited to 30 seconds. Press **Record** again. |
| Port or options reset in another file | Port and options are saved per .blend. Save the file. |
| Bone slowly turns while the sensors are still | Yaw drift. Press **Stop Stream** and **Start Stream** to set a new zero. |

### If `pyserial` still will not load

The add-on should not need this. If Blender still reports the module missing, run this in Blender's **Python Console** and restart Blender:

```python
import bpy, subprocess, sys

target = bpy.utils.user_resource('SCRIPTS', path='modules', create=True)
subprocess.check_call([
    sys.executable, '-m', 'pip', 'install', '--upgrade', '--target', target, 'pyserial'
])
```

Confirm with `import serial; print(serial.__version__)` in the console.

## Contributing

Firmware for other sensors and boards is not planned here. Bug reports and Blender-side fixes are welcome. Keep hardware adaptations in your fork.

## Links

- Repository: <https://github.com/APAHAPI/BoneBridge>
- Ko-fi (DONATE): <https://ko-fi.com/apahapi>
- Gumroad (BUY FULL VERSION): <https://apahapi.gumroad.com/l/bonebridge_addon>

## License

The add-on source in this repo is open source under GPL-3.0-or-later. See [LICENSE](LICENSE). The BoneBridge name, the hardware, and the paid tier are separate and are not covered by this license.

BoneBridge is not affiliated with or endorsed by the Blender Foundation. The add-on is a regular Blender 4.2+ extension, and this repo claims no approval from the Blender Extensions platform.
