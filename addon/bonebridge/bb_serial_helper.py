"""Serial reader process for the BoneBridge add-on.

The add-on starts this file in a separate Python process, so Blender never
blocks on a serial port and no thread runs inside Blender. The helper prints
plain text lines to stdout:

    OPEN                  the port is open
    DATA w,x,y,z          one sample line, without its newline
    RESULT good sensors sent   a probe result, then the process exits
    ERR text              a serial error, then the process exits

Usage:
    python bb_serial_helper.py --pyserial DIR MODE PORT [BAUD]
MODE is stream, probe or preview.
"""

import math
import os
import sys
import time

BAUD_RATE = 115200
AUTO_EMPTY_TIMEOUT = 0.6
AUTO_READ_TIMEOUT = 2.0
AUTO_MIN_LINES = 2
AUTO_ENOUGH_LINES = 3
AUTO_PORT_TRIES = 2
MAX_QUAT = 1.05
MAX_SENSORS = 2


def parse_line(line):
    """Return the floats on a serial line, or None when it is not a sample."""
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


def emit(text):
    """Write one protocol line and flush it at once.

    A broken pipe means Blender closed the add-on, so the helper stops.
    """
    try:
        sys.stdout.write(text.replace('\r', ' ').replace('\n', ' ') + '\n')
        sys.stdout.flush()
    except Exception:
        os._exit(0)


def probe_port(serial, device, baud, timeout=AUTO_READ_TIMEOUT):
    """Look for samples on one port and report what it sends.

    Returns (lines, sensors, sent_bytes). A port that sends no bytes is left
    after AUTO_EMPTY_TIMEOUT seconds, so a port from another device costs one
    short look and never holds the board back.
    """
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


def run_probe(serial, device, baud, tries):
    """Try a port a few times, then print the RESULT line."""
    good, sensors, sent = 0, 0, False
    for _ in range(max(1, tries)):
        count, seen, wrote = probe_port(serial, device, baud)
        sent = sent or wrote
        if count >= AUTO_MIN_LINES:
            good, sensors = count, seen
            break
        if wrote:
            # Bytes but no quaternion line, so it is not a board
            break
        if tries > 1:
            time.sleep(0.4)
    emit(f"RESULT {good} {sensors} {1 if sent else 0}")


def run_stream(serial, device, baud):
    """Print one DATA line per serial line until the port fails."""
    connection = None
    try:
        connection = serial.Serial(device, baud, timeout=0.1)
        emit("OPEN")
        while True:
            raw = connection.readline()
            if not raw:
                continue
            line = raw.decode('utf-8', errors='ignore').strip()
            if not line:
                continue
            emit("DATA " + line)
    except Exception as e:
        emit("ERR " + str(e))
    finally:
        try:
            if connection is not None and connection.is_open:
                connection.close()
        except Exception:
            pass


def main(argv):
    module_dir = ""
    args = []
    index = 0
    while index < len(argv):
        if argv[index] == "--pyserial" and index + 1 < len(argv):
            module_dir = argv[index + 1]
            index += 2
            continue
        args.append(argv[index])
        index += 1
    if module_dir:
        sys.path.insert(0, module_dir)
    if len(args) < 2:
        emit("ERR helper arguments are missing")
        return 1
    mode = args[0]
    device = args[1]
    try:
        baud = int(args[2]) if len(args) > 2 else BAUD_RATE
    except ValueError:
        baud = BAUD_RATE
    try:
        import serial
    except ImportError:
        emit("ERR pyserial is missing")
        return 1
    if mode == "stream":
        run_stream(serial, device, baud)
    elif mode == "probe":
        run_probe(serial, device, baud, 1)
    elif mode == "preview":
        run_probe(serial, device, baud, AUTO_PORT_TRIES + 2)
    else:
        emit("ERR unknown mode")
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
