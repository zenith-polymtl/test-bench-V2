#!/usr/bin/env python3
"""Reads the debug log of every Teensy plugged in over USB, in ONE terminal.

    make monitor-both                (from the repo root)

Each line is prefixed with the PC time and the board it came from:

    12:04:01.250 [CTRL ] [1300 ms] INFO  handshake: searching, 20 sent, 0 acked (1 s)
    12:04:01.480 [BENCH] [1300 ms] INFO  waiting for CMD_START (1 s)

- Boards are told apart by their USB serial number. Their name (CTRL / BENCH) is learned
  from the boot line "hi from the control / sensor Teensy"; until then a board shows as its
  serial number. `--name 20366940=CTRL` sets a name from the start.
- Survives a flash: a board that disappears is reopened as soon as it comes back.
- Everything also goes to firmware/logs/<date-time>.log, and firmware/logs/latest.log points
  to the current run, so the log can be read or shared without screenshots.

Choices: one reader thread per board feeding one printer, so lines from the two boards are
merged in arrival order and never interleaved mid-line. Rejected: two `pio device monitor`
windows (no common clock to compare the boards, must be closed before every flash).
Needs only pyserial, which PlatformIO ships (the Makefile runs this with its Python).
"""

import argparse
import datetime
import os
import queue
import re
import sys
import threading
import time

try:
    import serial
    from serial.tools import list_ports
except ImportError:
    sys.exit("pyserial not found: run this with PlatformIO's Python (make monitor-both).")

TEENSY_VID = 0x16C0
TEENSY_SERIAL_PIDS = {0x0483}  # USB type "Serial" (the one this firmware uses)
RESCAN_PERIOD_S = 0.5
LOG_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "logs")

# Boot line of each firmware -> short name shown in the prefix.
HELLO_NAMES = [
    (re.compile(r"hi from the control Teensy"), "CTRL"),
    (re.compile(r"hi from the sensor Teensy"), "BENCH"),
    (re.compile(r"hi from rf24_check TX"), "TX"),   # tools/rf24_check
    (re.compile(r"hi from rf24_check RX"), "RX"),
]

COLORS = {"CTRL": "\033[36m", "BENCH": "\033[33m", "TX": "\033[36m", "RX": "\033[33m"}
RESET = "\033[0m"


def reader(port, serial_number, out, stop):
    """Reads one board until it disappears (unplugged, or rebooting into the bootloader)."""
    connected = False
    try:
        with serial.Serial(port, 115200, timeout=0.2) as link:
            connected = True
            out.put((serial_number, None, "--- connected on %s" % port))
            pending = b""
            while not stop.is_set():
                chunk = link.read(4096)
                if not chunk:
                    continue
                pending += chunk
                *lines, pending = pending.split(b"\n")
                for raw in lines:
                    out.put((serial_number, raw.rstrip(b"\r").decode(errors="replace"), None))
    except (serial.SerialException, OSError):
        pass  # the port went away: the scanner reopens it when it comes back
    if connected:  # a port that never opened (still enumerating) is retried silently
        out.put((serial_number, None, "--- disconnected"))


def teensy_ports():
    """{serial number: port} of every Teensy currently in USB serial mode."""
    found = {}
    for p in list_ports.comports():
        if p.vid == TEENSY_VID and p.pid in TEENSY_SERIAL_PIDS:
            found[p.serial_number or p.device] = p.device
    return found


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--name", action="append", default=[], metavar="SERIAL=NAME",
                        help="name a board from the start, e.g. 20366940=CTRL")
    parser.add_argument("--no-color", action="store_true")
    args = parser.parse_args()

    names = {}
    for item in args.name:
        serial_number, _, name = item.partition("=")
        names[serial_number] = name
    use_color = sys.stdout.isatty() and not args.no_color

    os.makedirs(LOG_DIR, exist_ok=True)
    log_path = os.path.join(LOG_DIR, datetime.datetime.now().strftime("%Y%m%d-%H%M%S.log"))
    latest = os.path.join(LOG_DIR, "latest.log")
    log_file = open(log_path, "w", buffering=1)  # line-buffered: readable while running
    try:
        if os.path.lexists(latest):
            os.remove(latest)
        os.symlink(os.path.basename(log_path), latest)
    except OSError:
        pass
    print("Logging to %s  (Ctrl+C to quit)" % os.path.relpath(log_path))

    out = queue.Queue()
    stop = threading.Event()
    readers = {}  # serial number -> thread
    last_scan = 0.0

    try:
        while True:
            now = time.monotonic()
            if now - last_scan >= RESCAN_PERIOD_S:
                last_scan = now
                for serial_number, port in teensy_ports().items():
                    thread = readers.get(serial_number)
                    if thread is None or not thread.is_alive():
                        thread = threading.Thread(target=reader, daemon=True,
                                                  args=(port, serial_number, out, stop))
                        readers[serial_number] = thread
                        thread.start()
            try:
                serial_number, line, event = out.get(timeout=0.1)
            except queue.Empty:
                continue

            if line is not None:
                for pattern, name in HELLO_NAMES:
                    if pattern.search(line) and names.get(serial_number) != name:
                        names[serial_number] = name
                        # In the log too: which physical board runs which firmware.
                        out.put((serial_number, None, "--- board %s is %s"
                                 % (serial_number, name)))
            name = names.get(serial_number, serial_number)
            stamp = datetime.datetime.now().strftime("%H:%M:%S.%f")[:-3]
            text = line if line is not None else event
            plain = "%s [%-5s] %s" % (stamp, name, text)
            log_file.write(plain + "\n")
            if use_color and name in COLORS:
                print("%s %s[%-5s]%s %s" % (stamp, COLORS[name], name, RESET, text), flush=True)
            else:
                print(plain, flush=True)
    except KeyboardInterrupt:
        pass
    finally:
        stop.set()
        log_file.close()
        print("\nLog saved to %s" % os.path.relpath(log_path))


if __name__ == "__main__":
    main()
