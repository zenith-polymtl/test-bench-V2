#!/usr/bin/env python3
"""Builds and flashes both Teensys while both are plugged in.

    make flash-both                  (from the repo root)
    make flash-both ONLY=tcontrol    (one board)
    make flash-both ENVS=rf24_tx,rf24_rx   (other envs, in this order)
    make flash-both BOARDS=tcontrol=20366940,tbench=20365670   (no buttons, see below)

Builds the envs, then flashes them one at a time.

Picking the board:
- With BOARDS (env=USB serial number, from `pio device list`, "SER=..."): fully automatic.
  The script opens THAT board's serial port at 134 baud, which makes the Teensy core reboot
  it into its bootloader (cores/teensy4/usb.c, CDC SET_LINE_CODING == 134), then flashes
  it. Only that board is in its bootloader, so it is the one flashed.
- Without: it asks you to press the white button on the right board.

Choices: target by serial number through the 134-baud reboot. Why: teensy_loader_cli
cannot select a board, and its soft reboot (what `pio run -t upload` uses) reboots
whichever Teensy it finds first, so with two boards plugged in it can flash the wrong one.
Rejected: unplugging one board at a time (slow, wears connectors); buttons only (kept as
the fallback, but needs a person at the bench and is easy to get in the wrong order).
A monitor_both.py left running is fine: it reconnects to each board after its flash.
"""

import argparse
import glob
import json
import os
import subprocess
import sys
import time

try:
    from serial.tools import list_ports
    import serial
except ImportError:
    sys.exit("pyserial not found: run this with PlatformIO's Python (make flash-both).")


FIRMWARE_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
MCU = "imxrt1062"  # Teensy 4.1, as PlatformIO passes it
BOARDS = [  # (PlatformIO env, what to tell the user)
    ("tcontrol", "CONTROL"),
    ("tbench", "SENSOR"),
]
DEFAULT_ENVS = "tcontrol,tbench"


TEENSY_VID = 0x16C0
HALFKAY_PID = 0x0478  # a Teensy in its bootloader (HalfKay), ready to be flashed
REBOOT_TIMEOUT_S = 15.0
SERIAL_X10_BELOW = 10000000  # Teensy core rule, see serials_in_bootloader()


def serials_in_bootloader():
    """USB serial numbers (as `pio device list` shows them) of the Teensys in their bootloader,
    or None if this OS is not supported. The bootloader is a USB HID device, so pyserial does
    not see it: read the USB tree. It reports the serial in hex, divided by 10 (HalfKay
    "001F1357" is the board "20365670")."""
    devices = []  # one dict of properties per USB device
    if sys.platform == "darwin":
        out = subprocess.run(["ioreg", "-p", "IOUSB", "-l", "-w0"], capture_output=True,
                             text=True).stdout
        # Properties are listed in no fixed order inside each "+-o" device block, so read the
        # whole block before deciding (idProduct can come before idVendor).
        for line in out.splitlines():
            if "+-o " in line:
                devices.append({})
            elif devices and '" = ' in line:
                key, _, value = line.strip(" |").partition(" = ")
                devices[-1][key.strip('"')] = value.strip('"')
        found = [d for d in devices if d.get("idVendor") == str(TEENSY_VID)
                 and d.get("idProduct") == str(HALFKAY_PID)]
    elif sys.platform.startswith("linux"):
        found = []
        for dev in glob.glob("/sys/bus/usb/devices/*/idProduct"):
            base = os.path.dirname(dev)
            try:
                vid = open(os.path.join(base, "idVendor")).read().strip()
                pid = open(dev).read().strip()
            except OSError:
                continue
            if (vid, pid) != ("%04x" % TEENSY_VID, "%04x" % HALFKAY_PID):
                continue
            try:  # count the board even if it reports no serial number
                ser = open(os.path.join(base, "serial")).read().strip()
            except OSError:
                ser = ""
            found.append({"USB Serial Number": ser})
    else:
        return None
    serials = []
    for d in found:
        try:
            n = int(d.get("USB Serial Number", ""), 16)
        except ValueError:
            serials.append("?")
            continue
        # The Teensy core shows serials below 10,000,000 times 10 (cores/teensy4/usb_desc.c,
        # usb_init_serialnumber), so the bootloader's number is the same divided by 10.
        serials.append(str(n * 10 if n < SERIAL_X10_BELOW else n))
    return serials


def boards_in_bootloader():
    """Number of Teensys in their bootloader, or None if this OS is not supported."""
    serials = serials_in_bootloader()
    return None if serials is None else len(serials)


def wait_for_reboot():
    """Waits until no Teensy is left in its bootloader, i.e. the board just flashed is
    running again. Without this, the next `teensy_loader_cli -w` finds the bootloader of the
    board just flashed, still visible while it reboots, and writes the NEXT firmware onto it
    (seen on the bench: "error writing to Teensy" halfway through)."""
    if boards_in_bootloader() is None:
        time.sleep(3.0)  # unknown OS: a fixed wait, longer than a Teensy reboot
        return
    deadline = time.monotonic() + REBOOT_TIMEOUT_S
    while boards_in_bootloader() > 0:
        if time.monotonic() > deadline:
            sys.exit("A board is still in its bootloader after flashing. Stopping so the "
                     "next firmware cannot land on it.")
        time.sleep(0.2)
    time.sleep(0.5)  # margin for the USB re-enumeration


TEENSY_SERIAL_PID = 0x0483  # USB type "Serial": a board running this project's firmware
REBOOT_BAUD = 134            # Teensy core: this baud rate reboots into the bootloader
ENTER_BOOTLOADER_TIMEOUT_S = 5.0


def port_of(serial_number):
    for p in list_ports.comports():
        if p.vid == TEENSY_VID and p.pid == TEENSY_SERIAL_PID and p.serial_number == serial_number:
            return p.device
    return None


def reboot_into_bootloader(serial_number):
    """Sends the board with this USB serial number (and only it) into its bootloader."""
    if boards_in_bootloader():
        sys.exit("A Teensy is already in its bootloader: refusing to flash, it could be the "
                 "wrong one. Reset it (or unplug it) and try again.")
    port = port_of(serial_number)
    if port is None:
        sys.exit("Board %s not found in USB serial mode (`pio device list`)." % serial_number)
    try:
        serial.Serial(port, REBOOT_BAUD).close()
    except serial.SerialException:
        pass  # the board may vanish while the port closes: it is rebooting, as wanted
    deadline = time.monotonic() + ENTER_BOOTLOADER_TIMEOUT_S
    while not boards_in_bootloader():
        if time.monotonic() > deadline:
            sys.exit("Board %s did not enter its bootloader (firmware without USB serial?). "
                     "Use the button instead (run without BOARDS)." % serial_number)
        time.sleep(0.1)
    if serials_in_bootloader() != [serial_number]:  # never flash a board we did not pick
        sys.exit("Expected only %s in its bootloader, found %s: stopping."
                 % (serial_number, serials_in_bootloader()))


def platformio_core_dir():
    out = subprocess.run(["pio", "system", "info", "--json-output"], check=True,
                         capture_output=True, text=True).stdout
    return json.loads(out)["core_dir"]["value"]


def loader_path():
    loader = os.path.join(platformio_core_dir(), "packages", "tool-teensy", "teensy_loader_cli")
    if not os.path.exists(loader):
        sys.exit("teensy_loader_cli not found at %s (run `pio run -e tcontrol -t upload` "
                 "once with a single board to install it)." % loader)
    return loader


def hex_of(env):
    return os.path.join(FIRMWARE_DIR, ".pio", "build", env, "firmware.hex")


def flash(env, serial_numbers):
    """Builds `env` once and flashes it on each board, picked by USB serial number."""
    print("== Building %s" % env)
    if subprocess.run(["pio", "run", "-e", env], cwd=FIRMWARE_DIR).returncode != 0:
        sys.exit("Build failed: nothing flashed.")
    loader = loader_path()
    for serial_number in serial_numbers:
        print("== %s: rebooting board %s into its bootloader..." % (env, serial_number))
        reboot_into_bootloader(serial_number)
        if subprocess.run([loader, "-mmcu=" + MCU, "-w", "-v", hex_of(env)]).returncode != 0:
            sys.exit("Flashing %s on %s failed." % (env, serial_number))
        wait_for_reboot()


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--envs", default=DEFAULT_ENVS,
                        help="comma-separated envs, flashed in this order "
                             "(e.g. rf24_tx,rf24_rx); default: %(default)s")
    parser.add_argument("--only", help="flash a single env")
    parser.add_argument("--boards", default="",
                        help="env=SERIAL pairs, e.g. tcontrol=20366940,tbench=20365670: "
                             "flash each env on that board without any button")
    args = parser.parse_args()
    targets = dict(pair.split("=", 1) for pair in args.boards.split(",") if "=" in pair)
    labels = dict(BOARDS)
    envs_wanted = [args.only] if args.only else [e for e in args.envs.split(",") if e]
    boards = [(env, labels.get(env, "board that should run " + env)) for env in envs_wanted]

    envs = [arg for env, _ in boards for arg in ("-e", env)]
    print("== Building %s" % ", ".join(env for env, _ in boards))
    if subprocess.run(["pio", "run", *envs], cwd=FIRMWARE_DIR).returncode != 0:
        sys.exit("Build failed: nothing flashed.")

    loader = loader_path()

    if boards_in_bootloader() and boards[0][0] not in targets:
        print("\n!! A Teensy is ALREADY in its bootloader: it will get %s without any button "
              "press. Ctrl+C now if that is not the %s board." % boards[0])
    for env, label in boards:
        hex_path = hex_of(env)
        if env in targets:
            print("\n== %s: rebooting board %s into its bootloader..." % (env, targets[env]))
            reboot_into_bootloader(targets[env])
        else:
            print("\n== %s: press the white button on the %s now..."
                  % (env, label if " " in label else label + " Teensy"))
        result = subprocess.run([loader, "-mmcu=" + MCU, "-w", "-v", hex_path])
        if result.returncode != 0:
            sys.exit("Flashing %s failed." % env)
        print("== %s flashed, waiting for the board to reboot..." % env)
        wait_for_reboot()

    print("\nDone. Check the 'hi from ...' line of each board in the monitor.")


if __name__ == "__main__":
    main()
