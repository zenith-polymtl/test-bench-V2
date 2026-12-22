#!/usr/bin/env python3
"""Builds and flashes both Teensys while both are plugged in.

    make flash-both                  (from the repo root)
    make flash-both ONLY=tcontrol    (one board)
    make flash-both ENVS=rf24_tx,rf24_rx   (other envs, in this order)

Builds tcontrol and tbench, then flashes them one at a time. For each, it asks you to press
the white button on THAT board: the loader then flashes the first board it sees in
bootloader mode, which is the one you pressed.

Choices: the button picks the board. Why: teensy_loader_cli cannot select a board by serial
number, and its soft reboot (what `pio run -t upload` uses) reboots whichever Teensy it finds
first, so with two boards plugged in it can flash the wrong one. Rejected: unplugging one
board at a time (slower, wears the connectors).
A monitor_both.py left running is fine: it reconnects to each board after its flash.
Check the boot line in the monitor ("hi from the control / sensor Teensy") to confirm each
board got the right firmware.
"""

import argparse
import glob
import json
import os
import subprocess
import sys
import time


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


def boards_in_bootloader():
    """Number of Teensys in their bootloader, or None if this OS is not supported.
    The bootloader is a USB HID device, so pyserial does not see it: read the USB tree."""
    if sys.platform == "darwin":
        out = subprocess.run(["ioreg", "-p", "IOUSB", "-l", "-w0"], capture_output=True,
                             text=True).stdout
        count, vendor = 0, None
        for line in out.splitlines():  # idVendor and idProduct are both in each device block
            if '"idVendor" = ' in line:
                vendor = int(line.rsplit("=", 1)[1])
            elif '"idProduct" = ' in line and int(line.rsplit("=", 1)[1]) == HALFKAY_PID:
                count += vendor in (None, TEENSY_VID)
        return count
    if sys.platform.startswith("linux"):
        count = 0
        for dev in glob.glob("/sys/bus/usb/devices/*/idProduct"):
            base = os.path.dirname(dev)
            try:
                vid = open(os.path.join(base, "idVendor")).read().strip()
                pid = open(dev).read().strip()
            except OSError:
                continue
            count += (vid, pid) == ("%04x" % TEENSY_VID, "%04x" % HALFKAY_PID)
        return count
    return None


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


def platformio_core_dir():
    out = subprocess.run(["pio", "system", "info", "--json-output"], check=True,
                         capture_output=True, text=True).stdout
    return json.loads(out)["core_dir"]["value"]


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--envs", default=DEFAULT_ENVS,
                        help="comma-separated envs, flashed in this order "
                             "(e.g. rf24_tx,rf24_rx); default: %(default)s")
    parser.add_argument("--only", help="flash a single env")
    args = parser.parse_args()
    labels = dict(BOARDS)
    envs_wanted = [args.only] if args.only else [e for e in args.envs.split(",") if e]
    boards = [(env, labels.get(env, "board that should run " + env)) for env in envs_wanted]

    envs = [arg for env, _ in boards for arg in ("-e", env)]
    print("== Building %s" % ", ".join(env for env, _ in boards))
    if subprocess.run(["pio", "run", *envs], cwd=FIRMWARE_DIR).returncode != 0:
        sys.exit("Build failed: nothing flashed.")

    loader = os.path.join(platformio_core_dir(), "packages", "tool-teensy", "teensy_loader_cli")
    if not os.path.exists(loader):
        sys.exit("teensy_loader_cli not found at %s (run `pio run -e tcontrol -t upload` "
                 "once with a single board to install it)." % loader)

    if boards_in_bootloader():
        print("\n!! A Teensy is ALREADY in its bootloader: it will get %s without any button "
              "press. Ctrl+C now if that is not the %s board." % boards[0])
    for env, label in boards:
        hex_path = os.path.join(FIRMWARE_DIR, ".pio", "build", env, "firmware.hex")
        print("\n== %s: press the white button on the %s now..." % (env, label if " " in label else label + " Teensy"))
        result = subprocess.run([loader, "-mmcu=" + MCU, "-w", "-v", hex_path])
        if result.returncode != 0:
            sys.exit("Flashing %s failed." % env)
        print("== %s flashed, waiting for the board to reboot..." % env)
        wait_for_reboot()

    print("\nDone. Check the 'hi from ...' line of each board in the monitor.")


if __name__ == "__main__":
    main()
