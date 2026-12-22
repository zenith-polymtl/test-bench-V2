#!/usr/bin/env python3
"""Measures the nRF24 link between two Teensys, in both directions, at every PA level.

    make link-matrix                         (from the repo root, both boards plugged in)
    make link-matrix LINK_ARGS="--channels 76,78 --seconds 10"

Flashes the RF24 reference test (env rf24_rx, tools/rf24_check) on both boards by USB serial
number (no button), then drives it over USB:
  1. Noise baseline: each board scans channels 0..83 while the other is powered down.
  2. For each channel and PA level, board A sends to board B, then B to A, at 20 Hz.
Prints one table and saves it in firmware/logs/matrix-<date>.txt.

Reading the table:
  - delivered = packets the receiver decoded / packets sent: the forward direction.
  - acked     = acks the sender got back / packets sent: needs both directions to work.
  - carrier   = % of the receiver's RPD samples at >= -64 dBm. The sender is on air ~5-10%
                of the time when no ack comes back, so ~5-10% means the receiver hears
                nearly every try: the signal is strong, so 0 delivered then means it is
                corrupted, not too weak.

Choices: one firmware on both boards, set over USB. Why: a sweep needs ~16 configurations;
rebuilding and reflashing both boards for each would take ~15 min and wear the flash.
Rejected: compile-time knobs only (kept for manual runs, RF24_TEST).
"""

import argparse
import datetime
import os
import sys
import threading
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import flash_both  # noqa: E402  (same folder; also checks that pyserial is available)
from serial.tools import list_ports  # noqa: E402
import serial  # noqa: E402

ENV = "rf24_rx"  # boots as a receiver: no RF until the script says so
PA_LEVELS = ["min", "low", "high", "max"]
WARMUP_S = 1.5        # after a change, before the counters are read back
PORT_TIMEOUT_S = 15.0
SCAN_TIMEOUT_S = 8.0  # one sweep is 84 x 20 ms


class Board:
    """One Teensy running rf24_check: sends commands, keeps the latest report lines."""

    def __init__(self, serial_number):
        self.serial_number = serial_number
        self.port = None
        self.lines = []
        self.lock = threading.Lock()

    def open(self):
        deadline = time.monotonic() + PORT_TIMEOUT_S
        while flash_both.port_of(self.serial_number) is None:
            if time.monotonic() > deadline:
                sys.exit("Board %s did not come back after flashing." % self.serial_number)
            time.sleep(0.2)
        time.sleep(0.5)
        self.port = serial.Serial(flash_both.port_of(self.serial_number), 115200, timeout=0.1)
        threading.Thread(target=self._read, daemon=True).start()

    def _read(self):
        buf = b""
        while True:
            try:
                buf += self.port.read(512)
            except serial.SerialException:
                return
            while b"\n" in buf:
                line, buf = buf.split(b"\n", 1)
                with self.lock:
                    self.lines.append(line.decode(errors="replace").strip())

    def send(self, command):
        with self.lock:
            self.lines.clear()
        self.port.write((command + "\n").encode())
        self.wait_for("CFG" if command != "scan" else "SCAN",
                      SCAN_TIMEOUT_S if command == "scan" else 2.0)

    def wait_for(self, prefix, timeout_s):
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            line = self.last(prefix)
            if line:
                return line
            time.sleep(0.05)
        sys.exit("Board %s: no '%s' reply (is it running rf24_check?)"
                 % (self.serial_number, prefix))

    def last(self, needle):
        with self.lock:
            for line in reversed(self.lines):
                if needle in line:
                    return line
        return None


def number_before(line, word):
    """The integer just before `word` in a report line ("12 sent" -> 12)."""
    head = line.split(" " + word)[0]
    return int(head.split()[-1])


def carrier_pct(rx_line):
    tail = rx_line.split("carrier seen ")[1]
    hits, samples = int(tail.split(" / ")[0]), int(tail.split(" / ")[1].split()[0])
    return 100.0 * hits / max(samples, 1)


def scan(board, other):
    other.send("off")
    board.send("rx")
    board.send("scan")
    values = [int(v) for v in board.last("SCAN").split(":", 1)[1].split()]
    return values


def measure(tx, rx, channel, pa, seconds):
    for b in (tx, rx):
        b.send("ch %d" % channel)
        b.send("pa " + pa)
    rx.send("rx")
    tx.send("tx")  # resets both counters (rx was reset by its own command just before)
    time.sleep(WARMUP_S + seconds)
    tx_line = tx.last(" TX ")
    rx_line = rx.last(" RX ")
    sent = number_before(tx_line, "sent")
    acked = number_before(tx_line, "acked")
    received = number_before(rx_line, "received")
    carrier = [carrier_pct(l) for l in rx.lines[-int(seconds):] if " RX " in l]
    return sent, received, acked, sum(carrier) / max(len(carrier), 1)


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--boards", help="the two USB serial numbers, A,B (default: the two "
                                         "Teensys plugged in)")
    parser.add_argument("--channels", default="76", help="comma-separated, 1..81")
    parser.add_argument("--pa", default=",".join(PA_LEVELS), help="subset of min,low,high,max")
    parser.add_argument("--seconds", type=float, default=8.0, help="per measurement")
    parser.add_argument("--no-flash", action="store_true",
                        help="the boards already run rf24_check")
    args = parser.parse_args()

    if args.boards:
        serials = args.boards.split(",")
    else:
        serials = sorted(p.serial_number for p in list_ports.comports()
                         if p.vid == flash_both.TEENSY_VID
                         and p.pid == flash_both.TEENSY_SERIAL_PID)
    if len(serials) != 2:
        sys.exit("Need exactly two Teensys in USB serial mode, found %s. Plug both in (a board "
                 "missing here may sit on a charge-only cable or port)." % (serials or "none"))
    channels = [int(c) for c in args.channels.split(",")]

    if not args.no_flash:
        flash_both.flash(ENV, serials)

    boards = [Board(s) for s in serials]
    for b in boards:
        b.open()
    a, b = boards
    out = []

    def say(text=""):
        print(text)
        out.append(text)

    say("nRF24 link matrix, %s. A = %s, B = %s"
        % (datetime.datetime.now().strftime("%Y-%m-%d %H:%M"), a.serial_number, b.serial_number))
    say("\nNoise baseline (%% of time >= -64 dBm, other board powered down):")
    for board, other in ((a, b), (b, a)):
        values = scan(board, other)
        busy = [c for c, v in enumerate(values) if v > 2]
        say("  %s: channels %s -> %s; busy (>2%%): %s"
            % (board.serial_number, ",".join(map(str, channels)),
               ",".join(str(values[c]) for c in channels), busy or "none"))

    say("\n%-8s %-4s %-5s %6s %10s %8s %8s" % ("dir", "ch", "pa", "sent", "delivered",
                                               "acked", "carrier"))
    for channel in channels:
        for pa in args.pa.split(","):
            for tx, rx, label in ((a, b, "A->B"), (b, a, "B->A")):
                sent, received, acked, carrier = measure(tx, rx, channel, pa, args.seconds)
                say("%-8s %-4d %-5s %6d %9.1f%% %7.1f%% %7.1f%%"
                    % (label, channel, pa, sent, 100.0 * received / max(sent, 1),
                       100.0 * acked / max(sent, 1), carrier))
    for board in boards:
        board.send("rx")

    os.makedirs(os.path.join(flash_both.FIRMWARE_DIR, "logs"), exist_ok=True)
    path = os.path.join(flash_both.FIRMWARE_DIR, "logs",
                        "matrix-%s.txt" % datetime.datetime.now().strftime("%Y%m%d-%H%M%S"))
    with open(path, "w") as f:
        f.write("\n".join(out) + "\n")
    print("\nSaved to %s" % os.path.relpath(path))


if __name__ == "__main__":
    main()
