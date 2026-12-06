#!/usr/bin/env python3
"""Record the Teensy's USB serial output to a file (and the screen) for a while.

    python tools/serial_session.py --seconds 30 --out bench_results/setup/x.log
    python tools/serial_session.py --until "#sdcheck,result" --seconds 60 --out x.log
    python tools/serial_session.py --send "hello" --send "@2 sdtest" --seconds 20 --out x.log

--send TEXT sends a line right after connecting; "@N TEXT" sends it N seconds in.
Waits up to 20 s for the board to appear (e.g. right after an upload).
Exit code 0 if --until matched (or no --until), 1 if it timed out, 2 if no board.
Only one program can use the port: close the dashboard / monitors first.
"""
from __future__ import annotations

import argparse
import re
import sys
import time
from pathlib import Path

import serial
from serial.tools import list_ports

TEENSY_VID = 0x16C0


def find_port(wait_s: float) -> str | None:
    end = time.monotonic() + wait_s
    while True:
        ports = [p.device for p in list_ports.comports() if p.vid == TEENSY_VID]
        if ports:
            return ports[0]
        if time.monotonic() > end:
            return None
        time.sleep(0.3)


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port")
    ap.add_argument("--seconds", type=float, default=20)
    ap.add_argument("--until", help="regex: stop as soon as a line matches")
    ap.add_argument("--send", action="append", default=[])
    ap.add_argument("--out", required=True)
    args = ap.parse_args()

    out = Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    port = args.port or find_port(20)
    if not port:
        out.write_text("no Teensy serial port found\n")
        print("no Teensy serial port found")
        return 2
    sends = []
    for s in args.send:
        m = re.match(r"@(\d+(?:\.\d+)?)\s+(.*)", s)
        sends.append((float(m.group(1)), m.group(2)) if m else (0.0, s))
    until = re.compile(args.until) if args.until else None

    with out.open("w", encoding="utf-8", errors="replace") as log:
        for attempt in range(10):  # the port can be briefly busy right after enumeration
            try:
                link = serial.Serial(port, 115200, timeout=0.1)
                break
            except serial.SerialException as e:
                if attempt == 9:
                    log.write(f"could not open {port}: {e}\n")
                    print(f"could not open {port}: {e}")
                    return 2
                time.sleep(0.5)
        log.write(f"# port {port}, {time.strftime('%Y-%m-%d %H:%M:%S')}\n")
        start = time.monotonic()
        pending = sorted(sends)
        buf = b""
        matched = until is None
        while time.monotonic() - start < args.seconds:
            now = time.monotonic() - start
            while pending and pending[0][0] <= now:
                _, text = pending.pop(0)
                link.write((text + "\n").encode())
                log.write(f"> {text}\n")
                print(f"> {text}", flush=True)
            try:
                buf += link.read(4096)
            except serial.SerialException as e:
                log.write(f"# serial error: {e}\n")
                break
            while b"\n" in buf:
                raw, buf = buf.split(b"\n", 1)
                line = raw.decode(errors="replace").rstrip("\r")
                log.write(line + "\n")
                print(line, flush=True)
                if until and until.search(line):
                    matched = True
            if matched and until is not None and not pending:
                time.sleep(0.3)  # catch the lines right after the match
                buf += link.read(4096)
                for raw in buf.split(b"\n"):
                    if raw:
                        log.write(raw.decode(errors="replace").rstrip("\r") + "\n")
                break
        link.close()
    return 0 if matched else 1


if __name__ == "__main__":
    sys.exit(main())
