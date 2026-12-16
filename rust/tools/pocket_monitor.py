"""Terminal view of what the RadioMaster Pocket sends, as received by the XR1 Nano.

    double-click tools/pocket_monitor.bat     (or: python tools/pocket_monitor.py [--port COM3])

Needs the test bench (or radio lab) firmware on the Teensy and XR1 B (pins 0/1)
bound to the Pocket. Close the test bench window first: only one program can use
the Teensy's serial port at a time.

Shows every channel live (us + a bar), the link quality, and a list of the last
switch/stick changes. Every frame is also saved to
bench_results/pocket/<date-time>/channels.csv. Ctrl+C to quit.

--plain prints one line per change instead of redrawing the screen (good for
copying into notes).
"""
from __future__ import annotations

import argparse
import os
import sys
import time
from collections import deque
from datetime import datetime
from pathlib import Path

import serial
from serial.tools import list_ports

sys.path.insert(0, str(Path(__file__).resolve().parent))
from radio_lab_model import CHANNEL_NAMES, US_MAX, US_MIN, LabState  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
TEENSY_VID = 0x16C0
NAMES = ["roll (ail)", "pitch (ele)", "throttle", "yaw (rud)"] + [n for n in CHANNEL_NAMES[4:]]
BAR = 30


def find_port(wanted: str | None) -> str:
    if wanted:
        return wanted
    ports = [p.device for p in list_ports.comports() if p.vid == TEENSY_VID]
    if not ports:
        raise SystemExit("No Teensy found. Plug it in (and close the test bench window if it's open).")
    return ports[0]


def bar(us: int) -> str:
    frac = max(0.0, min(1.0, (us - US_MIN) / (US_MAX - US_MIN)))
    pos = round(frac * (BAR - 1))
    cells = ["-"] * BAR
    cells[BAR // 2] = "|"
    cells[pos] = "#"
    return "[" + "".join(cells) + "]"


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port")
    ap.add_argument("--plain", action="store_true", help="one line per change, no screen redraw")
    ap.add_argument("--keep-tx", action="store_true",
                    help="leave the Teensy's RC output to XR1 A on (default: turn it off so only the Pocket flies)")
    args = ap.parse_args()
    if os.name == "nt":
        os.system("")  # turns on ANSI cursor codes in the Windows console

    port = find_port(args.port)
    try:
        link = serial.Serial(port, 115200, timeout=0.05)
    except serial.SerialException as e:
        raise SystemExit(f"Can't open {port}: {e}\nClose the test bench / dashboard / serial monitor first.")
    out_dir = ROOT / "bench_results" / "pocket" / datetime.now().strftime("%Y%m%d-%H%M%S")
    out_dir.mkdir(parents=True, exist_ok=True)
    csv = (out_dir / "channels.csv").open("w", encoding="utf-8")
    csv.write("time,rx_age_ms," + ",".join(f"ch{i}" for i in range(1, 13)) + "\n")

    st = LabState()
    events: deque = deque(maxlen=10)
    last: list[int] | None = None
    buf = b""
    hello_at = 0.0
    told_tx = False
    last_draw = 0.0
    print(f"Connecting to {port}... (Ctrl+C to quit)")
    try:
        while True:
            now = time.monotonic()
            if not st.hello and now - hello_at > 1.0:
                hello_at = now
                link.write(b"hello\n")
            if st.hello and not told_tx and not args.keep_tx:
                told_tx = True
                link.write(b"tx off\n")  # the Teensy stops driving XR1 A
            buf += link.read(4096)
            while b"\n" in buf:
                raw, buf = buf.split(b"\n", 1)
                line = raw.decode(errors="replace").strip()
                st.handle(line, now)
                if line.startswith("#hello"):
                    if not line.startswith(("#hello,test_bench", "#hello,radio_lab")):
                        raise SystemExit(f"The Teensy runs other firmware ({line}). Upload the test bench "
                                         "firmware from the test bench window first.")
                if line.startswith("#rx,") and st.rx_age_ms >= 0:
                    stamp = datetime.now().strftime("%H:%M:%S.%f")[:-3]
                    csv.write(f"{stamp},{st.rx_age_ms}," + ",".join(map(str, st.rx_us)) + "\n")
                    cur = st.rx_us[:10]
                    if last is not None:
                        moved = [f"{NAMES[i].split()[0]} {last[i]}->{cur[i]}" for i in range(10)
                                 if abs(cur[i] - last[i]) > 15]
                        if moved:
                            events.append(f"{stamp}  " + ", ".join(moved))
                            if args.plain:
                                print(events[-1], flush=True)
                    if last is None or any(abs(a - b) > 15 for a, b in zip(cur, last)):
                        last = cur
            if not args.plain and now - last_draw > 0.1:
                last_draw = now
                draw(st, events, now, port, out_dir)
    except KeyboardInterrupt:
        pass
    finally:
        csv.close()
        if not args.keep_tx and st.hello:
            try:
                link.write(b"tx on\n")
            except serial.SerialException:
                pass
        link.close()
        print(f"\nSaved every frame to {out_dir / 'channels.csv'}")


def draw(st: LabState, events, now: float, port: str, out_dir: Path):
    fresh = st.rx_at and now - st.rx_at < 1.0 and 0 <= st.rx_age_ms < 500
    lk = st.link if now - st.link_at < 2 else {}
    lines = [f"RadioMaster Pocket -> XR1 Nano (B, pins 0/1) -> Teensy ({port})    Ctrl+C to quit", ""]
    if not st.hello:
        lines.append("waiting for the test bench firmware to answer...")
    elif not fresh:
        lines.append("NO RC FRAMES from XR1 B: is the Pocket on and bound? (B's LED should be solid)")
    else:
        lq = f"uplink LQ {lk.get('up_lq')}%   RSSI {lk.get('up_rssi1')} dBm   SNR {lk.get('up_snr')} dB" if lk else ""
        lines.append(f"LINKED   last frame {st.rx_age_ms} ms ago   {lq}")
    lines.append("")
    for i in range(12):
        us = st.rx_us[i] if fresh else 0
        name = NAMES[i] if i < len(NAMES) else f"ch{i + 1}"
        lines.append(f" ch{i + 1:<2} {name:<12} {us:5d} us  {bar(us) if fresh else ''}")
    lines.append("")
    lines.append("last changes:")
    lines += [f"  {e}" for e in list(events)[-8:]] or ["  (move a stick or flip a switch)"]
    lines.append("")
    lines.append(f"saving every frame to {out_dir / 'channels.csv'}")
    sys.stdout.write("\x1b[H\x1b[J" + "\n".join(lines) + "\n")
    sys.stdout.flush()


if __name__ == "__main__":
    main()
