"""Read-only MAVLink round-trip check from the ground-side ELRS serial endpoint.
Requires pymavlink and pyserial. Load bench_radio on Teensy first.
This tool never sends RC overrides, parameter writes, or arm commands.
"""
import argparse
import datetime as dt
import json
import time
from pathlib import Path


def check_link(port, seconds=15, target=1, component=1):
    from pymavlink.dialects.v20 import common as mav
    encoder = mav.MAVLink(port, srcSystem=255, srcComponent=190)
    parser = mav.MAVLink(None)
    parser.robust_parsing = True
    start = time.monotonic()
    next_request = start
    pending = None
    sent = 0
    replies = []
    heartbeats = 0
    bad = 0
    while time.monotonic() - start < seconds:
        now = time.monotonic()
        if now >= next_request:
            name = [b"radio.baud", b"radio.sysid"][sent % 2]
            encoder.heartbeat_send(mav.MAV_TYPE_GCS, mav.MAV_AUTOPILOT_INVALID, 0, 0, 0)
            encoder.param_request_read_send(target, component, name, -1)
            pending = (name.decode(), now)
            sent += 1
            next_request = now + 2
        for byte in port.read(512):
            msg = parser.parse_char(bytes([byte]))
            if msg is None:
                continue
            if msg.get_type() == "BAD_DATA":
                bad += 1
                continue
            if msg.get_srcSystem() != target or msg.get_srcComponent() != component:
                continue
            if msg.get_type() == "HEARTBEAT":
                heartbeats += 1
            if msg.get_type() == "PARAM_VALUE" and pending:
                name = msg.param_id
                if isinstance(name, bytes):
                    name = name.decode("ascii", errors="replace")
                if name.rstrip("\0") == pending[0]:
                    replies.append({"parameter": name, "value": msg.param_value,
                                    "round_trip_ms": (time.monotonic() - pending[1]) * 1000})
                    pending = None
        time.sleep(0.005)
    passed = heartbeats > 0 and len(replies) >= 3 and {r["parameter"] for r in replies} == {"radio.baud", "radio.sysid"}
    return {"verdict": "PASS" if passed else "FAIL", "requests": sent,
            "matching_replies": replies, "heartbeats": heartbeats, "bad_frames": bad,
            "scope": "Ground endpoint to configured MAVLink peer round trips; RF path must be physically verified. No actuator commands sent."}


def main():
    import serial
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--port", required=True, help="ground-side external ELRS TX COM port, NOT Teensy USB CDC")
    ap.add_argument("--seconds", type=float, default=15)
    ap.add_argument("--target", type=int, default=1)
    ap.add_argument("--component", type=int, default=1)
    args = ap.parse_args()
    if args.seconds < 6 or not 1 <= args.target <= 254 or not 1 <= args.component <= 255:
        ap.error("duration must be >=6 seconds and MAVLink ids must be valid")
    out = Path(__file__).resolve().parents[1] / "bench_results/radio" / (dt.datetime.now().strftime("%Y%m%d-%H%M%S") + "-roundtrip")
    out.mkdir(parents=True)
    # Set before opening: Windows DTR high can reset an ESP-based TX module.
    port = serial.Serial(port=None, baudrate=460800, timeout=0.05, write_timeout=1)
    port.dtr = False
    port.rts = False
    port.port = args.port
    try:
        port.open()
        port.reset_input_buffer()
        report = check_link(port, args.seconds, args.target, args.component)
    except (OSError, serial.SerialException) as error:
        report = {"verdict": "FAIL", "error": str(error)}
    finally:
        port.close()
    report["port"] = args.port
    (out / "report.json").write_text(json.dumps(report, indent=2), encoding="utf-8")
    print(report["verdict"], out)
    return 0 if report["verdict"] == "PASS" else 1


if __name__ == "__main__":
    raise SystemExit(main())
