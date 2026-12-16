"""Run the flight firmware disarmed for a minute and fail on any new sensor error.

    python tools/flight_soak.py        (the flight firmware must already be on the Teensy)

Use it to check a fix for the barometer's missed readings (docs/HANDOFF.md)."""
import datetime as dt
import json
import time
from pathlib import Path
import benchlib

ROOT = Path(__file__).resolve().parents[1]

def main():
    out = ROOT / "bench_results/system" / (dt.datetime.now().strftime("%Y%m%d-%H%M%S") + "-minute")
    out.mkdir(parents=True)
    link = benchlib.Link(benchlib.find_port(), out / "session.log")
    original_rate = None
    try:
        link.send("hello")
        link.send("schema")
        link.send("params log.ctrl_hz")
        time.sleep(1)
        session = benchlib.Session.parse(link.lines)
        if not any("flight" in line for line in session.hello):
            raise RuntimeError("Expected flight firmware")
        rates = [line.split(",")[2] for _, line in session.meta if line.startswith("#param,log.ctrl_hz,")]
        if not rates:
            raise RuntimeError("Original control log rate not received")
        original_rate = int(rates[-1])
        link.send("set log.ctrl_hz 100")
        time.sleep(2)
        link.phase = "run"
        time.sleep(60)
        link.phase = "end"
        link.send("status")
        link.send("state")
        time.sleep(1)
    finally:
        try:
            if original_rate is not None:
                link.send(f"set log.ctrl_hz {original_rate}")
                time.sleep(0.5)
        finally:
            link.close()
    session = benchlib.Session.parse(link.lines)
    session.write_csvs(out)
    checks = benchlib.Checker(session)
    checks.rate("run", "ctrl", 99, 101, device="none")
    checks.field("run", "ctrl", "armed", "max", 0, 0)
    for field, value in [("ch1", 1500), ("ch2", 1500), ("ch3", 1000), ("ch4", 1500)]:
        for stat in ["min", "max"]:
            checks.field("run", "pwm", field, stat, value, value)
    rows = session.stream("ctrl", "run")
    delta = rows[-1]["missed"] - rows[0]["missed"] if len(rows) > 1 else -1
    checks.custom("run", "additional missed control deadlines", delta == 0, delta, "0")
    checks.field("run", "ctrl", "loop_us", "max", 0, 10000)
    for device in ["imu", "baro", "airspeed", "range", "gps"]:
        checks.health("run", device, max_errors_per_s=0)
    info = {"device": "system", "verdict": "PASS" if checks.passed else "FAIL",
            "checks": [r.__dict__ for r in checks.results], "firmware": session.hello,
            "limits": "One minute on the bench, disarmed. Says nothing about accuracy or flight."}
    (out / "report.json").write_text(json.dumps(info, indent=2), encoding="utf-8")
    (out / "report.md").write_text("# Unarmed flight minute: " + info["verdict"] + "\n\n" + info["limits"] + "\n\n" + "\n".join(
        f"- {'PASS' if r.passed else 'FAIL'}: {r.name}: {r.value} (limit {r.limit})" for r in checks.results), encoding="utf-8")
    print(info["verdict"], out, flush=True)
    return 0 if checks.passed else 1

if __name__ == "__main__":
    raise SystemExit(main())
