"""Record configuration changes on one sensor and produce an evidence-based report.

Usage: python tools/config_sweep.py gps [--no-upload] [--port COM4]
No physical motion is assumed. Defaults are restored and recorded at the end.
"""
import argparse
import datetime as dt
import json
import time
from pathlib import Path

import benchlib
import benchplot
from bench import git_state
from bench_plans import PLANS, quat_norm_ok
from firmware_upload import upload_firmware

ROOT = Path(__file__).resolve().parents[1]
DEFAULTS = {
    "gps": {"gps.baud": 9600, "gps.rate_hz": 5},
    "baro": {"baro.osr": 4096, "baro.temp_every": 5},
    "imu": {"imu.rate_hz": 100, "imu.game_rot": 0, "imu.timeout_ms": 1000},
    "range": {"range.mode": 2, "range.budget_ms": 50, "range.period_ms": 50},
}


def cases(device):
    if device == "gps":
        return [(f"baud_{baud}_rate_{rate}", {"gps.baud": baud, "gps.rate_hz": rate}, rate)
                for baud, rate in [(9600, 1), (9600, 2), (9600, 5), (57600, 1),
                                   (57600, 5), (57600, 10), (19200, 5), (38400, 5), (115200, 5)]]
    if device == "baro":
        return ([(f"osr_{osr}", {"baro.osr": osr, "baro.temp_every": 5}, None)
                 for osr in [4096, 2048, 1024, 512, 256]] +
                [(f"temp_every_{n}", {"baro.osr": 4096, "baro.temp_every": n}, None)
                 for n in [1, 10, 100]])
    if device == "imu":
        return [(f"rotation_{mode}_rate_{rate}",
                 {"imu.game_rot": mode, "imu.rate_hz": rate, "imu.timeout_ms": 1000}, rate)
                for mode, rate in [(0, 100), (0, 50), (0, 200), (1, 100)]]
    return [(f"mode_{mode}_budget_{budget}",
             {"range.mode": mode, "range.budget_ms": budget, "range.period_ms": budget}, 1000 / budget)
            for mode, budget in [(0, 20), (0, 50), (1, 50), (2, 50), (2, 100), (2, 200)]]


def configure(link, device, values):
    for key, value in values.items():
        link.send(f"set {key} {value}")
        time.sleep(0.2)
    link.send(f"restart {device}")
    time.sleep(2.5)


def report(device, out, lines, phases):
    session = benchlib.Session.parse(lines)
    session.write_csvs(out)
    check = benchlib.Checker(session)
    summary = []
    for name, values, expected in phases:
        start = len(check.results)
        check.health(name, device)
        check.count(name, device, 5)
        if expected:
            check.rate(name, device, expected * 0.8, expected * 1.2)
        else:
            check.rate(name, device, 20, 2000)
        if device == "gps":
            check.field(name, "gpsstat", "baud", "median", values["gps.baud"], values["gps.baud"])
            rows = session.stream("gpsstat", name)
            delta = rows[-1]["checksum_errors"] - rows[0]["checksum_errors"] if len(rows) > 1 else -1
            check.custom(name, "checksum errors during recording", delta == 0, delta, "0")
        elif device == "baro":
            check.field(name, device, "pressure_pa", "median", 70000, 110000)
            check.field(name, device, "temp_c", "median", -10, 60)
        elif device == "imu":
            check.fraction(name, device, quat_norm_ok, 0.99, "unit quaternion")
        else:
            check.fraction(name, device, lambda row: row["status"] == 0, 0.8, "valid ranges")
        rows = session.stream(device, name)
        summary.append({"phase": name, "settings": values, "expected_hz": expected,
                        "samples": len(rows), "measured_hz": benchlib.timing(rows)["rate"],
                        "passed": all(r.passed for r in check.results[start:])})
    if device == "baro":
        check.compare("osr_4096", "osr_256", "baro.rate", ">", 1.5, "lower OSR increases rate")
    info = {"device": device, "date": dt.datetime.now().isoformat(timespec="seconds"),
            "git": git_state(), "firmware": session.hello,
            "verdict": "PASS" if check.passed else "FAIL", "phases": summary,
            "checks": [r.__dict__ for r in check.results],
            "limits": "Stationary bench; no satellite fix, motion accuracy or calibrated distance claim."}
    (out / "report.json").write_text(json.dumps(info, indent=2), encoding="utf-8")
    md = [f"# {device}: configuration sweep {info['verdict']}", "", info["limits"], "",
          "| Phase | Settings | Samples | Measured Hz | Result |",
          "|---|---|---:|---:|---|"]
    for row in summary:
        md.append(f"| {row['phase']} | {row['settings']} | {row['samples']} | {row['measured_hz']:.2f} | {'PASS' if row['passed'] else 'FAIL'} |")
    md += ["", "## Checks", "", "| Phase | Check | Measured | Limit | Result |", "|---|---|---|---|---|"]
    md += [f"| {r.phase} | {r.name} | {r.value} | {r.limit} | {'PASS' if r.passed else 'FAIL'} |" for r in check.results]
    (out / "report.md").write_text("\n".join(md) + "\n", encoding="utf-8")
    benchplot.plot_session(session, PLANS[device].plots, out / "plots.png", f"{device}: configuration sweep")
    print(f"{info['verdict']}: {out}", flush=True)
    return check.passed


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("device", choices=DEFAULTS)
    parser.add_argument("--no-upload", action="store_true")
    parser.add_argument("--port")
    args = parser.parse_args()
    device = args.device
    if not args.no_upload:
        upload_firmware(PLANS[device].env)
    out = ROOT / "bench_results" / device / (dt.datetime.now().strftime("%Y%m%d-%H%M%S") + "-config")
    out.mkdir(parents=True)
    link = benchlib.Link(benchlib.find_port(args.port), out / "session.log")
    phases = cases(device)
    phases.append(("restored_defaults", DEFAULTS[device], {"gps": 5, "imu": 100, "range": 20}.get(device)))
    try:
        time.sleep(1.5)
        for cmd in ["hello", "schema", f"params {device}"]:
            link.send(cmd)
            time.sleep(0.3)
        for name, values, _ in phases:
            link.phase = "settle:" + name
            configure(link, device, values)
            print(f"Recording {device}: {name}", flush=True)
            link.phase = name
            time.sleep(8)
        link.send("status")
        time.sleep(0.5)
    finally:
        # Restore even if a host-side check fails or the operator interrupts.
        try:
            link.phase = "cleanup"
            configure(link, device, DEFAULTS[device])
        finally:
            link.close()
    return 0 if report(device, out, link.lines, phases) else 1


if __name__ == "__main__":
    raise SystemExit(main())
