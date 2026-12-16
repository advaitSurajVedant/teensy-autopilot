"""Make a one-page PNG/HTML summary of each saved bench or sweep report.

    python tools/quick_reports.py bench_results/baro/<run> bench_results/gps/<run>-config ..."""
import argparse
import csv
import html
import json
import os
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

ROOT = Path(__file__).resolve().parents[1]
DETAILS = {
    "gps": ("PA1010D GPS", "GPS TX -> Teensy 7 | GPS RX -> 8 | 3.3 V + GND",
            "Reception and configuration only; no satellite fix or position accuracy verified.", "gps", "sats", "Satellites"),
    "baro": ("MS5611 barometer", "I2C 0x77 | SDA 18 | SCL 19 | 3.3 V + GND",
             "Stationary room-pressure check; no reference calibration or altitude-motion test.", "baro", "pressure_pa", "Pressure (Pa)"),
    "imu": ("BNO085 IMU", "I2C 0x4A | SDA 18 | SCL 19 | STEMMA QT",
            "Stationary rate/quaternion checks only; orientation accuracy and motion response are unverified.", "imu", "qw", "Quaternion w"),
    "range": ("VL53L1X rangefinder", "I2C 0x29 | SDA 18 | SCL 19 | XSHUT 32",
              "Timing checks do not establish accuracy; budget-dependent distance shifts need a reference target.", "range", "distance_mm", "Distance (mm)"),
    "system": ("Integrated flight firmware", "Disarmed outputs: motor 1000 us | surfaces 1500 us",
               "Bench only, disarmed. Position and navigation accuracy not checked; not flight-ready.", "pwm", "ch3", "Throttle pulse (us)"),
}


def rows(folder, stream):
    path = folder / f"{stream}.csv"
    if not path.exists():
        return []
    with path.open(encoding="utf-8") as f:
        return list(csv.DictReader(f))


def make_card(source, out):
    info = json.loads((source / "report.json").read_text(encoding="utf-8"))
    device = info["device"]
    title, wiring, limitation, stream, field, ylabel = DETAILS[device]
    checks = info.get("checks", [])
    passed = sum(c["passed"] for c in checks)
    verdict = info["verdict"]
    color = "#147d64" if verdict == "PASS" else "#b44539"
    fig = plt.figure(figsize=(14, 9), facecolor="#f5f7fa")
    fig.text(.055, .94, title, fontsize=25, weight="bold", color="#172a3a")
    fig.text(.945, .94, f"{verdict}  {passed}/{len(checks)} checks", ha="right", fontsize=19, weight="bold", color=color)
    fig.text(.055, .90, wiring, fontsize=11, color="#455565")
    grid = fig.add_gridspec(2, 2, left=.07, right=.95, bottom=.16, top=.84, hspace=.55, wspace=.28)
    ax = fig.add_subplot(grid[0, 0])
    phases = info.get("phases", [])
    if phases:
        names = [p["phase"].replace("baud_", "").replace("_rate_", " / ").replace("restored_defaults", "defaults") for p in phases]
        rates = [p["measured_hz"] for p in phases]
        ax.bar(range(len(phases)), rates, color=["#147d64" if p["passed"] else "#b44539" for p in phases])
        expected = [(i, p["expected_hz"]) for i, p in enumerate(phases) if p.get("expected_hz")]
        if expected:
            ax.scatter(*zip(*expected), marker="_", s=160, color="#172a3a", label="Requested Hz")
            ax.legend(fontsize=8)
        ax.set_xticks(range(len(names)), names, rotation=45, ha="right", fontsize=8)
        ax.set_ylabel("Measured samples / second")
        ax.set_title("Configuration sweep", loc="left", weight="bold")
    else:
        health = [r for r in rows(source, "health") if device == "system" or r.get("device") == device]
        devices = sorted(set(r["device"] for r in health))
        last = {d: [r for r in health if r["device"] == d][-1] for d in devices}
        ax.bar(devices, [float(last[d]["rate_hz"]) for d in devices],
               color=["#147d64" if last[d]["state"] == "ok" else "#b44539" for d in devices])
        ax.set_ylabel("Reported samples / second")
        ax.set_title("Device health at end", loc="left", weight="bold")
    ax.grid(axis="y", alpha=.2)
    ax = fig.add_subplot(grid[0, 1])
    data = rows(source, stream)
    if data:
        origin = float(data[0]["t_ms"])
        ax.plot([(float(r["t_ms"]) - origin) / 1000 for r in data], [float(r[field]) for r in data], lw=1, color="#287a9e")
        ax.set_xlabel("Elapsed board time (s)")
        ax.set_ylabel(ylabel)
        ax.grid(alpha=.2)
    else:
        ax.text(.5, .5, "NO SENSOR SAMPLES\nHardware verification failed", ha="center", va="center", color=color, fontsize=15)
        ax.set_xticks([]); ax.set_yticks([])
    ax.set_title("Recorded signal", loc="left", weight="bold")
    ax = fig.add_subplot(grid[1, :]); ax.axis("off")
    if phases:
        table_rows = [[p["phase"], ", ".join(f"{k.split('.', 1)[-1]}={v}" for k, v in p["settings"].items()),
                       str(p["samples"]), "PASS" if p["passed"] else "FAIL"] for p in phases]
        labels = ["Phase", "Requested configuration", "Samples", "Result"]
        widths = [.27, .5, .1, .13]
    else:
        selected = [c for c in checks if not c["passed"]][:7] + [c for c in checks if c["passed"]][:3]
        table_rows = [[c["phase"], c["name"], str(c["value"]), "PASS" if c["passed"] else "FAIL"] for c in selected]
        labels = ["Phase", "Check (selected; full report linked)", "Measured", "Result"]
        widths = [.12, .59, .16, .13]
    table = ax.table(cellText=table_rows, colLabels=labels, cellLoc="left", colLoc="left", colWidths=widths, loc="center")
    table.auto_set_font_size(False); table.set_fontsize(9); table.scale(1, 1.35)
    for (r, c), cell in table.get_celld().items():
        cell.set_edgecolor("#d9e0e6")
        cell.set_facecolor("#e3ebf2" if r == 0 else ("#ffffff" if r % 2 else "#eef2f6"))
    fig.text(.055, .07, limitation, fontsize=10, color="#8b3b30")
    source_label = source.relative_to(ROOT).as_posix()
    fig.text(.055, .035, f"Evidence: {source_label} | Generated from recorded data; no simulated samples", fontsize=8, color="#52616d")
    png = out / f"{device}.png"
    fig.savefig(png, dpi=160, facecolor=fig.get_facecolor())
    plt.close(fig)
    rel = Path(os.path.relpath(source, out)).as_posix()
    page = f'''<!doctype html><meta charset="utf-8"><title>{html.escape(title)}</title>
<style>body{{font:16px system-ui;max-width:1200px;margin:24px auto;background:#f5f7fa}}img{{width:100%}}a{{color:#17658a}}</style>
<img src="{device}.png" alt="{html.escape(title)} verification report">
<p><a href="{rel}/report.md">Full checks</a> · <a href="{rel}/report.json">Machine-readable report</a> · <a href="{rel}/session.log">Raw serial evidence</a></p>'''
    (out / f"{device}.html").write_text(page, encoding="utf-8")
    return device


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("sources", nargs="+", type=Path)
    parser.add_argument("--out", type=Path, default=ROOT / "bench_results" / "reports")
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    devices = [make_card(p.resolve(), args.out.resolve()) for p in args.sources]
    links = "\n".join(f'<li><a href="{d}.html">{DETAILS[d][0]}</a></li>' for d in devices)
    (args.out / "index.html").write_text(f'<!doctype html><meta charset="utf-8"><title>Teensy bring-up reports</title><h1>Teensy bring-up: measured results</h1><ul>{links}</ul><p>Failed devices remain failed; see each report for limits and raw evidence.</p>', encoding="utf-8")
    print(args.out)


if __name__ == "__main__":
    main()
