#!/usr/bin/env python3
"""Run any part's tests: on the PC, on the Teensy, or with the real sensor.

    python tools/test.py                       every part's tests on the PC (cargo test)
    python tools/test.py pid                   one part (matches its folder or test names)
    python tools/test.py pid --board           the same tests on the Teensy, plus the part's
                                               hardware tests (uploads the selftest firmware)
    python tools/test.py ms5611 --board --only board    just the real-sensor tests
    python tools/test.py ms5611 --sensor       the long bring-up with plots and a report
                                               (same as tools/bench.py run baro)
    python tools/test.py list [filter]         every part, its tests, and what they need

Each part's tests live next to its code, in <part>/tests.rs (docs/TESTING.md).
Board runs are saved to bench_results/selftest/<YYYYmmdd-HHMMSS>/:
    report.md     every test, PASS/FAIL, time on the Teensy, why it failed
    report.json   the same, machine readable
    session.log   every line from the board

Needs: Python 3.10+ and Rust (cargo). For --board: pyserial and PlatformIO
    pip install pyserial platformio
"""
from __future__ import annotations

import argparse
import datetime as dt
import json
import os
import re
import shutil
import subprocess
import sys
import time
from dataclasses import dataclass, field
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
SOURCES = [ROOT / "autopilot" / "src", ROOT / "firmware" / "src"]

# What each part's on_board tests need plugged in, and its bench plan (tools/bench.py).
HARDWARE = {
    "drivers/i2c": ("baro, IMU and airspeed sensor on the I2C bus (pins 18/19)", None),
    "drivers/ms5611": ("MS5611 baro on the I2C bus", "baro"),
    "drivers/bno085": ("BNO085 IMU on the I2C bus; keep the board still", "imu"),
    "drivers/ms4525do": ("MS4525DO airspeed sensor on the I2C bus; pitot out of drafts", "airspeed"),
    "drivers/vl53l1x": ("VL53L1X on the I2C bus, XSHUT on pin 32; aim it at something 10 cm - 2 m away", "range"),
    "drivers/gps": ("GPS on Serial2 (pins 7/8); no satellites needed", "gps"),
    "drivers/radio": ("ELRS receiver on Serial1 (pins 0/1); transmitter on and bound", "radio"),
    "drivers/servo": (None, "pwm"),
    "platform/servo_pwm": ("output 1 (pin 2) pulses 1000 us: UNPLUG THE ESC OR TAKE THE PROPS OFF", "pwm"),
    "platform/clock": ("nothing", None),
    "app": (None, "system"),
}


# ---------------------------------------------------------------- catalog
@dataclass
class Part:
    name: str
    file: Path
    logic: list[str] = field(default_factory=list)
    board: list[str] = field(default_factory=list)

    def matches(self, flt: str) -> bool:
        return flt in ("", "all") or flt in self.name or any(flt in t for t in self.logic + self.board)


CASES = re.compile(r'cases!\(\s*"(?P<part>[^"]+)"\s*:(?P<body>.*?)\);', re.S)


def catalog() -> list[Part]:
    """Every part with tests, read from the `cases!(...)` line of each tests.rs."""
    parts = []
    for src in SOURCES:
        for f in sorted(src.rglob("tests.rs")):
            m = CASES.search(f.read_text(encoding="utf-8"))
            if not m:
                continue
            body = re.sub(r"//[^\n]*", "", m["body"])
            logic, _, board = body.partition("on_board:")
            names = lambda s: [w for w in re.split(r"[\s,;]+", s) if w]  # noqa: E731
            parts.append(Part(m["part"], f.relative_to(ROOT), names(logic), names(board)))
    return parts


def show_list(flt: str):
    parts = [p for p in catalog() if p.matches(flt)]
    if not parts:
        raise SystemExit(f"No part or test matches '{flt}'.")
    print(f"{'part':22} {'logic':>5} {'board':>5}  bench plan   file")
    for p in parts:
        plan = HARDWARE.get(p.name, (None, None))[1] or "-"
        print(f"{p.name:22} {len(p.logic) or '-':>5} {len(p.board) or '-':>5}  {plan:12} {p.file.as_posix()}")
        if flt not in ("", "all"):
            for t in p.logic:
                print(f"    logic  {t}")
            for t in p.board:
                print(f"    board  {t}")
    print("\nlogic: runs on the PC and the Teensy.  board: Teensy only, with the real hardware.")
    print("Run:  python tools/test.py <part>  [--board | --sensor]")


# ---------------------------------------------------------------- PC
def find_cargo() -> str:
    """cargo from PATH, or from where rustup puts it (a terminal opened before the install has an old PATH)."""
    installed = Path.home() / ".cargo" / "bin" / ("cargo.exe" if os.name == "nt" else "cargo")
    cargo = shutil.which("cargo") or (str(installed) if installed.exists() else None)
    if not cargo:
        raise SystemExit("Rust isn't installed. Get rustup from https://rustup.rs, then run this again.")
    return cargo


def run_pc(flt: str) -> int:
    parts = [p for p in catalog() if p.matches(flt)]
    if not parts:
        raise SystemExit(f"No part or test matches '{flt}'. See them all with: python tools/test.py list")
    if not any(p.logic for p in parts):
        print(f"'{flt}' only has board tests: add --board.")
        return 1
    cmd = [find_cargo(), "test", "-p", "autopilot"]
    if flt not in ("", "all"):
        cmd.append(flt.replace("/", "::"))  # test paths look like drivers::ms5611::tests::host::<name>
    print("cargo " + " ".join(cmd[1:]))
    return subprocess.run(cmd, cwd=ROOT).returncode


# ---------------------------------------------------------------- sensor (bench plan)
def run_sensor(flt: str, extra: list[str]) -> int:
    plans = sorted({HARDWARE[p.name][1] for p in catalog() if p.matches(flt) and HARDWARE.get(p.name, (0, 0))[1]})
    if len(plans) != 1:
        raise SystemExit(f"'{flt}' matches bench plans {plans or 'none'}: name one part, e.g. ms5611.")
    cmd = [sys.executable, str(ROOT / "tools" / "bench.py"), "run", plans[0], *extra]
    print(" ".join(cmd[1:]))
    return subprocess.run(cmd, cwd=ROOT).returncode


# ---------------------------------------------------------------- board
@dataclass
class Result:
    part: str
    name: str
    kind: str
    status: str  # PASS, FAIL, CRASH (the board reset), HUNG (no answer)
    us: int = 0
    why: str = ""


def git_state():
    def run(*args):
        try:
            return subprocess.check_output(["git", *args], cwd=ROOT, text=True, stderr=subprocess.DEVNULL).strip()
        except Exception:
            return "unknown"
    return {"branch": run("rev-parse", "--abbrev-ref", "HEAD"), "commit": run("rev-parse", "--short", "HEAD"),
            "dirty": run("status", "--porcelain") not in ("", "unknown")}


class Lines:
    """New lines from the board, one at a time (wraps benchlib.Link)."""

    def __init__(self, link):
        self.link, self.seen = link, 0

    def next(self, timeout_s: float) -> str | None:
        end = time.time() + timeout_s
        while time.time() < end:
            new = self.link.snapshot(self.seen)
            if new:
                self.seen += 1
                return new[0][2]
            time.sleep(0.01)
        return None


def wait_hello(link, lines: Lines) -> list[str]:
    for _ in range(15):
        link.send("hello")
        end = time.time() + 1.0
        while time.time() < end:
            line = lines.next(0.2)
            if line and line.startswith("#hello,"):
                hello = line.split(",")[1:]
                if not hello[0].startswith("selftest"):
                    raise SystemExit(f"The board runs the '{hello[0]}' firmware. Run without --no-upload.")
                return hello
    raise SystemExit("No answer from the board. Is it plugged in (and not open in another program)?")


def board_list(link, lines: Lines, flt: str, kinds: str) -> list[tuple[str, str, str]]:
    link.send(f"list {flt} {kinds}")
    found = []
    while (line := lines.next(5)) is not None and not line.startswith("#ok"):
        if line.startswith("#test_case,"):
            _, _, part, name, kind = line.split(",")[:5]
            found.append((part, name, kind))
    return found


def show_setup(selected, assume_yes: bool):
    parts = sorted({part for part, _, kind in selected if kind == "board"})
    needs = [(p, HARDWARE.get(p, (None,))[0]) for p in parts]
    needs = [(p, n) for p, n in needs if n and n != "nothing"]
    if not needs:
        return
    print("\nHardware tests need:")
    for part, need in needs:
        print(f"  {part:20} {need}")
    print("  (a missing device shows as FAIL with what to check)")
    if not assume_yes:
        input("Press Enter to start ...")


def follow(lines: Lines, timeout_s: float, kinds: dict) -> list[Result]:
    """Prints each result as it arrives; stops at #tests_done, a reset or a hang.
    `kinds` maps (part, test) to its kind, from the board's list."""
    results, current = [], None
    while True:
        line = lines.next(timeout_s)
        if line is None:
            if current:
                results.append(Result(*current, kinds.get(current, "?"), "HUNG", why=f"no answer for {timeout_s:.0f} s"))
                print_result(results[-1])
            break
        if line.startswith("#test_start,"):
            _, _, part, name = line.split(",")[:4]
            current = (part, name)
        elif line.startswith("#test,"):
            _, _, part, name, kind, status, us, why = line.split(",", 7)
            results.append(Result(part, name, kind, status, int(us), why))
            print_result(results[-1])
            current = None
        elif line.startswith("#hello,"):  # the board rebooted: a test crashed it (panic -> reset)
            if current:
                results.append(Result(*current, kinds.get(current, "?"), "CRASH", why="the board reset during this test (panic?)"))
                print_result(results[-1])
            break
        elif line.startswith("#tests_done,"):
            break
    return results


def print_result(r: Result):
    tag = "" if r.kind == "logic" else f"[{r.kind}]"
    print(f"{r.status:5} {r.part:20} {r.name:44} {tag:7} {r.us / 1000:9.2f} ms")
    if r.why:
        print(f"      {r.why}")


def write_report(out: Path, results: list[Result], hello, flt, kinds, port):
    passed = sum(r.status == "PASS" for r in results)
    failed = len(results) - passed
    info = {"date": dt.datetime.now().isoformat(timespec="seconds"), "filter": flt, "kinds": kinds or "all",
            "firmware": ",".join(hello), "port": port, "git": git_state(), "passed": passed, "failed": failed}
    md = [f"# Selftest: {'PASS' if failed == 0 and results else 'FAIL'} ({passed} passed, {failed} failed)", ""]
    md += [f"- {k}: {v}" for k, v in info.items() if k not in ("passed", "failed")]
    md += ["", "| result | part | test | kind | time on Teensy (ms) | why |", "|---|---|---|---|---:|---|"]
    md += [f"| {r.status} | {r.part} | {r.name} | {r.kind} | {r.us / 1000:.2f} | {r.why} |" for r in results]
    (out / "report.md").write_text("\n".join(md) + "\n", encoding="utf-8")
    info["results"] = [r.__dict__ for r in results]
    (out / "report.json").write_text(json.dumps(info, indent=2), encoding="utf-8")


def run_board(args) -> int:
    sys.path.insert(0, str(ROOT / "tools"))
    import benchlib  # noqa: E402  (needs pyserial)

    if not args.no_upload:
        from firmware_upload import upload_firmware
        upload_firmware("selftest")  # retries shared with bench.py and direct pio uploads
    port = benchlib.find_port(args.port)
    out = ROOT / "bench_results" / "selftest" / dt.datetime.now().strftime("%Y%m%d-%H%M%S")
    out.mkdir(parents=True, exist_ok=True)
    flt = args.filter or "all"
    kinds = args.only or ""
    link = benchlib.Link(port, out / "session.log")
    try:
        lines = Lines(link)
        hello = wait_hello(link, lines)
        selected = board_list(link, lines, flt, kinds)
        if not selected:
            raise SystemExit(f"No test matches '{flt}' on the board (python tools/test.py list).")
        print(f"{len(selected)} tests on {port} ({','.join(hello)})")
        show_setup(selected, args.yes)
        link.send(f"run {flt} {kinds}")
        results = follow(lines, args.timeout, {(p, n): k for p, n, k in selected})
    finally:
        link.close()
    write_report(out, results, hello, flt, kinds, port)
    failed = sum(r.status != "PASS" for r in results)
    missing = len(selected) - len(results)
    print(f"\n{len(results) - failed} passed, {failed} failed"
          + (f", {missing} not run (stopped early)" if missing > 0 else "")
          + f".  Report: {(out / 'report.md').relative_to(ROOT).as_posix()}")
    return 0 if failed == 0 and missing == 0 else 1


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("filter", nargs="?", default="", help="part or test name (part of it is enough); 'list' lists")
    ap.add_argument("list_filter", nargs="?", default="", help=argparse.SUPPRESS)
    where = ap.add_mutually_exclusive_group()
    where.add_argument("--board", action="store_true", help="run on the Teensy (logic + hardware tests)")
    where.add_argument("--sensor", action="store_true", help="run the part's bench plan (tools/bench.py)")
    ap.add_argument("--only", choices=["logic", "board"], help="with --board: one kind of test")
    ap.add_argument("--no-upload", action="store_true", help="the board already runs the selftest firmware")
    ap.add_argument("--port", help="serial port (default: the first Teensy found)")
    ap.add_argument("--yes", action="store_true", help="don't wait for Enter before hardware tests")
    ap.add_argument("--timeout", type=float, default=30.0, help="seconds without output before a test counts as hung")
    args, extra = ap.parse_known_args()

    if args.filter == "list":
        return show_list(args.list_filter)
    if args.board:
        return run_board(args)
    if args.sensor:
        return run_sensor(args.filter, extra)
    return run_pc(args.filter)


if __name__ == "__main__":
    # Windows redirected stdout may be CP1252; a diagnostic containing e.g. ≈
    # must not crash the runner before it saves the UTF-8 report.
    sys.stdout.reconfigure(errors="backslashreplace")
    sys.exit(main() or 0)
