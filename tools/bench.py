#!/usr/bin/env python3
"""Bench bring-up tool: upload one peripheral's test firmware, record its data,
change its config, check the results and write a report you can keep as proof.

    python tools/bench.py list                     what can be tested
    python tools/bench.py run baro                 upload + run the baro plan + report
    python tools/bench.py run imu --no-upload      board already has bench_imu on it
    python tools/bench.py run system               the full flight firmware
    python tools/bench.py monitor                  live console; everything you type and see is recorded
    python tools/bench.py check <results folder>   re-run the checks on a saved session

Results go to bench_results/<device>/<YYYYmmdd-HHMMSS>/:
    session.log    every line from the board, plus your commands ("> ...")
    <stream>.csv   one CSV per data stream, with the phase of each row
    report.md      what was connected, firmware identity, config, every check and its value
    report.json    the same, machine readable

Needs: Python 3.9+, pyserial (`pip install pyserial`), PlatformIO + rustup for uploads.
"""
from __future__ import annotations

import argparse
import datetime as dt
import json
import platform
import subprocess
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import benchlib  # noqa: E402
from bench_plans import PLANS  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
PARAM_PREFIX = {"baro": "baro.", "imu": "imu.", "airspeed": "air.", "range": "range.", "gps": "gps.",
                "radio": "radio.", "sd": "sd.", "pwm": "pwm.", "system": ""}


def git_state():
    def run(*args):
        try:
            return subprocess.check_output(["git", *args], cwd=ROOT, text=True, stderr=subprocess.DEVNULL).strip()
        except Exception:
            return "unknown"
    return {"branch": run("rev-parse", "--abbrev-ref", "HEAD"), "commit": run("rev-parse", "HEAD"),
            "dirty": run("status", "--porcelain") not in ("", "unknown")}


def upload(env):
    print(f"Building and uploading '{env}' with PlatformIO ...")
    r = subprocess.run(["pio", "run", "-e", env, "-t", "upload"], cwd=ROOT)
    if r.returncode:
        raise SystemExit("Upload failed (press the Teensy's button if the loader is waiting).")


def echo(line):
    if line.startswith("#") or line.startswith("health"):
        print("   ", line)


def run_plan(name, args):
    plan = PLANS[name]
    print(f"\n== {name}: {plan.summary}\n   connect: {plan.needs}\n")
    if not args.no_upload:
        upload(plan.env)
    port = benchlib.find_port(args.port)
    stamp = dt.datetime.now().strftime("%Y%m%d-%H%M%S")
    out = ROOT / "bench_results" / name / stamp
    out.mkdir(parents=True, exist_ok=True)
    link = benchlib.Link(port, out / "session.log")
    skipped = set()
    try:
        link.pump(1.5, echo)  # let the board boot / settle
        for cmd in ("hello", "schema", f"params {PARAM_PREFIX[name]}".strip()):
            link.command(cmd, 0.5, echo)
        prompt_pending = False
        steps = list(plan.steps)
        for index, step in enumerate(steps):
            kind = step[0]
            if kind == "prompt":
                if args.auto:
                    prompt_pending = True
                    continue
                input(f"\n>>> {step[1]}\n    Press Enter when ready... ")
            elif kind == "cmd":
                # A command belongs to the phase it prepares, so its echo and the
                # "#param_set" line land in that phase's part of the record.
                upcoming = next((s[1] for s in steps[index:] if s[0] == "phase"), "end")
                link.phase = upcoming
                print(f"  > {step[1]}")
                link.command(step[1], 0.6, echo)
            elif kind == "phase":
                if prompt_pending:  # an interactive phase in --auto mode: skip it
                    prompt_pending = False
                    skipped.add(step[1])
                    continue
                link.phase = step[1]
                print(f"  recording '{step[1]}' for {step[2]} s ...")
                link.pump(step[2], echo)
                link.phase = "between"
        link.phase = "end"
        link.command("status", 0.5, echo)
    finally:
        link.close()
    return finish(name, out, link.lines, port, skipped)


def finish(name, out, lines, port, skipped=()):
    plan = PLANS[name]
    session = benchlib.Session.parse(lines)
    session.write_csvs(out)
    checker = benchlib.Checker(session)
    plan.checks(checker)
    write_report(name, plan, out, session, checker, port, skipped)
    verdict = "PASS" if checker.passed else "FAIL"
    print(f"\n{verdict}: {sum(r.passed for r in checker.results)}/{len(checker.results)} checks. Report: {out / 'report.md'}")
    return 0 if checker.passed else 1


def write_report(name, plan, out, session, checker, port, skipped):
    gs = git_state()
    params = [line[len("#param,"):] for _, line in session.meta if line.startswith("#param,")]
    changes = [line for _, line in session.meta if line.startswith("#param_set")]
    info = {
        "device": name, "summary": plan.summary, "connected": plan.needs,
        "time": dt.datetime.now().isoformat(timespec="seconds"), "host": platform.node(), "port": port,
        "firmware": ",".join(session.hello) or "not reported", "git": gs,
        "verdict": "PASS" if checker.passed else "FAIL", "skipped_phases": sorted(skipped),
        "streams": {k: len(v) for k, v in session.rows.items()},
        "config_at_start": params, "config_changes": changes,
        "checks": [r.__dict__ for r in checker.results],
    }
    (out / "report.json").write_text(json.dumps(info, indent=2))
    md = [f"# Bench report: {name} - {info['verdict']}", "",
          f"- **Device:** {plan.summary}", f"- **Connected:** {plan.needs}",
          f"- **When:** {info['time']} on {info['host']} ({port})",
          f"- **Firmware:** `{info['firmware']}`",
          f"- **Source:** {gs['branch']} @ `{gs['commit'][:12]}`{' (uncommitted changes!)' if gs['dirty'] else ''}",
          f"- **Samples recorded:** " + ", ".join(f"{k}: {v}" for k, v in info["streams"].items()), ""]
    if skipped:
        md += [f"Skipped (needed an operator): {', '.join(sorted(skipped))}", ""]
    md += ["## Checks", "", "| Phase | Check | Measured | Limit | Result | Note |", "|---|---|---|---|---|---|"]
    for r in checker.results:
        md.append(f"| {r.phase} | {r.name} | {r.value} | {r.limit} | {'PASS' if r.passed else '**FAIL**'} | {r.note} |")
    md += ["", "## Configuration at start", "", "```"] + (params or ["(none reported)"]) + ["```", ""]
    md += ["## Configuration changes during the test", "", "```"] + (changes or ["(none)"]) + ["```", ""]
    md += ["Raw data: `session.log`; per-stream CSVs in this folder."]
    (out / "report.md").write_text("\n".join(md), encoding="utf-8")


def monitor(args):
    """Interactive console that records everything (for manual experiments)."""
    import threading

    port = benchlib.find_port(args.port)
    stamp = dt.datetime.now().strftime("%Y%m%d-%H%M%S")
    out = ROOT / "bench_results" / "monitor" / stamp
    out.mkdir(parents=True, exist_ok=True)
    link = benchlib.Link(port, out / "session.log")
    link.phase = "manual"
    stop = threading.Event()
    quiet = {"on": not args.verbose}

    def reader():
        while not stop.is_set():
            link.pump(0.1)
    t = threading.Thread(target=reader, daemon=True)
    t.start()
    print(f"Recording to {out}. Type commands (help, params, set ...). 'phase <name>' tags the "
          "following data; ':v' toggles showing data lines; Ctrl-C or 'quit' ends.")
    link.command("hello", 0.3)
    link.command("schema", 0.3)
    shown = 0
    try:
        while True:
            for _, _, line in link.lines[shown:]:
                if line.startswith("#") or not quiet["on"]:
                    print("   ", line)
            shown = len(link.lines)
            cmd = input("> ").strip()
            if cmd in ("quit", "exit"):
                break
            if cmd == ":v":
                quiet["on"] = not quiet["on"]
                continue
            if cmd.startswith("phase "):
                link.phase = cmd.split(None, 1)[1]
                continue
            if cmd:
                link.send(cmd)
    except (KeyboardInterrupt, EOFError):
        pass
    stop.set()
    t.join(1)
    link.close()
    session = benchlib.Session.parse(link.lines)
    session.write_csvs(out)
    print(f"Saved {len(link.lines)} lines to {out}")


def recheck(folder):
    folder = Path(folder)
    name = folder.parent.name
    return finish(name, folder, benchlib.read_session_log(folder / "session.log"), "offline")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    sub.add_parser("list")
    r = sub.add_parser("run")
    r.add_argument("device", choices=sorted(PLANS))
    r.add_argument("--port")
    r.add_argument("--no-upload", action="store_true")
    r.add_argument("--auto", action="store_true", help="skip steps that need an operator")
    m = sub.add_parser("monitor")
    m.add_argument("--port")
    m.add_argument("--verbose", action="store_true")
    c = sub.add_parser("check")
    c.add_argument("folder")
    args = ap.parse_args()

    if args.cmd == "list":
        for k, p in PLANS.items():
            print(f"{k:9s} {p.env:15s} {p.summary}\n{'':25s} connect: {p.needs}")
        return 0
    if args.cmd == "run":
        return run_plan(args.device, args)
    if args.cmd == "monitor":
        return monitor(args)
    if args.cmd == "check":
        return recheck(args.folder)
    return 2


if __name__ == "__main__":
    sys.exit(main())
