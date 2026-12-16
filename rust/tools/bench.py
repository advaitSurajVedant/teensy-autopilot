#!/usr/bin/env python3
"""Bench bring-up tool: upload one peripheral's test firmware, record its data,
change its config, check the results and write a report you can keep as proof.

    python tools/bench.py list                     what can be tested
    python tools/bench.py run baro                 upload + run the baro plan + report
    python tools/bench.py run imu --no-upload      board already has bench_imu on it
    python tools/bench.py run system               the full flight firmware
    python tools/bench.py monitor baro             live graphs + console: type set/restart and watch it change
    python tools/bench.py check <results folder>   re-run the checks on a saved session

While a test runs, a window shows live graphs, what to do right now and a
countdown (`--no-plot` for text only). Steps that need you wait for Enter.

Results go to bench_results/<device>/<YYYYmmdd-HHMMSS>/:
    report.md      PASS/FAIL, wiring, firmware, config, every check and its value
    plots.png      the whole run graphed, phases shaded
    session.log    every line from the board, plus your commands ("> ...")
    <stream>.csv   one CSV per data stream, with the phase of each row
    report.json    the same as report.md, machine readable

Needs: Python 3.10+, pyserial, matplotlib, PlatformIO for uploads:
    pip install pyserial matplotlib platformio
    (uv: uv run --with pyserial --with matplotlib --with platformio python tools/bench.py ...)
"""
from __future__ import annotations

import argparse
import datetime as dt
import json
import platform
import subprocess
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import benchlib  # noqa: E402
import benchplot  # noqa: E402
from bench_plans import PLANS  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
PARAM_PREFIX = {"baro": "baro.", "imu": "imu.", "airspeed": "air.", "range": "range.", "gps": "gps.",
                "radio": "radio.", "sd": "sd.", "sd_spi": "sd.", "pwm": "pwm.", "system": ""}


def git_state():
    def run(*args):
        try:
            return subprocess.check_output(["git", *args], cwd=ROOT, text=True, stderr=subprocess.DEVNULL).strip()
        except Exception:
            return "unknown"
    return {"branch": run("rev-parse", "--abbrev-ref", "HEAD"), "commit": run("rev-parse", "HEAD"),
            "dirty": run("status", "--porcelain") not in ("", "unknown")}


def upload(env):
    from firmware_upload import upload_firmware
    upload_firmware(env)  # retries shared with test.py and direct pio uploads


def echo_new(link, shown):
    """Print console replies and state changes as they arrive (data goes to the graphs)."""
    new = link.snapshot(shown)
    for _, _, line in new:
        if line.startswith("#") and not line.startswith(("#gpsraw", "#schema", "#param,")):
            print("   ", line)
    return shown + len(new)


def show_setup(plan, auto):
    print(f"\n== {plan.summary}\n")
    print("Wiring:")
    for i, step in enumerate(plan.setup or [plan.needs], 1):
        print(f"  {i}. {step}")
    print("  Then plug the Teensy into USB.")
    if not auto:
        input("\nWired up? Press Enter to build and upload... ")


def wait_for_firmware(link, view, limit_s=60):
    """Until the first line arrives, so the first phase isn't empty (the simulation compiles first)."""
    deadline = time.monotonic() + limit_s
    while not link.snapshot(0) and time.monotonic() < deadline:
        view.wait(0.5, "Waiting for the firmware...")


def run_plan(name, args):
    plan = PLANS[name]
    if args.auto and plan.needs_person:
        raise SystemExit(f"'{name}' moves the servo outputs, so it has to ask first. Run it without --auto.")
    show_setup(plan, args.auto)
    if not args.no_upload:
        upload(plan.env)
    port = benchlib.find_port(args.port)
    stamp = dt.datetime.now().strftime("%Y%m%d-%H%M%S")
    out = ROOT / "bench_results" / name / stamp
    out.mkdir(parents=True, exist_ok=True)
    link = benchlib.Link(port, out / "session.log")
    view = benchplot.LiveView(link, plan.plots, f"bench {name}", enabled=not args.no_plot)
    skipped = set()
    shown = 0
    try:
        wait_for_firmware(link, view)
        view.wait(1.5, "Connecting...")  # let the board boot / settle
        for cmd in ("hello", "schema", f"params {PARAM_PREFIX[name]}".strip()):
            link.send(cmd)
            view.wait(0.4)
        shown = echo_new(link, shown)
        skip_next_phase = False
        steps = list(plan.steps)
        for index, step in enumerate(steps):
            kind = step[0]
            if kind == "prompt":
                if args.auto:
                    skip_next_phase = True
                    continue
                view.wait_enter(step[1])
            elif kind == "cmd":
                # Console replies belong to the phase being prepared; data until that
                # phase starts is tagged "settle:" and not checked (old config, restart).
                upcoming = next((s[1] for s in steps[index:] if s[0] == "phase"), "end")
                link.phase = f"settle:{upcoming}"
                print(f"  > {step[1]}")
                link.send(step[1])
                view.wait(0.6, f"Configuring: {step[1]}", "steelblue")
                if index + 1 < len(steps) and steps[index + 1][0] != "cmd":
                    view.wait(1.0, "Letting the device settle...", "steelblue")  # restart transient
            elif kind == "phase":
                phase, seconds = step[1], step[2]
                todo = step[3] if len(step) > 3 else ""
                if skip_next_phase:  # it needed an operator and --auto is on
                    skip_next_phase = False
                    skipped.add(phase)
                    continue
                link.phase = phase
                print(f"  recording '{phase}' for {seconds} s: {todo}")
                view.wait(seconds, f"RECORDING '{phase}' ({{left}} s): {todo}", "green")
                link.phase = "between"
            shown = echo_new(link, shown)
        link.phase = "end"
        link.send("status")
        view.wait(0.5, "Finishing...")
        echo_new(link, shown)
        view.save(out / "live_view.png")
    finally:
        view.close()
        link.close()
    return finish(name, out, link.lines, port, skipped)


def finish(name, out, lines, port, skipped=()):
    plan = PLANS[name]
    session = benchlib.Session.parse(lines)
    session.write_csvs(out)
    checker = benchlib.Checker(session, skipped)
    plan.checks(checker)
    plots = plan.plots or benchplot.auto_plots(session.schemas)
    has_plot = benchplot.plot_session(session, plots, out / "plots.png", f"{name}: {plan.summary}")
    write_report(name, plan, out, session, checker, port, skipped, has_plot)
    verdict = "PASS" if checker.passed else "FAIL"
    left_out = f" Skipped, needs a person: {', '.join(sorted(skipped))}." if skipped else ""
    print(f"\n{verdict}: {sum(r.passed for r in checker.results)}/{len(checker.results)} checks.{left_out} Report: {out / 'report.md'}")
    for r in checker.results:
        if not r.passed:
            print(f"  {r.phase}: {r.name} is {r.value}, should be {r.limit}")
    return 0 if checker.passed else 1


def write_report(name, plan, out, session, checker, port, skipped, has_plot=False):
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
    (out / "report.json").write_text(json.dumps(info, indent=2), encoding="utf-8")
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
    if not checker.passed and plan.troubleshoot:
        md += ["", "## If something failed, check", ""] + [f"- {t}" for t in plan.troubleshoot]
    if has_plot:
        md += ["", "## Data", "", "![plots](plots.png)"]
    md += ["", "## Wiring used", ""] + [f"- {w}" for w in plan.setup or [plan.needs]]
    md += ["", "## Configuration at start", "", "```"] + (params or ["(none reported)"]) + ["```", ""]
    md += ["## Configuration changes during the test", "", "```"] + (changes or ["(none)"]) + ["```", ""]
    md += ["Raw data: `session.log`; per-stream CSVs in this folder."]
    (out / "report.md").write_text("\n".join(md), encoding="utf-8")


def monitor(args):
    """Live graphs + console that records everything (manual experiments)."""
    import threading

    port = benchlib.find_port(args.port)
    stamp = dt.datetime.now().strftime("%Y%m%d-%H%M%S")
    out = ROOT / "bench_results" / "monitor" / stamp
    out.mkdir(parents=True, exist_ok=True)
    link = benchlib.Link(port, out / "session.log")
    link.phase = "manual"
    plan = PLANS.get(args.device) if args.device else None
    link.send("hello")
    link.send("schema")
    time.sleep(0.5)
    plots = plan.plots if plan and plan.plots else benchplot.auto_plots(benchlib.Session.parse(link.snapshot()).schemas)
    view = benchplot.LiveView(link, plots, "bench monitor", enabled=not args.no_plot)
    print(f"Recording to {out}.\nType commands: help, params, set <name> <value>, restart <device>, ...\n"
          "'phase <name>' tags the data that follows (shows up in the CSVs and plots.png); 'quit' ends.")
    commands = []
    done = threading.Event()

    def reader():
        try:
            while not done.is_set():
                commands.append(input())
        except (EOFError, KeyboardInterrupt):
            done.set()
    threading.Thread(target=reader, daemon=True).start()
    shown = 0
    view.set_banner("Live - type commands in the terminal")
    try:
        while not done.is_set():
            while commands:
                cmd = commands.pop(0).strip()
                if cmd in ("quit", "exit"):
                    done.set()
                elif cmd.startswith("phase "):
                    link.phase = cmd.split(None, 1)[1]
                    view.set_banner(f"Phase: {link.phase}")
                elif cmd:
                    link.send(cmd)
            shown = echo_new(link, shown)
            view.tick()
            time.sleep(0.03)
    except KeyboardInterrupt:
        pass
    view.save(out / "live_view.png")
    view.close()
    link.close()
    session = benchlib.Session.parse(link.lines)
    session.write_csvs(out)
    benchplot.plot_session(session, plots, out / "plots.png", "monitor")
    print(f"Saved {len(link.lines)} lines to {out}")


def recheck(folder):
    folder = Path(folder)
    name = folder.parent.name
    report = folder / "report.json"
    skipped = json.loads(report.read_text(encoding="utf-8")).get("skipped_phases", []) if report.exists() else []
    return finish(name, folder, benchlib.read_session_log(folder / "session.log"), "offline", skipped)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    sub.add_parser("list")
    r = sub.add_parser("run")
    r.add_argument("device", choices=sorted(PLANS))
    r.add_argument("--port")
    r.add_argument("--no-upload", action="store_true")
    r.add_argument("--auto", action="store_true", help="skip steps that need an operator")
    r.add_argument("--no-plot", action="store_true", help="no graph window")
    m = sub.add_parser("monitor")
    m.add_argument("device", nargs="?", choices=sorted(PLANS), help="which graphs to show")
    m.add_argument("--port")
    m.add_argument("--no-plot", action="store_true")
    c = sub.add_parser("check")
    c.add_argument("folder")
    args = ap.parse_args()

    if args.cmd == "list":
        for k, p in PLANS.items():
            print(f"{k:9s} {p.env:15s} {p.summary}")
            for w in p.setup:
                print(f"{'':12s}- {w}")
        return 0
    if args.cmd == "run":
        return run_plan(args.device, args)
    if args.cmd == "monitor":
        return monitor(args)
    if args.cmd == "check":
        return recheck(args.folder)
    return 2


if __name__ == "__main__":
    sys.stdout.reconfigure(errors="backslashreplace")
    sys.exit(main())
