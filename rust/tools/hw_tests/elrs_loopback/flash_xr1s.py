#!/usr/bin/env python3
"""Flash both XR1 Nanos for the loopback test through the Teensy, then run the test.

    XR1 on pins 16/17 (Serial4) -> transmitter (ELRS RX-as-TX, full duplex)
    XR1 on pins 0/1   (Serial1) -> receiver
    both: ExpressLRS 3.6.4, binding phrase "advait-loopback"

    python tools/hw_tests/elrs_loopback/flash_xr1s.py              flash both, then run the test
    python tools/hw_tests/elrs_loopback/flash_xr1s.py --only tx    just the XR1 on 16/17
    python tools/hw_tests/elrs_loopback/flash_xr1s.py --test-only  skip flashing, just run the test

How it works: the Teensy gets a USB-to-serial bridge (tools/hw_tests/elrs_bridge), and
ExpressLRS's own flasher (binary_configurator.py, "Betaflight passthrough" method) talks
to each XR1 through it: it sends the CRSF "bl" command to reboot the XR1 into its
bootloader, then flashes it with esptool. No WiFi, no buttons. After flashing, the XR1s
stay in their bootloader until you power-cycle them.

Recovery: if an XR1 doesn't answer the "bl" command, hold its BIND button while powering
it on (ROM bootloader) and run this again with --only <tx|rx> --no-reboot-cmd.

Needs: git, Python 3.9+ with pyserial, PlatformIO, internet (GitHub + artifactory.expresslrs.org).
"""
from __future__ import annotations

import argparse
import io
import json
import os
import shutil
import subprocess
import sys
import time
import urllib.request
import zipfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
WORK = HERE / ".elrs"
BRIDGE = ROOT / "tools" / "hw_tests" / "elrs_bridge"
VERSION = "3.6.4"
PHRASE = "advait-loopback"
TARGET = "radiomaster.rx_dual.xr1"
ARTIFACTORY = "https://artifactory.expresslrs.org/ExpressLRS"
# role -> (bridge port number, extra binary_configurator args, description)
ROLES = {
    "tx": ("4", ["--rx-as-tx", "internal"], "XR1 on pins 16/17 as TRANSMITTER"),
    "rx": ("1", [], "XR1 on pins 0/1 as RECEIVER"),
}


def say(msg: str):
    print(f"\n=== {msg}", flush=True)


def run(cmd, **kw):
    print("> " + " ".join(str(c) for c in cmd), flush=True)
    return subprocess.run([str(c) for c in cmd], **kw)


def need_pyserial():
    try:
        import serial  # noqa: F401
    except ImportError:
        run([sys.executable, "-m", "pip", "install", "pyserial"], check=True)


def pio() -> str:
    exe = shutil.which("pio")
    if exe:
        return exe
    fallback = Path.home() / ".platformio" / "penv" / ("Scripts/pio.exe" if os.name == "nt" else "bin/pio")
    if fallback.exists():
        return str(fallback)
    raise SystemExit("PlatformIO (pio) not found.")


def upload(project: Path, what: str):
    """Teensy uploads fail about half the time on this setup: try 3 times."""
    for attempt in range(1, 4):
        say(f"Uploading {what} to the Teensy (attempt {attempt} of 3)")
        if run([pio(), "run", "-d", project, "-t", "upload"]).returncode == 0:
            time.sleep(2)
            return
        time.sleep(3)
    raise SystemExit(f"Uploading {what} failed 3 times: press the Teensy's button and run this again.")


def teensy_port(timeout_s: float = 20) -> str:
    from serial.tools import list_ports
    end = time.time() + timeout_s
    while time.time() < end:
        ports = [p.device for p in list_ports.comports() if p.vid == 0x16C0]
        if ports:
            return ports[0]
        time.sleep(0.5)
    raise SystemExit("The Teensy's serial port didn't appear after the upload.")


def elrs_tools() -> Path:
    src = WORK / f"ExpressLRS-{VERSION}"
    tools = src / "src" / "python"
    if not (tools / "binary_configurator.py").exists():
        say(f"Getting ExpressLRS {VERSION} flashing tools from GitHub")
        WORK.mkdir(parents=True, exist_ok=True)
        run(["git", "clone", "--depth", "1", "--branch", VERSION, "--filter=blob:none", "--sparse",
             "https://github.com/ExpressLRS/ExpressLRS.git", src], check=True)
        run(["git", "-C", src, "sparse-checkout", "set", "src/python"], check=True)
    return tools


def firmware() -> tuple[Path, Path]:
    """Downloads the prebuilt ELRS firmware (what the ExpressLRS Configurator uses).
    Returns (folder containing hardware/, folder containing FCC/)."""
    fw = WORK / f"firmware-{VERSION}"
    if not fw.exists():
        say(f"Downloading ExpressLRS {VERSION} firmware")
        with urllib.request.urlopen(urllib.request.Request(f"{ARTIFACTORY}/index.json", headers={"User-Agent": "ExpressLRS-Configurator"}), timeout=30) as r:
            index = json.load(r)
        tags = index.get("tags", index)
        if VERSION not in tags:
            raise SystemExit(f"{VERSION} not in {ARTIFACTORY}/index.json (keys: {list(index)[:10]})")
        with urllib.request.urlopen(urllib.request.Request(f"{ARTIFACTORY}/{tags[VERSION]}/firmware.zip", headers={"User-Agent": "ExpressLRS-Configurator"}), timeout=120) as r:
            data = r.read()
        zipfile.ZipFile(io.BytesIO(data)).extractall(fw)
    hardware = next((p.parent.parent for p in fw.rglob("targets.json") if p.parent.name == "hardware"), None)
    fcc = next((p.parent for p in fw.rglob("FCC") if p.is_dir()), None)
    if not hardware or not fcc:
        raise SystemExit(f"Unexpected layout in {fw}: no hardware/targets.json or FCC/ folder")
    for name in ("Unified_ESP32C3_LR1121_RX", "Unified_ESP32C3_LR1121_TX"):
        if not (fcc / "FCC" / name / "firmware.bin").exists():
            raise SystemExit(f"{name} missing from the {VERSION} firmware: this version can't do RX-as-TX on an XR1")
    return hardware, fcc


def bridge_select(port: str, n: str):
    import serial
    with serial.Serial(port, 9600, timeout=1) as s:
        time.sleep(0.2)
        s.reset_input_buffer()
        s.write(f"SEL {n}\n".encode())
        reply = s.readline().decode(errors="replace").strip()
    if reply != f"OK SEL {n}":
        raise SystemExit(f"Bridge didn't answer 'SEL {n}' (got '{reply}'). Is the bridge firmware on the Teensy?")


def flash(role: str, port: str, tools: Path, hardware: Path, fdir: Path, reboot_cmd: bool) -> bool:
    n, extra, what = ROLES[role]
    say(f"Flashing {what}")
    bridge_select(port, n)
    method = ["--flash", "bf"] if reboot_cmd else ["--flash", "uart", "--baud", "115200"]
    cmd = [sys.executable, tools / "binary_configurator.py",
           "--dir", hardware, "--fdir", fdir, "--target", TARGET,
           "--phrase", PHRASE, "--domain", "fcc_915", *extra,
           *method, "--port", port, "--force"]
    ok = run(cmd).returncode == 0
    print(f"--- {what}: {'flashed' if ok else 'FAILED'}", flush=True)
    return ok


def watch_test(port: str, seconds: float) -> bool:
    import serial
    say(f"Loopback test output (up to {seconds:.0f} s). POWER-CYCLE BOTH XR1s NOW if you just flashed them.")
    end = time.time() + seconds
    passed = False
    with serial.Serial(port, 115200, timeout=1) as s:
        while time.time() < end and not passed:
            line = s.readline().decode(errors="replace").rstrip()
            if line:
                print(line, flush=True)
                passed = line.startswith("PASS")
    print("\nRESULT: " + ("PASS" if passed else "no PASS yet (see the lines above)"), flush=True)
    return passed


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--only", choices=["tx", "rx"], help="flash just one XR1")
    ap.add_argument("--test-only", action="store_true", help="don't flash, just run the loopback test")
    ap.add_argument("--no-reboot-cmd", action="store_true",
                    help="the XR1 is already in its bootloader (BIND held at power-on): plain UART flashing")
    ap.add_argument("--watch", type=float, default=180, help="seconds to wait for the test to PASS")
    args = ap.parse_args()
    need_pyserial()

    results = {}
    if not args.test_only:
        tools = elrs_tools()
        hardware, fdir = firmware()
        upload(BRIDGE, "the USB-serial bridge")
        port = teensy_port()
        for role in ([args.only] if args.only else ["tx", "rx"]):
            results[role] = flash(role, port, tools, hardware, fdir, not args.no_reboot_cmd)
        if not all(results.values()):
            failed = [ROLES[r][2] for r, ok in results.items() if not ok]
            raise SystemExit("Flashing failed for: " + ", ".join(failed) + ". See the output above.")

    upload(HERE, "the loopback test")
    ok = watch_test(teensy_port(), args.watch)
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
