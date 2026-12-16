"""Shared upload path: three loader attempts, three seconds apart, 30 s per attempt.

PlatformIO invokes this for direct uploads and both host test tools. Retries live
at the loader level so builds are not repeated and retry loops never multiply.
"""
from pathlib import Path
import argparse
import importlib.util
import os
import shutil
import subprocess
import sys
import time

ROOT = Path(__file__).resolve().parents[1]
ATTEMPTS = 3
RETRY_DELAY_S = 3
UPLOAD_TIMEOUT_S = 30


def pio_command():
    """How to run PlatformIO, as a command list, or None if it isn't installed.

    The README installs it into .venv, which isn't on PATH, so the Python running this
    script is tried first. After that: PATH, then the copy VS Code's extension installs.
    """
    if importlib.util.find_spec("platformio"):
        return [sys.executable, "-m", "platformio"]
    installed = Path.home() / ".platformio" / "penv" / ("Scripts/pio.exe" if os.name == "nt" else "bin/pio")
    pio = shutil.which("pio") or (str(installed) if installed.exists() else None)
    return [pio] if pio else None


def upload_firmware(environment):
    pio = pio_command()
    if not pio:
        raise SystemExit("PlatformIO not found. Install it with: pip install platformio")
    print(f"Building and uploading '{environment}' with PlatformIO (up to 3 upload attempts) ...", flush=True)
    result = subprocess.run([*pio, "run", "-e", environment, "-t", "upload"], cwd=ROOT)
    if result.returncode:
        raise SystemExit("Build/upload failed. Uploads retry three times; if the loader kept waiting, press the Teensy's button.")


def upload_hex(loader, rebooter, firmware, timeout=UPLOAD_TIMEOUT_S):
    for attempt in range(1, ATTEMPTS + 1):
        print(f"Teensy upload attempt {attempt}/{ATTEMPTS}", flush=True)
        try:
            # Already in bootloader mode is fine: try the loader even if reboot
            # finds no running application. Some firmware cannot soft-reboot.
            subprocess.run([rebooter, "-s"], timeout=10, check=False)
        except (subprocess.TimeoutExpired, OSError) as error:
            print(f"Reboot request: {error}; trying the bootloader.", flush=True)
        try:
            result = subprocess.run(
                [loader, "--mcu=TEENSY41", "-w", "-s", "-v", firmware],
                timeout=timeout, check=False,
            )
            if result.returncode == 0:
                print(f"Teensy upload succeeded on attempt {attempt}/{ATTEMPTS}", flush=True)
                return 0
        except (subprocess.TimeoutExpired, OSError) as error:
            print(f"Upload attempt {attempt}: {error}", flush=True)
        if attempt < ATTEMPTS:
            print(f"Retrying upload in {RETRY_DELAY_S} seconds ...", flush=True)
            time.sleep(RETRY_DELAY_S)
    print("Teensy upload failed after 3 attempts. If waiting for the board, press its button.", flush=True)
    return 1


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--loader", required=True)
    parser.add_argument("--rebooter", required=True)
    parser.add_argument("--wait-forever", action="store_true", help="operator-assisted recovery: wait for the button without a timeout")
    parser.add_argument("firmware")
    args = parser.parse_args()
    raise SystemExit(upload_hex(args.loader, args.rebooter, args.firmware,
                               timeout=None if args.wait_forever else UPLOAD_TIMEOUT_S))
