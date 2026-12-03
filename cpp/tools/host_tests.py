#!/usr/bin/env python3
"""Build and run the host (PC) unit tests. No Teensy needed.

    python tools/host_tests.py

Needs a C++17 compiler (g++ or clang++) and the MAVLink C headers; the script
uses PlatformIO's downloaded copy if present, or clones them into .cache/.
"""
import os
import shutil
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
MAVLINK_COMMIT = "8d2386585671d65541b5b703a63d430176d4a15c"

# Everything that does not need Arduino (the Arduino-only parts compile to nothing here).
SOURCES = [
    "src/core/params.cpp",
    "src/drivers/ms5611/ms5611.cpp",
    "src/drivers/ms4525do/ms4525do.cpp",
    "src/drivers/gps/nmea_parser.cpp",
    "src/drivers/gps/gps_nmea.cpp",
    "src/drivers/radio/mavlink_radio.cpp",
    "src/drivers/servo/servo_outputs.cpp",
    "src/state_machine/state_machine.cpp",
    "src/state_machine/flight_rules.cpp",
    "src/state_machine/event_detector.cpp",
    "src/algorithms/estimator.cpp",
    "src/algorithms/controller.cpp",
    "src/algorithms/mixer.cpp",
    "src/app/flight_core.cpp",
    "src/services/console.cpp",
    "src/services/telemetry.cpp",
    "test/test_main.cpp",
    "test/test_drivers.cpp",
    "test/test_logic.cpp",
]


def mavlink_dir():
    for env in (ROOT / ".pio" / "libdeps").glob("*"):
        for d in env.glob("c_library_v2*"):
            if (d / "common" / "mavlink.h").exists():
                return d
    if os.environ.get("MAVLINK_DIR"):
        return Path(os.environ["MAVLINK_DIR"])
    cache = ROOT / ".cache" / "c_library_v2"
    if not (cache / "common" / "mavlink.h").exists():
        cache.parent.mkdir(exist_ok=True)
        subprocess.run(["git", "clone", "-q", "https://github.com/mavlink/c_library_v2.git", str(cache)], check=True)
        subprocess.run(["git", "-C", str(cache), "checkout", "-q", MAVLINK_COMMIT], check=True)
    return cache


def build_sim(cxx, mav):
    """Host simulation of bench_baro on a pseudo-terminal (Linux/macOS), for trying tools/bench.py."""
    out = ROOT / ".cache" / "sim_bench_baro"
    cmd = [cxx, "-std=gnu++17", "-O1", "-I", str(ROOT / "src"), "-I", str(ROOT / "test"), "-I", str(mav),
           str(ROOT / "test/sim_bench_baro.cpp"), str(ROOT / "src/drivers/ms5611/ms5611.cpp"),
           str(ROOT / "src/services/console.cpp"), str(ROOT / "src/core/params.cpp"), "-lutil", "-o", str(out)]
    if subprocess.run(cmd).returncode == 0:
        print(f"Built {out}. Run it, then: python tools/bench.py run baro --no-upload --auto --port <pty it prints>")
        return 0
    return 1


def main():
    cxx = os.environ.get("CXX") or shutil.which("g++") or shutil.which("clang++")
    if not cxx:
        print("No C++ compiler found (install g++/clang++ or MinGW on Windows).")
        return 2
    if "--sim" in sys.argv:
        (ROOT / ".cache").mkdir(exist_ok=True)
        return build_sim(cxx, mavlink_dir())
    out = ROOT / ".cache" / ("host_tests.exe" if os.name == "nt" else "host_tests")
    out.parent.mkdir(exist_ok=True)
    cmd = [cxx, "-std=gnu++17", "-O1", "-g", "-Wall", "-Wextra", "-Wno-unused-parameter",
           "-fsanitize=address,undefined" if sys.platform.startswith("linux") else "-O1",
           "-I", str(ROOT / "src"), "-I", str(ROOT / "test"), "-I", str(mavlink_dir()),
           *[str(ROOT / s) for s in SOURCES], "-o", str(out)]
    print(" ".join(cmd[:6]), "...")
    if subprocess.run(cmd).returncode:
        return 1
    return subprocess.run([str(out)]).returncode


if __name__ == "__main__":
    sys.exit(main())
