"""PlatformIO hook: build the ELF with cargo instead of PlatformIO's C/C++ build.

PlatformIO still makes the HEX from the ELF and uploads it with teensy-cli.
"""
import os
import shlex
import shutil
import subprocess
import sys
from pathlib import Path

from SCons.Script import AlwaysBuild, Import

Import("env")
ROOT = Path(env.subst("$PROJECT_DIR"))
TARGET = "thumbv7em-none-eabihf"


def cargo_env():
    proc = os.environ.copy()
    cargo = shutil.which("cargo") or str(Path.home() / ".cargo" / "bin" / ("cargo.exe" if os.name == "nt" else "cargo"))
    if not Path(cargo).exists():
        raise RuntimeError("Rust is not installed: get rustup from https://rustup.rs, then rerun.")
    proc["PATH"] = str(Path(cargo).parent) + os.pathsep + proc.get("PATH", "")
    proc["CARGO_TARGET_DIR"] = str(ROOT / "target")
    try:  # firmware version shown by the "hello" command
        rev = subprocess.check_output(["git", "describe", "--always", "--dirty"], cwd=ROOT, text=True).strip()
        proc["AP_BUILD_VERSION"] = rev
    except Exception:
        pass
    return cargo, proc


def build(target, source, env):
    cargo, proc = cargo_env()
    args = shlex.split(env.GetProjectOption("custom_cargo"))
    cmd = [cargo, "build", "--release", "-p", "firmware", "--target", TARGET, *args]
    print(" ".join(cmd))
    if subprocess.run(cmd, cwd=ROOT, env=proc).returncode:
        return 1
    elf = ROOT / "target" / TARGET / "release" / args[args.index("--bin") + 1]
    out = Path(str(target[0]))
    out.parent.mkdir(parents=True, exist_ok=True)
    shutil.copy2(elf, out)
    return 0


def cargo_program(env):
    prog = env.Command("$BUILD_DIR/${PROGNAME}.elf", [], env.VerboseAction(build, "cargo build ($PIOENV)"))
    AlwaysBuild(prog)  # cargo decides what is stale
    env.Replace(PIOMAINPROG=prog)
    # The Teensy builder depends on this alias when producing HEX files.
    # Replacing BuildProgram also replaces its responsibility to register it.
    AlwaysBuild(env.Alias(
        "checkprogsize", prog,
        env.VerboseAction(env.CheckUploadSize, "Checking size $PIOMAINPROG"),
    ))
    return prog


env.AddMethod(cargo_program, "BuildProgram")


def host_tests(target, source, env):
    cargo, proc = cargo_env()
    return subprocess.run([cargo, "test", "-p", "autopilot"], cwd=ROOT, env=proc).returncode


env.AddCustomTarget("host_tests", None, env.VerboseAction(host_tests, "cargo test (host)"),
                    title="Host tests", description="Driver/logic unit tests on the PC")
