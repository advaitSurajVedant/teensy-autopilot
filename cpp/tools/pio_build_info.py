"""PlatformIO pre-script: stamp the firmware with `git describe` so every
log and bench report says exactly which code produced it."""
import subprocess

Import("env")  # noqa: F821  (provided by PlatformIO)

try:
    version = subprocess.check_output(
        ["git", "describe", "--always", "--dirty", "--tags"],
        cwd=env.subst("$PROJECT_DIR"), stderr=subprocess.DEVNULL, text=True).strip()
except Exception:
    version = "nogit"

env.Append(CPPDEFINES=[("AP_BUILD_VERSION", '\\"%s\\"' % version)])
