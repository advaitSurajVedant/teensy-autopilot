"""Use the same bounded, retrying Teensy upload for every PlatformIO entry point."""
from pathlib import Path
import subprocess
import sys

Import("env")
tool_dir = Path(env.PioPlatform().get_package_dir("tool-teensy"))
suffix = ".exe" if sys.platform == "win32" else ""
args = [
    env.subst("$PYTHONEXE"),
    str(Path(env.subst("$PROJECT_DIR")) / "tools" / "firmware_upload.py"),
    "--loader", str(tool_dir / ("teensy_loader_cli" + suffix)),
    "--rebooter", str(tool_dir / ("teensy_reboot" + suffix)),
]
if sys.platform == "win32":
    command = subprocess.list2cmdline(args)
else:
    import shlex
    command = shlex.join(args)
# Replace reboot and upload together so direct pio uploads cannot bypass retries.
env.Replace(UPLOAD_PROTOCOL="custom", UPLOADCMD=command + ' "$SOURCE"')
