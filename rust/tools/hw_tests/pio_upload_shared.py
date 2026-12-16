"""PlatformIO extra script for the small test sketches in tools/hw_tests/.

Gives them the same upload as the main project: soft reboot (so you don't have
to press the button), then up to three loader attempts, 3 s apart.
Use with:   extra_scripts = pre:../pio_upload_shared.py
"""
from pathlib import Path
import subprocess
import sys

Import("env")  # noqa: F821  (provided by PlatformIO/SCons)

tool_dir = env.PioPlatform().get_package_dir("tool-teensy")  # noqa: F821
if tool_dir:
    project = Path(env.subst("$PROJECT_DIR")).resolve()  # noqa: F821
    root = next(p for p in [project, *project.parents] if (p / "tools" / "firmware_upload.py").exists())
    suffix = ".exe" if sys.platform == "win32" else ""
    args = [
        env.subst("$PYTHONEXE"),  # noqa: F821
        str(root / "tools" / "firmware_upload.py"),
        "--loader", str(Path(tool_dir) / ("teensy_loader_cli" + suffix)),
        "--rebooter", str(Path(tool_dir) / ("teensy_reboot" + suffix)),
    ]
    if sys.platform == "win32":
        command = subprocess.list2cmdline(args)
    else:
        import shlex
        command = shlex.join(args)
    env.Replace(UPLOAD_PROTOCOL="custom", UPLOADCMD=command + ' "$SOURCE"')  # noqa: F821
