"""Checks the retry limits and how PlatformIO is found. No USB device is accessed.

Run from tools/:  python -m unittest test_firmware_upload
"""
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

import firmware_upload as upload


class UploadTests(unittest.TestCase):
    def run_upload(self, outcomes):
        self.loader_calls = 0

        def run(command, **kwargs):
            if command[0] == "rebooter":
                return subprocess.CompletedProcess(command, 1)
            self.loader_calls += 1
            result = outcomes[self.loader_calls - 1]
            if isinstance(result, Exception):
                raise result
            return subprocess.CompletedProcess(command, result)

        with patch.object(upload.subprocess, "run", side_effect=run), \
                patch.object(upload.time, "sleep") as sleep:
            result = upload.upload_hex("loader", "rebooter", "firmware.hex")
            return result, sleep.call_count

    def test_success_needs_one_attempt(self):
        self.assertEqual(self.run_upload([0]), (0, 0))
        self.assertEqual(self.loader_calls, 1)

    def test_two_failures_then_success(self):
        self.assertEqual(self.run_upload([1, 1, 0]), (0, 2))
        self.assertEqual(self.loader_calls, 3)

    def test_stops_after_third_failure(self):
        self.assertEqual(self.run_upload([1, 1, 1]), (1, 2))
        self.assertEqual(self.loader_calls, 3)

    def test_timeout_is_retried(self):
        self.assertEqual(self.run_upload([subprocess.TimeoutExpired("loader", 30), 0]), (0, 1))
        self.assertEqual(self.loader_calls, 2)


class FindPlatformIO(unittest.TestCase):
    """The README installs PlatformIO into .venv, which is not on PATH."""

    def find(self, importable, on_path, home):
        with patch.object(upload.importlib.util, "find_spec", return_value=object() if importable else None), \
                patch.object(upload.shutil, "which", return_value=on_path), \
                patch.object(upload.Path, "home", return_value=Path(home)):
            return upload.pio_command()

    def test_same_python_comes_first(self):
        self.assertEqual(self.find(True, "/usr/bin/pio", "/nowhere"), [sys.executable, "-m", "platformio"])

    def test_then_path(self):
        self.assertEqual(self.find(False, "/usr/bin/pio", "/nowhere"), ["/usr/bin/pio"])

    def test_then_the_vscode_install(self):
        with tempfile.TemporaryDirectory() as home:
            pio = Path(home) / ".platformio" / "penv" / ("Scripts/pio.exe" if upload.os.name == "nt" else "bin/pio")
            pio.parent.mkdir(parents=True)
            pio.touch()
            self.assertEqual(self.find(False, None, home), [str(pio)])

    def test_not_installed(self):
        self.assertIsNone(self.find(False, None, "/nowhere"))


if __name__ == "__main__":
    unittest.main()
