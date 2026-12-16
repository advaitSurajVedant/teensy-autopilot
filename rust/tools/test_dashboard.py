"""Opens the dashboard without a board: the window builds, the upload uses the PlatformIO that the
README installs, and the Console tab talks to the Rust flight firmware.

Run from tools/:  python -m unittest test_dashboard      (Linux without a screen: xvfb-run -a python ...)
"""
import sys
import tempfile
import tkinter as tk
import unittest
from pathlib import Path
from unittest.mock import patch

import test_bench as dashboard


class FakeLink:
    """A serial port that remembers what was sent."""

    def __init__(self):
        self.sent = b""

    def write(self, data):
        self.sent += data

    def close(self):
        pass


class Dashboard(unittest.TestCase):
    def setUp(self):
        self.folder = tempfile.TemporaryDirectory()
        self.no_ports = patch.object(dashboard.list_ports, "comports", return_value=[])
        self.no_ports.start()
        self.root = tk.Tk()
        self.app = dashboard.TestBench(self.root, None)
        self.app.log_dir = Path(self.folder.name)
        self.root.update()

    def tearDown(self):
        self.app.link = None
        for log in (self.app.ui_log, self.app.log_file, self.app.packet_csv):
            if log:
                log.close()  # Windows can't delete the folder while one is open
        for job in self.root.tk.call("after", "info"):
            self.root.after_cancel(job)
        self.root.destroy()
        self.no_ports.stop()
        self.folder.cleanup()

    def console(self):
        return self.app.console_text.get("1.0", "end")

    def test_every_tab_draws(self):
        for tab in self.app.tabs.tabs():
            self.app.tabs.select(tab)
            self.root.update()
            self.app._tick(dashboard.time.monotonic())
        self.assertFalse(self.app.errors_seen)

    def test_console_works_with_the_rust_firmware(self):
        self.app.link = FakeLink()
        self.app.lines.put("#hello,flight,rust,dev")
        self.app.handle_lines(dashboard.time.monotonic())
        self.assertTrue(self.app.rust())
        self.app.console_cmd("i2c scan")
        self.assertIn(b"i2c scan\n", self.app.link.sent)
        self.app.lines.put("#i2c_scan,123,0x28,0x29,0x4A,0x77")
        self.app.handle_lines(dashboard.time.monotonic())
        self.assertIn("0x28,0x29,0x4A,0x77", self.console())

    def test_console_says_why_when_nothing_is_connected(self):
        self.app.console_cmd("status")
        self.assertIn("not connected", self.console())

    def test_upload_uses_this_pythons_platformio(self):
        with patch.object(dashboard, "pio_command", return_value=[sys.executable, "-m", "platformio"]), \
                patch.object(dashboard.subprocess, "Popen") as popen:
            popen.return_value.stdout = []
            popen.return_value.wait.return_value = 0
            self.app.upload_worker(dashboard.pio_command(), "rust")
        command, where = popen.call_args.args[0], popen.call_args.kwargs["cwd"]
        self.assertEqual(command, [sys.executable, "-m", "platformio", "run", "-e", "flight", "-t", "upload"])
        self.assertEqual(where, dashboard.ROOT)


if __name__ == "__main__":
    unittest.main()
