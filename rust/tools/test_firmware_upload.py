"""Regression checks for retry limits; no USB device is accessed."""
import subprocess
import unittest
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


if __name__ == "__main__":
    unittest.main()
