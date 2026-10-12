"""Line framing and bounded lifetime of the local debug monitor subprocess."""
import concurrent.futures
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import threading
import time
import unittest

os.environ.setdefault("PLOT_SIM_AGG", "1")
TOOLS = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(TOOLS))
from tuner_debug_monitor import DebugLink


class DebugProtocolTests(unittest.TestCase):
    def fake_link(self, body, timeout=0.2):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        script = Path(folder.name) / "debug-server"
        script.write_text(f"#!{sys.executable}\nimport sys, time\n" + body)
        script.chmod(0o700)
        link = DebugLink(str(script), timeout=timeout)
        self.addCleanup(link.close)
        return link

    def actual_link(self):
        exe = Path(os.environ.get("AR_TUNER_DEBUG_EXE", TOOLS.parent / "build/tools/ar_tuner_debug"))
        if not exe.is_file():
            self.skipTest(f"先构建 ar_tuner_debug: {exe}")
        link = DebugLink(str(exe))
        self.addCleanup(link.close)
        return link

    def test_help_status_j_status_have_correct_response_boundaries(self):
        link = self.actual_link()
        help_response = link.cmd("help")
        self.assertTrue(help_response.startswith("OK help="), help_response)
        self.assertIn("\\n", help_response)
        self.assertNotIn("\n", help_response)
        self.assertIn("curKp=", link.cmd("status"))
        self.assertTrue(link.cmd("j").startswith("OK J="))
        self.assertIn("currentJ", link.status())
        result = subprocess.run([link.proc.args[0]], input="help\nstatus\nquit\n",
                                text=True, capture_output=True, timeout=3, check=True)
        self.assertIn("---- 观测 ----\n", result.stdout)
        self.assertEqual(sum(line.startswith("OK curKp=") for line in result.stdout.splitlines()), 1)

    def test_concurrent_help_and_polling_do_not_cross_responses(self):
        link = self.actual_link()
        commands = ["help", "status", "j"] * 20
        with concurrent.futures.ThreadPoolExecutor(max_workers=4) as pool:
            responses = list(pool.map(link.cmd, commands))
        for command, response in zip(commands, responses):
            expected = {"help": "OK help=", "status": "OK curKp=", "j": "OK J="}[command]
            self.assertTrue(response.startswith(expected), (command, response))

    def test_status_keeps_old_fields_and_appends_complete_window_statistics(self):
        link = self.actual_link()
        self.assertTrue(link.cmd("baseline 0.2 8").startswith("OK"))
        self.assertTrue(link.cmd("accum 1 0 1").startswith("OK"))
        status = link.status()
        for field in ("curKp", "phase", "win", "demodN", "samples", "refAge", "currentJ",
                      "elapsedSec", "sampleCount", "lastWindowSec", "lastWindowSamples",
                      "settledWindows", "acceptedWindows", "revertedWindows", "escActive", "freezeReason"):
            self.assertIn(field, status)
        self.assertEqual(status["sampleCount"], 1)
        self.assertAlmostEqual(status["elapsedSec"], 0.02)
        self.assertEqual(status["settledWindows"], status["acceptedWindows"] + status["revertedWindows"])

    def test_timeout_invalidates_link_so_late_reply_cannot_be_reused(self):
        link = self.fake_link("sys.stdin.readline()\ntime.sleep(5)\nprint('OK late=1', flush=True)\n")
        start = time.monotonic()
        self.assertIn("超时", link.cmd("status"))
        self.assertLess(time.monotonic() - start, 1)
        self.assertIn("断开", link.cmd("j"))
        link.close()
        self.assertIsNotNone(link.proc.poll())

    def test_eof_returns_error_without_waiting_for_timeout(self):
        link = self.fake_link("sys.stdin.readline()\nsys.exit(0)\n", timeout=1)
        start = time.monotonic()
        self.assertIn("EOF", link.cmd("status"))
        self.assertLess(time.monotonic() - start, 0.8)
        self.assertIsNone(link.status())

    def test_partial_line_at_eof_is_not_accepted_as_response(self):
        link = self.fake_link("sys.stdin.readline()\nsys.stdout.write('OK curKp=1')\nsys.stdout.flush()\n")
        self.assertIn("不完整", link.cmd("status"))
        self.assertIsNone(link.status())

    def test_partial_line_without_eof_times_out(self):
        link = self.fake_link("sys.stdin.readline()\nsys.stdout.write('OK half')\nsys.stdout.flush()\ntime.sleep(5)\n")
        start = time.monotonic()
        self.assertIn("超时", link.cmd("status"))
        self.assertLess(time.monotonic() - start, 1)

    def test_close_interrupts_pending_request_without_waiting_for_request_lock(self):
        link = self.fake_link("sys.stdin.readline()\ntime.sleep(5)\n", timeout=4)
        responses = []
        worker = threading.Thread(target=lambda: responses.append(link.cmd("status")))
        worker.start()
        time.sleep(0.05)
        start = time.monotonic()
        link.close()
        worker.join(timeout=1)
        self.assertLess(time.monotonic() - start, 1)
        self.assertFalse(worker.is_alive())
        self.assertTrue(responses[0].startswith("ERR"))
        self.assertIsNotNone(link.proc.poll())
        link.close()  # Idempotent after an interrupted read.

    def test_unresponsive_quit_has_bounded_cleanup(self):
        link = self.fake_link("sys.stdin.readline()\ntime.sleep(5)\n")
        start = time.monotonic()
        link.close()
        self.assertLess(time.monotonic() - start, 1)
        self.assertIsNotNone(link.proc.poll())

    def test_multiple_commands_and_oversized_requests_are_rejected_locally(self):
        link = self.actual_link()
        for command in ("", "status\nj", "status\rj", "x" * 1001):
            self.assertTrue(link.cmd(command).startswith("ERR"))
        self.assertIn("curKp=", link.cmd("status"))


if __name__ == "__main__":
    unittest.main()
