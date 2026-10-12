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

    def test_tick_reports_rejected_gains_as_err(self):
        # 稳定门否决的增益不得带 OK 前缀（修复前 invalid tick 也打印 OK Kp=...）
        link = self.actual_link()
        r = link.cmd("tick 0 0 0 12 0 1.6 8.6")  # dt=0 → 输入非法冻结
        self.assertTrue(r.startswith("ERR"), r)
        self.assertIn("freezeReason=7", r)
        r = link.cmd("tick 10 9 1 12 0.02 9.9 9.9")  # 合法 tick 不受影响
        self.assertTrue(r.startswith("OK Kp="), r)
        self.assertIn("valid=1", r)
        self.assertTrue(link.cmd("baseline 0.2 8").startswith("OK"))
        self.assertTrue(link.cmd("forcegains 1000 1000").startswith("OK"))
        r = link.cmd("tick 10 9.5 1 12 0.02 9.9 9.9 0 1 0.2 1")  # 危险中心被门拦下
        self.assertTrue(r.startswith("ERR"), r)
        self.assertIn("freezeReason=6", r)

    def test_oversized_line_is_rejected_not_split_into_commands(self):
        # 超 1023 字节的行必须整条报错丢弃（修复前残余被拆成第二条命令静默执行）。
        # DebugLink 本地拦截超长命令，这里绕过它直接驱动裸进程。
        exe = Path(os.environ.get("AR_TUNER_DEBUG_EXE", TOOLS.parent / "build/tools/ar_tuner_debug"))
        if not exe.is_file():
            self.skipTest(f"先构建 ar_tuner_debug: {exe}")
        long_line = "status" + " " * 1100 + "reset"
        result = subprocess.run([str(exe)],
                                input="forcegrad 2 3\n" + long_line + "\nstatus\nquit\n",
                                text=True, capture_output=True, timeout=5, check=True)
        lines = result.stdout.splitlines()
        self.assertEqual(len(lines), 3, lines)  # 每条输入行恰好一条响应
        self.assertTrue(lines[0].startswith("OK"), lines)
        self.assertTrue(lines[1].startswith("ERR"), lines)
        self.assertTrue(lines[2].startswith("OK curKp="), lines)
        fields = dict(kv.split("=", 1) for kv in lines[2].split()[1:] if "=" in kv)
        self.assertEqual(float(fields["gradKp"]), 2.0)  # 残余 reset 未执行
        self.assertEqual(float(fields["gradKd"]), 3.0)

    def test_malformed_number_and_extra_tokens_are_rejected(self):
        link = self.actual_link()
        self.assertTrue(link.cmd("baseline 0.2 8").startswith("OK"))
        self.assertTrue(link.cmd("forceenabled 1").startswith("OK"))
        self.assertTrue(link.cmd("accum 1 0.5 1").startswith("OK"))
        # 畸形可选参数：报错，而不是静默把缺省 valid=1 写成 0 翻成回退
        r = link.cmd("settle x")
        self.assertTrue(r.startswith("ERR"), r)
        self.assertEqual(link.status()["settledWindows"], 0)
        self.assertTrue(link.cmd("settle 1 0.2 8").startswith("OK"))  # 合法用法不受影响
        self.assertEqual(link.status()["settledWindows"], 1)
        # 尾垃圾 / 十六进制浮点 / 多余 token 一律报错
        self.assertTrue(link.cmd("clamp 12abc 10").startswith("ERR"))
        self.assertTrue(link.cmd("setparam zeta 0.9xyz").startswith("ERR"))
        self.assertTrue(link.cmd("forceenabled 0x1p4").startswith("ERR"))
        self.assertTrue(link.cmd("status bogus extra tokens").startswith("ERR"))
        self.assertTrue(link.cmd("forcegains 1 2 3").startswith("ERR"))
        # 既有合法用法不受误伤
        self.assertTrue(link.cmd("setparam zeta 0.9").startswith("OK"))

    def test_rejected_primitives_report_err_not_ok(self):
        link = self.actual_link()
        # 未启用时 dither/step 不动作、空窗口 settle 不结算：回报拒绝而非 OK
        self.assertTrue(link.cmd("dither 1 1").startswith("ERR"))
        self.assertTrue(link.cmd("step 1.6 8.6").startswith("ERR"))
        self.assertTrue(link.cmd("settle 1 0.2 8").startswith("ERR"))
        # 非有限样本被丢弃也回报拒绝
        self.assertTrue(link.cmd("accum nan 0").startswith("ERR"))
        self.assertEqual(link.status()["sampleCount"], 0)
        # enabled=0 时合法样本仍入窗（调试原语语义），回报 OK
        self.assertTrue(link.cmd("baseline 0.2 8").startswith("OK"))
        self.assertTrue(link.cmd("accum 1 0.5 1").startswith("OK"))
        self.assertEqual(link.status()["sampleCount"], 1)

    def test_reset_forcebase_forcephase_bypass_commands(self):
        # 三条 CLI 旁路命令后的 status 字段回归（原无覆盖）
        link = self.actual_link()
        self.assertTrue(link.cmd("forcephase 1.5").startswith("OK"))
        self.assertAlmostEqual(link.status()["phase"], 1.5)
        self.assertTrue(link.cmd("baseline 0.2 8").startswith("OK"))
        self.assertTrue(link.cmd("forceenabled 1").startswith("OK"))
        self.assertTrue(link.cmd("accum 1 0.5 1").startswith("OK"))
        self.assertTrue(link.cmd("forcegrad 2 3").startswith("OK"))
        self.assertTrue(link.cmd("forcebase 1.7 9.0").startswith("OK"))
        s = link.status()
        self.assertEqual((s["baseKp"], s["baseKd"], s["established"]), (1.7, 9.0, 1))
        self.assertEqual((s["curKp"], s["curKd"]), (1.7, 9.0))
        # forcebase 与 establish_baseline 一致重锚 ESC 测量状态（修复前原样保留）
        self.assertEqual((s["samples"], s["demodN"], s["gradKp"], s["gradKd"]), (0, 0, 0.0, 0.0))
        self.assertEqual((s["baseK"], s["baseT"]), (0.2, 8.0))  # 漂移锚点保持既有模型
        self.assertTrue(link.cmd("reset").startswith("OK"))
        s = link.status()
        self.assertEqual((s["established"], s["curKp"], s["phase"], s["sampleCount"]), (0, 0.0, 0.0, 0))


if __name__ == "__main__":
    unittest.main()
