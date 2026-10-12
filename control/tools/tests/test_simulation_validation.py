"""Regression tests for observation validity, CLI errors and C/Python agreement."""
import argparse
import importlib.util
import math
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

os.environ.setdefault("MPLBACKEND", "Agg")
TOOLS = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location("plot_sim", TOOLS / "plot_sim.py")
plot = importlib.util.module_from_spec(spec)
spec.loader.exec_module(plot)

SIM = TOOLS.parent / "build/sim/ar_sim"
FIXTURE = TOOLS.parent / "build/sim/ar_sim_metrics_fixture"


class SimulationValidation(unittest.TestCase):
    def run_sim(self, *args):
        return subprocess.run([str(SIM), *args], text=True, capture_output=True, timeout=15)

    def fixture(self, kind):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "observations.csv"
            out = subprocess.run([str(FIXTURE), kind, str(path)], text=True,
                                 capture_output=True, check=True, timeout=10)
            fields = out.stdout.split()
            c = dict(zip(("overshoot_pct", "settle_s", "ess_1sigma", "ess_bias", "rudder_freq"),
                         map(float, fields[1:])))
            c["status"] = fields[0]
            py = plot.compute_metrics(plot.load_csv(path))
            return c, py

    def test_c_python_metrics_and_step_direction(self):
        for case in ("positive", "negative", "offset", "wrap", "delayed"):
            with self.subTest(case=case):
                c, py = self.fixture(case)
                self.assertEqual(c["status"], "PASS")
                self.assertEqual(py["status"], c["status"])
                self.assertAlmostEqual(c["settle_s"], 1.98, places=9)
                self.assertAlmostEqual(c["overshoot_pct"], 2.0, places=9)
                for key in ("overshoot_pct", "settle_s", "ess_1sigma", "ess_bias", "rudder_freq"):
                    self.assertAlmostEqual(c[key], py[key], places=9)

    def test_zero_crossings_make_excess_frequency_fail(self):
        c, py = self.fixture("crossings")
        self.assertEqual(c["rudder_freq"], 6.5)
        self.assertEqual(py["rudder_freq"], 6.5)
        self.assertEqual(c["status"], "FAIL")
        self.assertEqual(py["status"], "FAIL")

    def test_unsettled_trace_is_not_a_short_success(self):
        c, py = self.fixture("unsettled")
        self.assertEqual(c["status"], "FAIL")
        self.assertEqual(py["status"], "FAIL")
        self.assertTrue(math.isinf(c["settle_s"]))
        self.assertTrue(math.isinf(py["settle_s"]))

    def test_nonfinite_observations_invalid(self):
        c, py = self.fixture("nan")
        self.assertEqual(c["status"], "INVALID")
        self.assertEqual(py["status"], "INVALID")

    def test_truncated_capture_invalid_for_declared_duration(self):
        c, _ = self.fixture("missing")
        self.assertEqual(c["status"], "INVALID")

    def test_empty_and_no_step_python_observations_invalid(self):
        import numpy as np
        self.assertEqual(plot.compute_metrics({})["status"], "INVALID")
        data = {key: np.zeros(1500) for key in plot.COLUMNS}
        data["t"] = np.arange(1500) * .02
        self.assertEqual(plot.compute_metrics(data)["status"], "INVALID")

    def test_invalid_cli_observations_and_numeric_arguments(self):
        for args in (("--all", "--seconds", ".001"), ("--all", "--seconds", "9"),
                     ("--all", "--seconds", "29.9"), ("--esc", "--leg", ".001"),
                     ("--tune", "--leg", ".001"), ("--seconds", "inf"),
                     ("--K", "nan"), ("--T", "-1"), ("--sea", "4"),
                     ("--speed", "101"), ("--seconds", "1e100")):
            with self.subTest(args=args):
                out = self.run_sim(*args)
                self.assertEqual(out.returncode, 2, out.stdout + out.stderr)
                self.assertIn("INVALID", out.stdout + out.stderr)
                self.assertNotIn("ALL PASS", out.stdout)

    def test_short_esc_cannot_pass_without_windows(self):
        out = self.run_sim("--esc", "--seconds", "40")
        self.assertEqual(out.returncode, 2, out.stdout + out.stderr)
        self.assertIn("settled=0", out.stdout)
        self.assertIn("INVALID", out.stdout)

    def test_output_open_and_write_failures(self):
        with tempfile.TemporaryDirectory() as tmp:
            out = self.run_sim("--out", str(Path(tmp) / "missing/out.csv"))
            self.assertEqual(out.returncode, 3)
            self.assertNotIn("CSV 导出:", out.stdout)
        if Path("/dev/full").exists():
            out = self.run_sim("--out", "/dev/full")
            self.assertEqual(out.returncode, 3)
            self.assertNotIn("CSV 导出:", out.stdout)

    def test_real_step_csv_matches_displayed_metrics(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "step.csv"
            out = self.run_sim("--out", str(path))
            self.assertIn(out.returncode, (0, 1), out.stdout + out.stderr)
            py = plot.compute_metrics(plot.load_csv(path))
            row = next(line for line in out.stdout.splitlines() if line.startswith("step_typical"))
            tokens = row.split()
            self.assertEqual(py["status"], tokens[-1])
            self.assertAlmostEqual(py["settle_s"], float(tokens[4].rstrip("s")), delta=.011)
            self.assertAlmostEqual(py["rudder_freq"], float(tokens[7]), delta=.011)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(add_help=False)
    parser.add_argument("--sim", type=Path)
    parser.add_argument("--fixture", type=Path)
    args, remaining = parser.parse_known_args()
    SIM = args.sim or SIM
    FIXTURE = args.fixture or FIXTURE
    unittest.main(argv=[sys.argv[0], *remaining])
