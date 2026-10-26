"""Run: MPLBACKEND=Agg python3 -m unittest discover -s control/tools/tests -v"""

import argparse
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

os.environ.setdefault("MPLBACKEND", "Agg")
os.environ.setdefault("PLOT_SIM_AGG", "1")
os.environ.setdefault("ANIM_SIM_AGG", "1")
TOOLS = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(TOOLS))
import animate_sim  # noqa: E402
import plot_convergence  # noqa: E402
import tuner_debug_monitor  # noqa: E402

STEP_HEADER = "index,t,heading,headingRef,rudderCmd,rudderAct,rate,error,Kp,Kd,mode"
STEP_ROWS = [
    "0,0.0,0.0,10.0,0.0,0.0,0.0,-10.0,1.6,8.6,1",
    "1,0.02,0.02,10.0,0.5,0.4,1.0,-9.98,1.6,8.6,1",
    "2,0.04,0.06,10.0,0.6,0.5,2.0,-9.94,1.6,8.6,1",
]
TUNE_HEADER = ("index,t,psi,psiRef,rudderCmd,rudderAct,rate,error,Kp,Kd,"
               "KpCenter,KdCenter,Khat,That,identValid,baseline,Jwindow,winIndex,settle")
TUNE_ROWS = [
    "0,0.0,0.0,10.0,0.0,0.0,0.0,-10.0,1.6,8.6,1.6,8.6,0.1,5.0,0,0,0.0,0,0",
    "1,0.02,0.02,10.0,0.5,0.4,1.0,-9.98,1.6,8.6,1.6,8.6,0.1,5.0,0,0,0.0,0,0",
    "2,0.04,0.06,10.0,0.6,0.5,2.0,-9.94,1.6,8.6,1.6,8.6,0.1,5.0,1,1,12.5,0,1",
]


def run_tool(script, *args):
    return subprocess.run([sys.executable, str(TOOLS / script), *map(str, args)],
                          capture_output=True, text=True, timeout=30, env=os.environ.copy())


class PlotSimOutputTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.dir = Path(self.temp.name)

    def write_step(self, name, rows=STEP_ROWS):
        path = self.dir / name
        path.write_text(STEP_HEADER + "\n" + "\n".join(rows) + "\n", encoding="utf-8")
        return path

    def test_multifile_polar_saves_both_figures(self):
        a, b = self.write_step("a.csv"), self.write_step("b.csv")
        for extra in ((), ("--grid",)):
            with self.subTest(extra=extra):
                out = self.dir / ("cmp.png" if not extra else "grid.png")
                polar = out.with_name(out.stem + "_polar" + out.suffix)
                result = run_tool("plot_sim.py", a, b, "--polar", *extra, "-o", out)
                self.assertEqual(result.returncode, 0, result.stderr)
                self.assertTrue(out.is_file())
                self.assertTrue(polar.is_file(), "多文件 + --polar 时极坐标图与主图必须分开保存")

    def test_single_file_polar_still_saves_both(self):
        a = self.write_step("a.csv")
        out = self.dir / "one.png"
        result = run_tool("plot_sim.py", a, "--polar", "-o", out)
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertTrue(out.is_file())
        self.assertTrue((self.dir / "one_polar.png").is_file())

    def test_multifile_plain_overlay_saves_single_figure(self):
        a, b = self.write_step("a.csv"), self.write_step("b.csv")
        out = self.dir / "cmp.png"
        result = run_tool("plot_sim.py", a, b, "-o", out)
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertTrue(out.is_file())
        self.assertFalse((self.dir / "cmp_polar.png").exists())

    def test_no_multipane_without_polar_rejects_out(self):
        a = self.write_step("a.csv")
        blank = self.dir / "blank.png"
        result = run_tool("plot_sim.py", a, "--no-multipane", "-o", blank)
        self.assertEqual(result.returncode, 2)
        self.assertIn("--no-multipane", result.stderr)
        self.assertFalse(blank.exists(), "不得再产出空白 PNG 假成功")

    def test_empty_csv_rejected(self):
        empty = self.write_step("empty.csv", rows=[])
        result = run_tool("plot_sim.py", empty, "-o", self.dir / "empty.png")
        self.assertEqual(result.returncode, 1)
        self.assertIn("INVALID", result.stderr)
        self.assertFalse((self.dir / "empty.png").exists())


class AnimateSimTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.dir = Path(self.temp.name)

    def write_step(self, name, rows=STEP_ROWS):
        path = self.dir / name
        path.write_text(STEP_HEADER + "\n" + "\n".join(rows) + "\n", encoding="utf-8")
        return path

    def test_nan_csv_renders_gif(self):
        rows = STEP_ROWS[:2] + ["2,0.04,0.06,10.0,nan,0.5,2.0,-9.94,1.6,8.6,1"]
        data = animate_sim.load_csv(self.write_step("nan.csv", rows))
        self.assertTrue(len(data["t"]) >= 2)
        out = self.dir / "nan.gif"
        animate_sim.animate(data, str(out), fps=10, speed=1.0, polar=True)
        self.assertGreater(out.stat().st_size, 0)

    def test_malformed_cell_rejected(self):
        rows = STEP_ROWS[:2] + ["2,0.04,oops,10.0,0.6,0.5,2.0,-9.94,1.6,8.6,1"]
        path = self.write_step("bad.csv", rows)
        with self.assertRaisesRegex(ValueError, r":4: 无效的采样行"):
            animate_sim.load_csv(path)
        result = run_tool("animate_sim.py", path, "-o", self.dir / "bad.gif")
        self.assertEqual(result.returncode, 1)
        self.assertIn("INVALID", result.stderr)
        self.assertNotIn("Traceback", result.stderr)

    def test_short_row_rejected(self):
        rows = STEP_ROWS[:2] + ["2,0.04,0.06"]
        path = self.write_step("short.csv", rows)
        with self.assertRaisesRegex(ValueError, r":4: 采样行缺列"):
            animate_sim.load_csv(path)
        result = run_tool("animate_sim.py", path, "-o", self.dir / "short.gif")
        self.assertEqual(result.returncode, 1)
        self.assertIn("INVALID", result.stderr)
        self.assertNotIn("Traceback", result.stderr)

    def test_mmg_extended_columns_csv_accepted(self):
        """MMG 模式 CSV 在列尾追加 u,v,x,y,nps（16 列）：
        必需列齐全即被 load_csv 正常加载，增列被静默忽略（不破坏既有工具链）。"""
        header = STEP_HEADER + ",u,v,x,y,nps"
        rows = [r + ",1.17,0.0,0.0,0.0,17.95" for r in STEP_ROWS]
        path = self.dir / "mmg.csv"
        path.write_text(header + "\n" + "\n".join(rows) + "\n", encoding="utf-8")
        data = animate_sim.load_csv(path)
        self.assertEqual(len(data["t"]), 3)
        self.assertAlmostEqual(data["heading"][1], 0.02)
        result = run_tool("plot_sim.py", path, "-o", self.dir / "mmg.png")
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertTrue((self.dir / "mmg.png").is_file())


class PlotConvergenceTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.dir = Path(self.temp.name)

    def write_tune(self, name, rows=TUNE_ROWS):
        path = self.dir / name
        path.write_text(TUNE_HEADER + "\n" + "\n".join(rows) + "\n", encoding="utf-8")
        return path

    def test_truths_must_be_paired(self):
        csv_path = self.write_tune("tune_convergence_k0p2_t8.csv")
        for extra in ((("--trueK", "0.2")), (("--trueT", "8"))):
            with self.subTest(extra=extra):
                result = run_tool("plot_convergence.py", csv_path, *extra, "-o", self.dir)
                self.assertEqual(result.returncode, 2)
                self.assertIn("成对", result.stderr)
                self.assertNotIn("Traceback", result.stderr)

    def test_truths_count_must_match_and_cover_csvs(self):
        a = self.write_tune("tune_convergence_k0p2_t8.csv")
        b = self.write_tune("tune_convergence_k0p3_t5.csv")
        cases = [(a, b, "--trueK", "0.2", "0.3", "--trueT", "8"),
                 (a, b, "--trueK", "0.2", "--trueT", "8")]
        for args in cases:
            with self.subTest(args=args):
                result = run_tool("plot_convergence.py", *args, "-o", self.dir)
                self.assertEqual(result.returncode, 2)
                self.assertNotIn("Traceback", result.stderr)

    def test_paired_truths_accepted(self):
        csv_path = self.write_tune("tune_convergence_k0p2_t8.csv")
        result = run_tool("plot_convergence.py", csv_path,
                          "--trueK", "0.2", "--trueT", "8", "-o", self.dir)
        self.assertEqual(result.returncode, 0, result.stderr)
        for suffix in ("rls", "esc", "overview"):
            self.assertTrue((self.dir / f"tune_convergence_k0p2_t8_{suffix}.png").is_file())

    def test_bad_cell_reports_file_and_line(self):
        rows = TUNE_ROWS[:2] + ["2,0.04,0.06,10.0,0.6,0.5,2.0,-9.94,1.6,8.6,1.6,8.6,abc,5.0,1,1,12.5,0,1"]
        path = self.write_tune("bad.csv", rows)
        with self.assertRaisesRegex(ValueError, r":4: 无效的采样行"):
            plot_convergence.load_csv(path)
        result = run_tool("plot_convergence.py", path, "-o", self.dir)
        self.assertEqual(result.returncode, 1)
        self.assertIn("INVALID", result.stderr)
        self.assertNotIn("Traceback", result.stderr)

    def test_truncated_row_reports_cleanly(self):
        path = self.write_tune("trunc.csv", TUNE_ROWS[:2] + ["2,0.04,0.06"])
        with self.assertRaisesRegex(ValueError, r":4: 无效的采样行"):
            plot_convergence.load_csv(path)
        result = run_tool("plot_convergence.py", path, "-o", self.dir)
        self.assertEqual(result.returncode, 1)
        self.assertIn("INVALID", result.stderr)
        self.assertNotIn("Traceback", result.stderr)


class MonitorArgTests(unittest.TestCase):
    def test_positive_float(self):
        self.assertEqual(tuner_debug_monitor.positive_float("0.5"), 0.5)
        for bad in ("0", "-1", "nan", "inf", "-inf", "abc"):
            with self.subTest(bad=bad):
                with self.assertRaises((argparse.ArgumentTypeError, ValueError)):
                    tuner_debug_monitor.positive_float(bad)

    def test_cli_rejects_nonpositive_numeric_arguments(self):
        with tempfile.TemporaryDirectory() as folder:
            out = Path(folder) / "m.png"
            base = ["--duration", "0.2", "--out", str(out)]
            for bad in (("--interval", "-1"), ("--interval", "0"), ("--interval", "nan"),
                        ("--timeout", "0"), ("--window", "0"), ("--duration", "-5")):
                with self.subTest(bad=bad):
                    result = run_tool("tuner_debug_monitor.py", *base, *bad)
                    self.assertEqual(result.returncode, 2, result.stderr)
                    self.assertNotIn("Traceback", result.stderr)


if __name__ == "__main__":
    unittest.main()
