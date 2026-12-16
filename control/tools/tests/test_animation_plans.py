"""Check the offline browser catalog against the ROS1 trial UI."""
import json
from pathlib import Path
import sys
import unittest


ANIMATION = Path(__file__).resolve().parents[1] / "ros1_trial_ui" / "animation"
sys.path.insert(0, str(ANIMATION))

from build_plans import render_plans, standalone_html


class AnimationPlansTest(unittest.TestCase):
    def test_checked_in_plans_are_current(self):
        saved = (ANIMATION / "plans.js").read_text(encoding="utf-8")
        self.assertTrue(saved == render_plans(), "请运行 python3 %s" % (ANIMATION / "build_plans.py"))

    def test_browser_stage_format(self):
        data = render_plans().split("const TRIAL_PLANS = ", 1)[1]
        plans = json.loads(data.rstrip(";\n"))
        self.assertEqual(len(plans), 66)
        self.assertNotIn("P00", plans)
        self.assertEqual(plans["B01"]["stages"][1], ["turn", 1.2, 10, 30, 10, 30])
        self.assertEqual(plans["E01"]["stages"][1], ["port_throttle_step", 0.45, 5, 0, 10, 0])

    def test_standalone_contains_local_assets_in_dependency_order(self):
        page = standalone_html()
        self.assertNotIn('src="', page)
        self.assertNotIn('rel="stylesheet"', page)
        self.assertIn("<style>", page)
        self.assertIn(render_plans(), page)
        offsets = [page.index(s) for s in ("<body>", "const TRIAL_PLANS", "class TrialSimulation",
                                           "class SeaView", "new SeaView(")]
        self.assertEqual(offsets, sorted(offsets))


if __name__ == "__main__":
    unittest.main()
