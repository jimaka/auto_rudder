import json
import math
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import Mock

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "ros1_trial_ui"))

from field_panel import FieldMap
from field_safety import (DEFAULT_FIELD_CONFIG, FieldSafety, load_field_profile,
                          save_field_profile)
from trial_plan import CORE_TOPICS
from trial_sequence import TrialSequenceController, build_trial_sequence, load_sequence_config


class FieldSafetyTest(unittest.TestCase):
    def setUp(self):
        self.safety = FieldSafety(dict(
            DEFAULT_FIELD_CONFIG, enabled=True, center_x=0.0, center_y=0.0,
            width_m=100.0, height_m=100.0, warning_margin_m=10.0,
            stop_distance_m=20.0, max_speed_mps=2.0))

    @staticmethod
    def snapshot(x=0.0, y=0.0, u=0.0, v=0.0, yaw=0.0, age=0.0):
        return {
            "latest": {"x_m": x, "y_m": y, "u_mps": u, "v_mps": v, "yaw_rad": yaw},
            "topics": {CORE_TOPICS[0]: {"age_s": age}},
        }

    def test_map_version_and_geometry_are_available(self):
        field_map = FieldMap.load_default()
        self.assertEqual(field_map.version, "MeiHuXian_1.1.3")
        self.assertEqual(len(field_map.data["boundaries"]), 264)
        self.assertEqual(len(field_map.data["obstacles"]), 100)
        self.assertIn("proj=tmerc", field_map.data["projection"])

    def test_inside_warning_and_outside(self):
        self.assertEqual(self.safety.evaluate(self.snapshot())["level"], "ok")
        self.assertEqual(self.safety.evaluate(self.snapshot(x=45))["level"], "warning")
        decision = self.safety.evaluate(self.snapshot(x=51))
        self.assertTrue(decision["stop"])
        self.assertIn("越界", decision["reason"])

    def test_stale_position_and_overspeed_stop(self):
        self.assertTrue(self.safety.evaluate(self.snapshot(age=0.6))["stop"])
        self.assertTrue(self.safety.evaluate(self.snapshot(u=2.1))["stop"])

    def test_predicted_stop_point_cannot_cross_boundary(self):
        decision = self.safety.evaluate(self.snapshot(x=45, u=1.0, yaw=0.0))
        self.assertTrue(decision["stop"])
        self.assertIn("停止距离", decision["reason"])
        decision = self.safety.evaluate(self.snapshot(x=45, u=1.0, yaw=math.pi))
        self.assertFalse(decision["stop"])

    def test_profile_persists_geometry_but_not_enabled(self):
        with tempfile.TemporaryDirectory() as root:
            save_field_profile(root, "VESSEL", self.safety.config)
            values = load_field_profile(root, "VESSEL")
            self.assertFalse(values["enabled"])
            self.assertEqual(values["width_m"], 100.0)
            self.assertEqual(values["stop_distance_m"], 20.0)

    def test_sequence_controller_stops_publisher_on_field_violation(self):
        sequence = build_trial_sequence("A01", {})
        sequence.start(0.0)
        publisher = Mock(active=True)
        event = Mock()
        controller = TrialSequenceController(
            publisher, sequence, lambda: self.snapshot(x=51), event,
            field_safety=self.safety)
        controller._run()
        publisher.stop.assert_called_once_with()
        self.assertEqual(event.call_args.args[0], "abort")
        self.assertIn("越界", event.call_args.args[1])


class SmallFieldSequenceTest(unittest.TestCase):
    def test_allowed_actions_and_stage_overrides(self):
        path = Path(__file__).resolve().parents[1] / "ros1_trial_ui" / "sequence_params_small_field.json"
        config = load_sequence_config(path)
        self.assertEqual(config["left_r_sign"], -1)
        self.assertEqual(config["transition_mode"], "actuator_time")
        with self.assertRaises(ValueError):
            build_trial_sequence("D01", config)
        turning = build_trial_sequence("B01", config)
        self.assertEqual(turning.stages[1]["min_duration_s"], 45.0)
        self.assertEqual(turning.stages[1]["stable_window_s"], 20.0)
        straight = build_trial_sequence("A02", config)
        self.assertEqual(straight.stages[1]["min_duration_s"], 80.0)


if __name__ == "__main__":
    unittest.main()
