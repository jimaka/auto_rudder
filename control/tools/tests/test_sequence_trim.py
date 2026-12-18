"""Check straight trim at the profile, sequence, ramp and feedback boundaries."""
import json
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import Mock

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "ros1_trial_ui"))

from command_control import ZERO_COMMAND
from straight_trim import (apply_straight_trim, load_trim, load_trim_profile, save_trim,
                           save_trim_profile, trim_file)
from trial_plan import CORE_TOPICS
from trial_sequence import (SUPPORTED_SEQUENCE_ACTIONS, TrialSequenceController,
                            build_trial_sequence, default_sequence_config, sequence_summary)


def feedback(command):
    return {
        "topics": {name: {"age_s": 0.0} for name in CORE_TOPICS},
        "latest": {
            "u_mps": 0.0, "v_mps": 0.0, "r_radps": 0.0,
            "port_thruster_throttle": command["port_throttle"],
            "starboard_thruster_throttle": command["starboard_throttle"],
            "port_thruster_angle": command["port_angle"],
            "starboard_thruster_angle": command["starboard_angle"],
        },
    }


class TrimProfileTest(unittest.TestCase):
    def test_legacy_profiles_convert_on_save_and_keep_vessels_and_cards_separate(self):
        with tempfile.TemporaryDirectory() as root:
            path = trim_file(root)
            original = json.dumps({"schema_version": 1, "profiles": {"A": {"v1": 3}}})
            path.write_text(original)
            self.assertEqual(load_trim_profile(root, "A", "v1"), (3, 3, True))
            self.assertEqual(load_trim_profile(root, "A", "v2"), (0, 0, True))
            self.assertEqual(path.read_text(), original)
            save_trim_profile(root, "A", "v2", "+10", "-10", False)
            save_trim_profile(root, "B", "v2", 2, 2, False)
            save_trim(root, "B", "v1", -4)
            self.assertEqual(load_trim(root, "A", "v1"), 3)
            self.assertEqual(load_trim_profile(root, "A", "v2"), (10, -10, False))
            self.assertEqual(load_trim_profile(root, "B", "v2"), (2, 2, False))
            self.assertEqual(load_trim_profile(root, "B", "v1"), (-4, -4, True))
            with self.assertRaises(ValueError):
                load_trim(root, "A", "v2")
            stored = json.loads(path.read_text())
            self.assertEqual(stored["schema_version"], 2)
            self.assertEqual(stored["profiles"]["A"]["v2"],
                             {"port_deg": 10, "starboard_deg": -10, "linked": False})

    def test_invalid_profiles_never_overwrite_the_file(self):
        with tempfile.TemporaryDirectory() as root:
            save_trim_profile(root, "A", "v1", 2, -3, False)
            path = trim_file(root)
            original = path.read_text()
            for values in ((1, 2, True), (1, 1, "false"), (0, -11, False), (1.5, 0, False)):
                with self.subTest(values=values), self.assertRaises(ValueError):
                    save_trim_profile(root, "A", "v1", *values)
                self.assertEqual(path.read_text(), original)
            invalid = json.loads(original)
            invalid["profiles"]["A"]["v1"]["linked"] = True
            path.write_text(json.dumps(invalid))
            with self.assertRaises(ValueError):
                load_trim_profile(root, "A", "v1")
            with self.assertRaises(ValueError):
                save_trim_profile(root, "A", "v1", 0, 0, True)
            self.assertEqual(json.loads(path.read_text()), invalid)


class SequenceTrimTest(unittest.TestCase):
    def test_only_ordinary_forward_stages_change_across_the_catalog(self):
        config = default_sequence_config()
        for action in SUPPORTED_SEQUENCE_ACTIONS:
            with self.subTest(action=action):
                original = build_trial_sequence(action, config)
                trimmed = build_trial_sequence(action, config, trim_deg=-3)
                allowed = action[0] in "ABC" or action in ("G01", "G02", "G03", "G04")
                self.assertEqual(trimmed.trim_applied, allowed)
                self.assertEqual(len(trimmed.stages), len(original.stages))
                for before, after in zip(original.stages, trimmed.stages):
                    nominal = before["command"]
                    if not allowed or not nominal["port_throttle"] or abs(nominal["port_angle"]) > 50:
                        self.assertEqual(after, before)
                        continue
                    target = dict(nominal, port_angle=nominal["port_angle"] - 3,
                                  starboard_angle=nominal["starboard_angle"] - 3)
                    self.assertEqual(after, dict(before, command=target, nominal_command=nominal))
                self.assertEqual(build_trial_sequence(action, config, 0).stages, original.stages)
                self.assertNotIn("配平", sequence_summary(original))
                self.assertIn("直航配平 -3°" if allowed else "直航配平未应用",
                              sequence_summary(trimmed))

    def test_independent_offsets_keep_the_same_forward_scope(self):
        for action in SUPPORTED_SEQUENCE_ACTIONS:
            with self.subTest(action=action):
                reference = build_trial_sequence(action, {}, 3)
                dual = build_trial_sequence(action, {}, (3, -2))
                self.assertEqual(dual.trim_applied, reference.trim_applied)
                for stage, expected in zip(dual.stages, reference.stages):
                    if "nominal_command" in expected:
                        target = dict(expected["command"])
                        target["starboard_angle"] -= 5
                        expected = dict(expected, command=target)
                    self.assertEqual(stage, expected)
        forward = dict(ZERO_COMMAND, port_throttle=10, starboard_throttle=10)
        for command in (dict(forward, port_angle=1), dict(forward, starboard_throttle=11)):
            self.assertEqual(apply_straight_trim(command, (3, -2)), command)
        self.assertEqual(apply_straight_trim(forward, (0, -2)), dict(forward, starboard_angle=-2))

    def test_common_pair_matches_scalar_including_zero(self):
        for angle in (0, 2, -10):
            pair = build_trial_sequence("A01", {}, (angle, angle))
            scalar = build_trial_sequence("A01", {}, angle)
            self.assertEqual(pair.stages, scalar.stages)
            self.assertEqual(sequence_summary(pair), sequence_summary(scalar))

    def test_independent_targets_are_logged_and_both_feedback_angles_are_checked(self):
        sequence = build_trial_sequence("A01", {}, trim_deg=(4, -3))
        self.assertIn("左机 +4° / 右机 -3°", sequence_summary(sequence))
        sequence.start(0)
        sequence.advance(feedback(ZERO_COMMAND), 0)
        kind, command, note = sequence.advance(feedback(ZERO_COMMAND), 30)
        self.assertEqual(kind, "stage_start")
        self.assertIn("左机 10% / 4° · 右机 10% / -3°", note)
        wrong = feedback(dict(command, starboard_angle=4))
        self.assertIsNone(sequence.advance(wrong, 150))
        self.assertIsNone(sequence.advance(wrong, 210))
        self.assertEqual(sequence.advance(wrong, 271)[:2], ("abort", ZERO_COMMAND))

    def test_ramp_uses_corrected_target_once(self):
        sequence = build_trial_sequence("A03", {"angle_rate_deg_s": 1}, trim_deg=4)
        publisher = Mock()
        controller = TrialSequenceController(publisher, sequence, None, None)
        controller._output_command = dict(ZERO_COMMAND)
        self.assertFalse(controller._ramp(sequence.command, 0.0))
        self.assertFalse(controller._ramp(sequence.command, 2.0))
        self.assertEqual(controller._output_command["port_angle"], 2)
        self.assertTrue(controller._ramp(sequence.command, 4.0))
        self.assertEqual(controller._output_command["starboard_angle"], 4)
        self.assertEqual(sequence.stage["nominal_command"]["port_angle"], 0)

    def test_invalid_trim_is_rejected_during_planning(self):
        for value in (-11, 11, 1.5, (), (1,), (1, 2, 3), (0, 11), (True, -1), (1, 0.5)):
            with self.subTest(value=value), self.assertRaises(ValueError):
                build_trial_sequence("A01", {}, trim_deg=value)

    def test_feedback_uses_corrected_target_and_completion_returns_zero(self):
        sequence = build_trial_sequence("A01", {"A01_stage_timeout_s": 300}, trim_deg=4)
        sequence.start(0)
        self.assertIsNone(sequence.advance(feedback(ZERO_COMMAND), 0))
        kind, command, _ = sequence.advance(feedback(ZERO_COMMAND), 30)
        self.assertEqual(kind, "stage_start")
        self.assertEqual(command["port_angle"], 4)
        untrimmed = feedback(sequence.stage["nominal_command"])
        self.assertIsNone(sequence.advance(untrimmed, 150))
        self.assertIsNone(sequence.advance(untrimmed, 210))
        self.assertIsNone(sequence.advance(feedback(command), 211))
        self.assertEqual(sequence.advance(feedback(command), 271)[:2], ("stage_start", ZERO_COMMAND))
        self.assertIsNone(sequence.advance(feedback(ZERO_COMMAND), 272))
        self.assertEqual(sequence.advance(feedback(ZERO_COMMAND), 332)[:2], ("complete", ZERO_COMMAND))

    def test_feedback_loss_during_trimmed_stage_aborts_to_zero(self):
        sequence = build_trial_sequence("B01", {}, trim_deg=3)
        sequence.start(0)
        self.assertEqual(sequence.command["port_angle"], 3)
        self.assertEqual(sequence.advance({}, 1)[:2], ("abort", ZERO_COMMAND))


if __name__ == "__main__":
    unittest.main()
