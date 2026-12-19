"""Forward trim unit tests. The Tk cases use a virtual display and no ROS."""
import math
from pathlib import Path
import sys
import tempfile
import tkinter as tk
import unittest
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "ros1_trial_ui"))

from app import TrialApp
from command_control import CONTROL_TOPIC, ZERO_COMMAND
from emergency_stop import emergency_command
from ros_backend import RosBackend, RosRunRecorder
from straight_trim import apply_straight_trim, load_trim, parse_trim, save_trim
from trial_plan import CORE_TOPICS
from trial_sequence import build_trial_sequence


class TrimTest(unittest.TestCase):
    def test_profile_and_integer_limits(self):
        for value in ("", "2.5", "NaN", "inf", -11, 11, None, True):
            with self.subTest(value=value), self.assertRaises(ValueError):
                parse_trim(value)
        with tempfile.TemporaryDirectory() as folder:
            self.assertEqual(load_trim(folder, "a", "v1"), 0)
            save_trim(folder, "a", "v1", "+10")
            save_trim(folder, "b", "v1", -10)
            self.assertEqual(load_trim(folder, "a", "v1"), 10)
            self.assertEqual(load_trim(folder, "a", "v2"), 0)
            self.assertEqual(load_trim(folder, "b", "v1"), -10)
            path = Path(folder) / "straight_trim.json"
            path.write_text("broken")
            with self.assertRaises(ValueError):
                save_trim(folder, "a", "v1", 4)
            self.assertEqual(path.read_text(), "broken")

    def test_eligibility_and_original_values(self):
        for throttle, angle in ((0, 0), (0, 10), (10, 51), (10, 90), (20, -180), (70, 180)):
            command = emergency_command(throttle, angle)
            self.assertEqual(apply_straight_trim(command, 3), command)
        for command in (emergency_command(10, 0, 1),
                        dict(emergency_command(10, 0), starboard_throttle=20)):
            self.assertEqual(apply_straight_trim(command, 3), command)
        nominal = emergency_command(10, -50)
        self.assertEqual(apply_straight_trim(nominal, -3), emergency_command(10, -53))
        self.assertEqual(nominal["port_angle"], -50)

    def test_trimmed_first_stage_ramps_from_zero(self):
        backend = Mock()
        recorder = RosRunRecorder(backend, Mock(manifest={}))
        recorder.mark = Mock()
        with patch("ros_backend.TrialSequenceController"):
            for trim in (0, 3):
                sequence = build_trial_sequence("A03", {}, trim)
                recorder.start_trial_sequence(sequence, None, None)
                self.assertEqual(backend.start_command.call_args.args[0],
                                 ZERO_COMMAND if trim else sequence.command)

    def test_emergency_holds_last_ramp_angles_after_cancel(self):
        backend = RosBackend()
        backend.rospy = Mock()
        backend.other_control_publishers = Mock(return_value=[])
        publisher = backend.command_publisher = Mock(active=True)
        publisher.command = emergency_command(35, 2)
        backend.sequence_controller = Mock(active=True)
        backend.sequence_controller.cancel.side_effect = lambda _: setattr(
            publisher, "command", emergency_command(35, 4))
        with patch("ros_backend.EmergencyStopController"):
            initial = backend.start_emergency(emergency_command(0, 2), None, None)
        self.assertEqual(initial, emergency_command(0, 4))
        publisher.update.assert_called_once_with(initial)


class TrimWidgetTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        try:
            cls.root = tk.Tk()
        except tk.TclError as exc:
            raise unittest.SkipTest("Tk display required: %s" % exc)
        cls.addClassCleanup(cls.root.destroy)
        cls.temp = tempfile.TemporaryDirectory()
        cls.addClassCleanup(cls.temp.cleanup)
        cls.app = TrialApp(cls.root, output_root=cls.temp.name)
        cls.root.geometry("1180x760")
        cls.app.notebook.select(cls.app.trim)
        cls.root.update()

    def setUp(self):
        self.panel = self.app.trim
        self.app.backend.command_publisher = None
        self.app.command_limits["angle"].set("180")
        self.app.command_linked.set(True)
        self.app.command_vars["port_angle"].set("0")
        self.app.command_vars["port_throttle"].set("20")
        self.app._command_link_changed()
        self.panel.refresh()
        self.panel.reset()
        self.panel.save()

    def enable(self):
        self.panel.draft_angle.set("+3")
        self.panel.draft_enabled.set(True)
        self.panel.save_button.invoke()

    def independent_trim(self, port=2, starboard=3):
        t = self.panel
        self.assertTrue(t.draft_linked.get())
        self.assertTrue(t.starboard_spin.instate(["disabled"]))
        t.draft_angle.set(str(port))
        self.assertEqual(t.draft_starboard.get(), str(port))
        t.link_check.invoke()
        self.assertFalse(t.starboard_spin.instate(["disabled"]))
        t.draft_starboard.set(str(starboard))
        t.draft_enabled.set(True)
        t.save_button.invoke()

    def test_separate_offsets_keep_manual_nominal_angles_linked(self):
        self.independent_trim()
        t = self.panel
        self.assertTrue(self.app.command_linked.get())
        self.assertEqual(t.degrees, (2, 3))
        self.assertEqual(t.metadata(), {"enabled": True, "linked": False,
                                       "port_deg": 2, "starboard_deg": 3})
        self.app.command_vars["port_angle"].set("5")
        self.app._command_changed()
        command = self.app._current_command()
        self.assertEqual(command, emergency_command(20, 7, 8))
        note = self.app._trim_note(command)
        for side, offset in (("port", 2), ("starboard", 3)):
            self.assertIn("%+d°" % offset, note)
            self.assertEqual(t.cells[side, "nominal"].get(), "5")
            self.assertEqual(t.cells[side, "target"].get(), str(5 + offset))
        t.link_check.invoke()
        self.assertTrue(t.starboard_spin.instate(["disabled"]))
        self.assertEqual(t.draft_starboard.get(), "2")
        self.assertEqual(t.degrees, (2, 3))
        t.save_button.invoke()
        self.assertEqual(t.degrees, 2)
        self.assertEqual(t.metadata()["angle_deg"], 2)
        self.assertEqual(self.app._current_command(), emergency_command(20, 7))
        self.assertIsNone(self.app.backend.command_publisher)

    def test_profile_switch_restores_both_angles_without_enabling(self):
        self.independent_trim(-2, 3)
        t = self.panel
        card = self.app.vars["parameter_card_version"]
        original = card.get()
        try:
            card.set("other_profile")
            t.refresh()
            self.assertEqual((t.angle, t.starboard_angle, t.linked), (0, 0, True))
        finally:
            card.set(original)
            t.refresh()
        self.assertEqual((t.angle, t.starboard_angle, t.linked), (-2, 3, False))
        self.assertFalse(t.starboard_spin.instate(["disabled"]))
        self.assertFalse(t.draft_enabled.get())
        self.assertEqual(t.degrees, 0)
        self.assertEqual(self.app._current_command(), emergency_command(20, 0))
        t.reset_button.invoke()
        t.save_button.invoke()
        self.assertEqual((t.angle, t.starboard_angle, t.linked, t.enabled), (0, 0, True, False))

    def test_right_only_limit_violation_rejects_manual_and_sequence_targets(self):
        self.independent_trim(-1, 3)
        self.app.command_limits["angle"].set("12")
        self.app.command_vars["port_angle"].set("10")
        with self.assertRaises(ValueError):
            self.app._current_command()
        with self.assertRaises(ValueError):
            self.app._checked_sequence("B05")
        self.app.command_limits["angle"].set("13")
        self.assertEqual(self.app._current_command(), emergency_command(20, 9, 13))
        self.app._checked_sequence("B05")
        with patch("tkinter.messagebox.showerror") as error:
            self.panel.draft_starboard.set("0.5")
            self.panel.save_button.invoke()
            error.assert_called_once()
        self.assertEqual(self.panel.degrees, (-1, 3))
        self.assertIsNone(self.app.backend.command_publisher)

    def test_statistics_remain_read_only_while_output_locks_settings(self):
        self.independent_trim()
        t = self.panel
        publisher = self.app.backend.command_publisher = Mock(active=True)
        t.refresh()
        for widget in t.editors:
            self.assertTrue(widget.instate(["disabled"]))
        with patch("trim_panel.time.monotonic", return_value=100.0):
            t.start_button.invoke()
        self.assertTrue(t.statistics.active)
        history = [(100 + i / 4, {"u_mps": 2.0, "r_radps": math.radians(0.01),
                                  "yaw_rad": math.remainder(math.radians(179.7 + i / 400), math.tau)})
                   for i in range(241)]
        reading = {"topics": {CORE_TOPICS[0]: {"age_s": 0.1}},
                   "history": history, "latest": history[-1][1]}
        t.update_telemetry(reading, 0.5)
        self.assertEqual(t.instant_rate.get(), "+0.010")
        self.assertEqual(t.mean_30.get(), "+0.010")
        self.assertEqual(t.mean_60.get(), "+0.010")
        self.assertEqual(t.heading_delta.get(), "+0.600")
        self.assertEqual(t.statistics.elapsed_s, 60)
        t.stop_button.invoke()
        self.assertFalse(t.statistics.active)
        reading["latest"] = {"r_radps": math.radians(-0.01), "yaw_rad": 0.0}
        history.append((160.25, reading["latest"]))
        t.update_telemetry(reading, 0.5)
        self.assertEqual(t.instant_rate.get(), "-0.010")
        self.assertEqual(t.heading_delta.get(), "+0.600")
        self.assertEqual(t.mean_60.get(), "+0.010")
        self.assertEqual(t.statistics.elapsed_s, 60)
        t.reset_stats_button.invoke()
        self.assertEqual(t.heading_delta.get(), "—")
        self.assertEqual(t.mean_30.get(), "—")
        self.assertEqual(t.mean_60.get(), "—")
        self.assertEqual(t.statistics.elapsed_s, 0)
        self.assertEqual(t.degrees, (2, 3))
        self.assertEqual(publisher.mock_calls, [])
        self.app.backend.command_publisher = None
        t.refresh()
        self.assertFalse(t.starboard_spin.instate(["disabled"]))
        t.start_button.invoke()
        t.draft_starboard.set("4")
        self.assertTrue(t.statistics.active)
        t.save_button.invoke()
        self.assertFalse(t.statistics.active)
        self.assertEqual(t.degrees, (2, 4))

    def test_preview_commit_profile_reset_and_invalid_draft(self):
        t = self.panel
        t.draft_angle.set("-2")
        t.draft_enabled.set(True)
        self.assertIn("待保存", t.preview.get())
        self.assertEqual(self.app._current_command()["port_angle"], 0)
        self.enable()
        self.assertIsNone(self.app.backend.command_publisher)
        self.assertEqual(t.cells["starboard", "target"].get(), "3")
        self.assertEqual(self.app.command_vars["port_angle"].get(), "0")
        with patch("tkinter.messagebox.showerror") as error:
            t.draft_angle.set("1.5")
            t.save()
            error.assert_called_once()
        self.assertEqual(t.degrees, 3)
        card = self.app.vars["parameter_card_version"]
        old = card.get()
        card.set("another")
        t.refresh()
        self.assertEqual(t.degrees, 0)
        card.set(old)
        t.refresh()
        self.assertEqual(t.angle, 3)
        self.assertFalse(t.enabled)
        t.reset_button.invoke()
        t.save_button.invoke()
        self.assertEqual(load_trim(*self.app._trim_context()), 0)

    def test_limits_checked_before_sending_and_locked_while_active(self):
        self.enable()
        self.app.command_limits["angle"].set("10")
        self.app.command_vars["port_angle"].set("8")
        with self.assertRaises(ValueError):
            self.app._current_command()
        with self.assertRaises(ValueError):
            self.app._checked_sequence("B05")
        self.app.command_limits["angle"].set("180")
        self.assertEqual(self.app._current_command(), emergency_command(20, 11))
        self.app.backend.command_publisher = Mock(active=True)
        self.panel.refresh()
        self.assertTrue(self.panel.spin.instate(["disabled"]))
        self.panel.draft_angle.set("6")
        self.panel.save()
        self.assertEqual(self.panel.degrees, 3)
        self.app.backend.command_publisher = None
        self.app.command_linked.set(False)
        self.app.command_vars["starboard_angle"].set("8")
        self.assertEqual(self.app._current_command(), emergency_command(20, 8))

    def test_sequence_transition_mode_checkbox(self):
        self.assertFalse(self.app.sequence_actuator_time.get())
        self.app.sequence_actuator_time_checkbox.invoke()
        self.assertTrue(self.app.sequence_actuator_time.get())
        sequence = self.app._checked_sequence("A01")
        self.assertEqual(sequence.transition_mode, "actuator_time")
        self.app.sequence_actuator_time_checkbox.invoke()
        sequence = self.app._checked_sequence("A01")
        self.assertEqual(sequence.transition_mode, "motion_feedback")

    def test_small_field_checkbox_loads_independent_profile(self):
        field = self.app.field
        field.draft_enabled.set(True)
        field.save_button.invoke()
        self.assertTrue(self.app.field_safety.enabled)
        self.assertEqual(self.app.vars["parameter_card_version"].get(), "P00_SMALL_FIELD_V1")
        with self.assertRaises(ValueError):
            self.app._checked_sequence("D01")
        field.draft_enabled.set(False)
        field.save_button.invoke()
        self.assertFalse(self.app.field_safety.enabled)
        self.assertEqual(self.app.vars["parameter_card_version"].get(), "P00_V1")
        self.assertEqual(self.app._checked_sequence("D01").action_id, "D01")

    def test_original_readback_and_expiry(self):
        self.enable()
        reading = {"latest": {"port_thruster_angle": 2.8, "cmd_port_thruster_angle": 3},
                   "topics": {CORE_TOPICS[1]: {"age_s": 0.1}, CONTROL_TOPIC: {"age_s": 0.1}}}
        self.panel.update_telemetry(reading, 0.5)
        self.assertEqual(self.panel.cells["port", "actual"].get(), "2.80")
        self.assertEqual(self.panel.cells["port", "command"].get(), "3.00")
        self.panel.update_telemetry(reading, 0.05)
        self.assertEqual(self.panel.cells["port", "actual"].get(), "—")
        self.assertEqual(self.panel.cells["port", "command"].get(), "—")

    def test_manual_output_rejects_powered_crossing_of_trim_boundary(self):
        self.enable()
        self.app.command_vars["port_angle"].set("50")
        self.app._command_changed()
        backend = self.app.backend
        backend.command_publisher = Mock(active=True, command=self.app._current_command())
        self.app._command_output_started()
        self.app.command_vars["port_angle"].set("51")
        self.app._command_changed()
        backend.command_publisher.update.assert_not_called()
        backend.command_publisher.stop.assert_called_once()


if __name__ == "__main__":
    unittest.main()
