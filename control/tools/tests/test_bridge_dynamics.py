"""Closed-loop tests using actual trial ramp and transition rules, without ROS."""
import math
from pathlib import Path
import sys
import tempfile
import unittest

HERE = Path(__file__).resolve().parents[1] / "ros1_trial_ui"
sys.path.insert(0, str(HERE))

from bridge_dynamics import VesselDynamics
from command_control import COMMAND_KEYS
from ros1_bridge import bridge_config
from trial_plan import CORE_TOPICS
from trial_sequence import (SUPPORTED_SEQUENCE_ACTIONS, TRANSITION_MODES,
                            TrialSequenceController, build_trial_sequence, load_sequence_config)


class SamplePublisher:
    def update(self, command):
        self.values = tuple(command[key] for key in COMMAND_KEYS)


def run_trial(sequence, phase_ms):
    """Simulate the three independent cadences on a deterministic time base."""
    vessel = VesselDynamics()
    publisher = SamplePublisher()
    publisher.update(sequence.command)
    command = publisher.values
    controller = TrialSequenceController(publisher, sequence, None, None)
    # Use the controller's normal feedback checks and ramp on the simulated clock.
    controller._output_command = sequence.command
    sequence.start(0.0)
    deadline = sum(s["timeout_s"] for s in sequence.stages)
    for ms in range(0, int(deadline * 1000) + 100, 10):
        if ms and ms % 50 == 0:  # 20 Hz plant feedback
            vessel.step(command, 0.05)
        if ms % 100 == phase_ms:  # 10 Hz command latch
            command = publisher.values
        now = ms / 1000
        if ms % 20:  # 50 Hz controller
            continue
        pt, pa, st, sa = vessel.feedback
        latest = dict(u_mps=vessel.u, v_mps=vessel.v, r_radps=vessel.r,
                      port_thruster_throttle=pt, port_thruster_angle=pa,
                      starboard_thruster_throttle=st, starboard_thruster_angle=sa)
        topics = {name: {"age_s": ms % 50 / 1000} for name in CORE_TOPICS}
        event = controller._step({"topics": topics, "latest": latest}, now)
        if event and event[0] != "stage_start":
            return event, vessel
    raise AssertionError("No terminal event for " + sequence.action_id)


class BridgeDynamicsTest(unittest.TestCase):
    def test_all_actions_close_the_loop(self):
        with tempfile.TemporaryDirectory() as directory:
            fast = load_sequence_config(bridge_config(directory, fast=True))
            demo = load_sequence_config(bridge_config(directory, fast=False))
        for config, phase in ((fast, 0), (demo, 30)):
            for mode in TRANSITION_MODES:
                params = dict(config, transition_mode=mode)
                for action in SUPPORTED_SEQUENCE_ACTIONS:
                    with self.subTest(action=action, phase=phase, mode=mode):
                        sequence = build_trial_sequence(action, params)
                        event, vessel = run_trial(sequence, phase)
                        self.assertEqual(event[0], "complete", event[2])
                        self.assertEqual(sequence.stage_index, len(sequence.stages) - 1)
                        self.assertTrue(all(math.isfinite(v) for v in (vessel.x, vessel.y, vessel.yaw)))
                        if action == "B03" and config is demo:
                            self.assertGreater(math.degrees(vessel.yaw), 30)

    def test_b03_recovery_waits_for_a_second_frame_even_with_a_short_window(self):
        with tempfile.TemporaryDirectory() as directory:
            for fast in (False, True):
                with self.subTest(fast=fast):
                    config = load_sequence_config(bridge_config(directory, fast=fast))
                    config["transition_mode"] = "actuator_time"
                    sequence = build_trial_sequence("B03", config)
                    sequence.stage_index = len(sequence.stages) - 1
                    sequence.start(0.0)
                    frame = {"latest": dict(port_thruster_throttle=0, port_thruster_angle=0,
                                             starboard_thruster_throttle=0, starboard_thruster_angle=0),
                             "topics": {CORE_TOPICS[1]: {}}}
                    # At 20 Hz the first three controller polls see the same frame.
                    for now in (0.0, 0.02, 0.04):
                        frame["topics"][CORE_TOPICS[1]]["age_s"] = now
                        self.assertIsNone(sequence.advance(frame, now))
                    frame["topics"][CORE_TOPICS[1]]["age_s"] = 0.01
                    self.assertEqual(sequence.advance(frame, 0.06)[0], "complete")

    def test_body_axes_and_steering(self):
        def drive(command):
            vessel = VesselDynamics()
            for _ in range(60):
                vessel.step(command, 0.05)
            return vessel

        self.assertGreater(drive([35, 0, 35, 0]).x, 0)
        self.assertLess(drive([10, 180, 10, 180]).u, 0)
        self.assertGreater(drive([10, -90, 10, -90]).v, 0)
        self.assertLess(drive([10, 0, 10, 180]).r, 0)
        left = drive([35, 30, 35, 30])
        right = drive([35, -30, 35, -30])
        self.assertGreater(left.yaw, 0)
        self.assertAlmostEqual(left.yaw, -right.yaw)
        self.assertAlmostEqual(left.x, right.x)
        self.assertAlmostEqual(left.y, -right.y)

    def test_feedback_limits_wraparound_and_inertia(self):
        vessel = VesselDynamics()
        vessel.step([35, 170, 35, -170], 0.05)
        self.assertTrue(0 < vessel.feedback[0] < 35)
        self.assertTrue(0 < vessel.feedback[1] < 170)
        for _ in range(20):
            vessel.step([35, 170, 35, -170], 0.05)
        vessel.step([35, -170, 35, 170], 0.05)
        self.assertEqual(vessel.feedback, [35, -170, 35, 170])
        vessel.step([35, 180, 35, -180], 0.05)
        self.assertEqual(vessel.feedback, [35, 180, 35, -180])
        before = vessel.u
        vessel.step([0, 180, 0, -180], 0.5)
        self.assertTrue(before < vessel.u < 0)

    def test_invalid_input_does_not_change_pose_or_feedback(self):
        vessel = VesselDynamics()
        for command, dt in (([0] * 4, -1), ([0] * 4, math.nan), ([20, 10, 40, 181], 0.05),
                            ([20, 10, float("nan"), 10], 0.05)):
            with self.assertRaises(ValueError):
                vessel.step(command, dt)
        self.assertEqual(vessel.feedback, [0] * 4)
        self.assertEqual((vessel.x, vessel.y, vessel.yaw), (0, 0, 0))


if __name__ == "__main__":
    unittest.main()
