"""Unit tests for the ROS1 sea-trial UI's dependency-free contracts."""
from collections import Counter
import json
import math
from pathlib import Path
import sys
import tempfile
import time
import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch

HERE = Path(__file__).resolve().parents[1] / "ros1_trial_ui"
sys.path.insert(0, str(HERE))

from archive import RunArchive
from command_control import (COMMAND_KEYS, ZERO_COMMAND, CommandPublisher, apply_link,
                             normalize_command)
from emergency_stop import EmergencyStopSequence, emergency_command
from flow_preview import build_action_flow, normalize_profile
from ros_backend import RecorderError, RosBackend, RosRunRecorder, extract_telemetry
from trial_plan import (ACTIONS, CORE_TOPICS, default_plan_cell, make_run_id,
                        normalize_topics, normalize_trial)
from trial_sequence import (SUPPORTED_SEQUENCE_ACTIONS, TrialSequenceController, build_trial_sequence,
                            default_sequence_config, load_sequence_config, sequence_summary)
from simulated_topics import TopicSimulator


def trial_config(**updates):
    values = {
        "vessel_id": "TEST_VESSEL", "session_id": "S01", "day_id": "20261211",
        "load_id": "LOAD_01", "environment_id": "ENV_01",
        "parameter_card_version": "P00_V1", "plan_cell_id": "M01.01",
        "operator": "test", "action_id": "A01", "run_id": "20261211_S01_A01_r001",
        "displacement_kg": "", "water_depth_m": "12.5", "wind_speed_mps": "",
    }
    values.update(updates)
    return normalize_trial(values)


class TrialPlanTest(unittest.TestCase):
    def test_catalog_has_all_66_items_and_isolated_splits(self):
        self.assertEqual(len(ACTIONS), 67)
        formal = [key for key in ACTIONS if key != "P00"]
        self.assertEqual(len(formal), 66)
        self.assertEqual(Counter(ACTIONS[key]["split"] for key in formal),
                         {"train": 42, "val": 12, "test": 12})
        self.assertEqual(ACTIONS["P00"]["split"], "calibration")
        self.assertEqual(trial_config(action_id="G06")["split"], "test")
        self.assertEqual(default_plan_cell("D02"), "M10.01")
        self.assertEqual(default_plan_cell("C07"), "M08.01")
        self.assertEqual(default_plan_cell("F06"), "M11.01")

    def test_run_id_and_topic_validation(self):
        self.assertEqual(make_run_id("2026-12-11", "sea trial/01", "A01", 2),
                         "20261211_SEA_TRIAL_01_A01_r002")
        for repeat in (0, 10000):
            with self.assertRaises(ValueError):
                make_run_id("20261211", "S01", "A01", repeat)
        with self.assertRaises(ValueError):
            trial_config(run_id="../escape")
        with self.assertRaises(ValueError):
            trial_config(day_id="2026-02-30")
        self.assertEqual(list(CORE_TOPICS), ["/localization/fusion_pose", "/system/chassis_feedback"])
        self.assertEqual(normalize_topics([]), list(CORE_TOPICS))
        self.assertNotIn("/control/control_cmd", normalize_topics([]))
        self.assertIn("/control/control_cmd", normalize_topics(["/control/control_cmd"]))
        self.assertEqual(normalize_topics(["/control/debug_msg", "/control/debug_msg"]),
                         list(CORE_TOPICS) + ["/control/debug_msg"])
        for topic in ("relative/topic", "/bad//topic", "/bad topic"):
            with self.assertRaises(ValueError):
                normalize_topics([topic])

    def test_unknown_numbers_stay_null_and_bad_numbers_are_rejected(self):
        config = trial_config()
        self.assertIsNone(config["displacement_kg"])
        self.assertEqual(config["water_depth_m"], 12.5)
        for value in ("NaN", "Infinity", "-1", "text"):
            with self.subTest(value=value), self.assertRaises(ValueError):
                trial_config(water_depth_m=value)

    def test_elane_message_extraction_preserves_si_units(self):
        vector = lambda x, y, z: SimpleNamespace(x=x, y=y, z=z)
        message = SimpleNamespace(
            position=vector(1.0, 2.0, 0.0), velocity=vector(3.0, 4.0, 0.0),
            angular_velocity=vector(0.0, 0.0, 0.1), rpy=SimpleNamespace(roll=0.0, pitch=0.0, yaw=1.2),
            linear_acceleration=vector(0.2, 0.3, 0.0),
            header=SimpleNamespace(stamp=SimpleNamespace(to_nsec=lambda: 123)),
            port_thruster_angle=15.0, port_thruster_rpm=600,
        )
        values = extract_telemetry(message)
        self.assertEqual(values["u_mps"], 3.0)
        self.assertEqual(values["v_mps"], 4.0)
        self.assertEqual(values["r_radps"], 0.1)
        self.assertEqual(values["yaw_rad"], 1.2)
        self.assertEqual(values["header_time_ns"], 123)


class CommandControlTest(unittest.TestCase):
    def test_validation_and_synchronized_follower(self):
        linked = apply_link({"port_throttle": 25, "port_angle": 15,
                             "starboard_throttle": -70, "starboard_angle": -80}, True)
        self.assertEqual(linked, {"port_throttle": 25, "port_angle": 15,
                                  "starboard_throttle": 25, "starboard_angle": 15})
        independent = apply_link(linked, False)
        self.assertEqual(normalize_command(independent, 100, 90), linked)
        for key in COMMAND_KEYS:
            invalid = dict(ZERO_COMMAND)
            invalid[key] = 1.5
            with self.subTest(key=key), self.assertRaises(ValueError):
                normalize_command(invalid)
        with self.assertRaises(ValueError):
            normalize_command({"port_throttle": 101})
        with self.assertRaises(ValueError):
            normalize_command({"port_throttle": -1})
        self.assertEqual(normalize_command({"port_throttle": 0})["port_throttle"], 0)
        self.assertEqual(normalize_command({"port_angle": -180})["port_angle"], -180)
        with self.assertRaises(ValueError):
            normalize_command({"port_angle": 181})
        with self.assertRaises(ValueError):
            normalize_command({"port_angle": 91}, angle_limit=90)
        with self.assertRaises(ValueError):
            normalize_command({}, throttle_limit=101)

    def test_publisher_has_full_fields_and_five_final_zero_frames(self):
        messages = []
        class Publisher:
            def publish(self, message):
                messages.append(message)
            def unregister(self):
                pass
        class Rospy:
            Time = SimpleNamespace(now=lambda: SimpleNamespace())
            @staticmethod
            def Publisher(*args, **kwargs):
                return Publisher()
        class Message:
            def __init__(self):
                self.header = SimpleNamespace()
        publisher = CommandPublisher(Rospy(), Message, rate_hz=50.0)
        publisher.publish_once({"port_throttle": 20, "port_angle": 10,
                                "starboard_throttle": 20, "starboard_angle": 10})
        time.sleep(0.03)
        self.assertEqual(len(messages), 1)
        publisher.start({"port_throttle": 20, "port_angle": 10,
                         "starboard_throttle": 20, "starboard_angle": 10})
        with self.assertRaises(RuntimeError):
            publisher.publish_once(ZERO_COMMAND)
        time.sleep(0.05)
        publisher.update({"port_throttle": 35, "port_angle": -15,
                          "starboard_throttle": 25, "starboard_angle": 30})
        time.sleep(0.05)
        publisher.stop()
        independent = [message for message in messages
                       if message.port_thruster_throttle == 35]
        self.assertTrue(independent)
        self.assertEqual(independent[-1].starboard_thruster_throttle, 25)
        self.assertEqual(independent[-1].port_thruster_angle, -15)
        self.assertEqual(independent[-1].starboard_thruster_angle, 30)
        self.assertEqual(independent[-1].header.frame_id, "RotateThruster")
        for message in messages:
            self.assertEqual(message.bow_thruster_throttle, 0)
            self.assertEqual(message.port_rudder_angle, 0)
            self.assertEqual(message.starboard_rudder_angle, 0)
        self.assertGreaterEqual(len(messages), 5)
        for message in messages[-5:]:
            self.assertEqual([message.port_thruster_throttle, message.port_thruster_angle,
                              message.starboard_thruster_throttle, message.starboard_thruster_angle],
                             [0, 0, 0, 0])
        self.assertEqual([message.header.seq for message in messages],
                         list(range(len(messages))))


class FlowPreviewTest(unittest.TestCase):
    def test_every_action_has_ordered_flow_steps(self):
        for action_id in ACTIONS:
            with self.subTest(action_id=action_id):
                rows = build_action_flow(action_id)
                self.assertTrue(rows)
                self.assertEqual([row[0] for row in rows], list(range(1, len(rows) + 1)))
                self.assertTrue(all(row[3] for row in rows))

    def test_numeric_profile_and_command_ranges_in_preview(self):
        values = {
            "throttle_low": "20", "throttle_mid": "50", "throttle_high": "60",
            "throttle_reverse": "15", "angle_small": "10",
            "angle_medium": "30", "angle_large": "60",
        }
        profile = normalize_profile(values)
        self.assertEqual(profile["angle_medium"], 30)
        self.assertIn("低档=0—20%", build_action_flow("A01")[1][1])
        self.assertIn("中档=20—50%", build_action_flow("A02")[0][1])
        self.assertIn("较高档=50—70%", build_action_flow("A04")[1][1])
        self.assertIn("较高档=60%", build_action_flow("A04", values)[1][1])
        rows = build_action_flow("A03", values)
        self.assertIn("低档=20%", rows[0][1])
        self.assertIn("中档=50%", rows[1][1])
        self.assertIn("低档=20%", rows[2][1])
        turning = build_action_flow("B01", values)
        self.assertIn("左转", turning[0][2])
        self.assertIn("中幅=30°", turning[0][2])
        self.assertIn("不固定为0°", turning[1][2])
        self.assertIn("低档=20% → 中档=50%", build_action_flow("C03", values)[0][1])
        self.assertIn("倒航档=15%", build_action_flow("D01", values)[1][1])
        for key, value in (("throttle_low", "-1"), ("throttle_low", "21"),
                           ("throttle_mid", "19"), ("throttle_mid", "51"),
                           ("throttle_high", "49"), ("throttle_high", "71"),
                           ("angle_small", "181"), ("angle_medium", "1.5")):
            with self.subTest(key=key, value=value), self.assertRaises(ValueError):
                normalize_profile(dict(values, **{key: value}))


class TrialSequenceTest(unittest.TestCase):
    def _config(self):
        config = default_sequence_config()
        config.update(
            response_time_constant_s=0, baseline_duration_s=0.1,
            init_window_s=0.2, steady_window_s=0.2, recover_window_s=0.2,
            initial_timeout_s=1.0, recovery_timeout_s=1.0,
            A01_stage_min_s=0.2, A01_stage_timeout_s=1.0,
            A02_stage_min_s=0.2, A02_stage_timeout_s=1.0,
            A03_stage_min_s=0.2, A03_stage_timeout_s=1.0)
        return config

    @staticmethod
    def _snapshot(throttle, u=0.0, age=0.0, angle=0.0):
        return {
            "latest": {
                "u_mps": u, "v_mps": 0.0, "r_radps": 0.0,
                "port_thruster_throttle": throttle, "starboard_thruster_throttle": throttle,
                "port_thruster_angle": angle, "starboard_thruster_angle": angle,
            },
            "topics": {
                "/localization/fusion_pose": {"age_s": age},
                "/system/chassis_feedback": {"age_s": age},
            },
        }

    def test_a01_to_a03_commands_come_from_parameters(self):
        config = default_sequence_config()
        config.update(low_throttle=12, mid_throttle=34)
        expected = {"A01": [0, 12, 0], "A02": [0, 34, 0], "A03": [12, 34, 12, 0]}
        for action_id, throttles in expected.items():
            with self.subTest(action_id=action_id):
                sequence = build_trial_sequence(action_id, config)
                self.assertEqual([stage["command"]["port_throttle"]
                                  for stage in sequence.stages], throttles)
                self.assertTrue(all(stage["command"]["port_throttle"]
                                    == stage["command"]["starboard_throttle"]
                                    for stage in sequence.stages))
        with self.assertRaises(ValueError):
            build_trial_sequence("P00", config)

    def test_full_stable_window_is_required_before_each_transition(self):
        sequence = build_trial_sequence("A01", self._config())
        sequence.start(0.0)
        self.assertIsNone(sequence.advance(self._snapshot(0), 0.0))
        self.assertIsNone(sequence.advance(self._snapshot(0), 0.19))
        kind, command, _note = sequence.advance(self._snapshot(0), 0.21)
        self.assertEqual(kind, "stage_start")
        self.assertEqual(command["port_throttle"], 10)
        self.assertIsNone(sequence.advance(self._snapshot(10, u=0.8), 0.21))
        self.assertIsNone(sequence.advance(self._snapshot(10, u=0.8), 0.39))
        kind, command, _note = sequence.advance(self._snapshot(10, u=0.8), 0.41)
        self.assertEqual(kind, "stage_start")
        self.assertEqual(command["port_throttle"], 0)
        self.assertIsNone(sequence.advance(self._snapshot(0), 0.41))
        self.assertIsNone(sequence.advance(self._snapshot(0), 0.60))
        kind, command, _note = sequence.advance(self._snapshot(0), 0.62)
        self.assertEqual(kind, "complete")
        self.assertEqual(command["port_throttle"], 0)
        self.assertEqual(sequence.status, "completed")

    def test_unstable_speed_and_stale_feedback_abort_with_zero_command(self):
        sequence = build_trial_sequence("A01", self._config())
        sequence.start(0.0)
        sequence.advance(self._snapshot(0), 0.0)
        sequence.advance(self._snapshot(0), 0.21)
        self.assertIsNone(sequence.advance(self._snapshot(10, u=0.8), 0.21))
        self.assertIsNone(sequence.advance(self._snapshot(10, u=0.5), 0.39))
        self.assertIsNone(sequence.advance(self._snapshot(10, u=1.0), 0.40))
        kind, command, note = sequence.advance(self._snapshot(10, u=0.8), 1.22)
        self.assertEqual(kind, "abort")
        self.assertEqual(command["port_throttle"], 0)
        self.assertIn("超时", note)
        stale = build_trial_sequence("A01", self._config())
        stale.start(0.0)
        kind, command, note = stale.advance(self._snapshot(0, age=0.6), 0.1)
        self.assertEqual(kind, "abort")
        self.assertEqual(command["port_throttle"], 0)
        self.assertIn("反馈", note)

    def test_equivalent_reverse_angles_satisfy_actuator_gate(self):
        sequence = build_trial_sequence("D01", self._config())
        sequence.start(0.0)
        snapshot = self._snapshot(0, angle=-180.0)
        self.assertIsNone(sequence.advance(snapshot, 0.0))
        kind, _command, _note = sequence.advance(snapshot, 0.21)
        self.assertEqual(kind, "stage_start")
        self.assertEqual(sequence.stage["name"], "reverse_low")

    def test_actuator_time_mode_skips_motion_feedback_only(self):
        config = dict(self._config(), transition_mode="actuator_time")
        sequence = build_trial_sequence("A01", config)
        sequence.start(0.0)
        snapshot = self._snapshot(0)
        for key in ("u_mps", "v_mps", "r_radps"):
            snapshot["latest"].pop(key)
        snapshot["topics"][CORE_TOPICS[0]]["age_s"] = 10.0
        self.assertIsNone(sequence.advance(snapshot, 0.0))
        kind, _command, _note = sequence.advance(snapshot, 0.21)
        self.assertEqual(kind, "stage_start")
        self.assertEqual(sequence.stage["name"], "low")
        snapshot["latest"].update(port_thruster_throttle=10,
                                  starboard_thruster_throttle=10)
        self.assertIsNone(sequence.advance(snapshot, 0.21))
        kind, _command, note = sequence.advance(snapshot, 0.41)
        self.assertEqual(kind, "stage_start")
        self.assertEqual(sequence.stage["kind"], "rest")
        self.assertIn("未确认船舶静止", note)
        snapshot["topics"][CORE_TOPICS[1]]["age_s"] = 0.6
        kind, _command, note = sequence.advance(snapshot, 0.42)
        self.assertEqual(kind, "abort")
        self.assertIn("反馈", note)

    def test_a02_feedback_loss_stops_the_publisher_before_the_next_ramp_update(self):
        # Finish the 30 s baseline, then lose feedback during the 0 -> 35% ramp.
        for mode in ("motion_feedback", "actuator_time"):
            with self.subTest(mode=mode):
                sequence = build_trial_sequence("A02", {"transition_mode": mode})
                sequence.start(0)
                publisher = Mock(active=True)
                updates = []
                publisher.update.side_effect = lambda cmd: updates.append(cmd["port_throttle"])
                frames = [self._snapshot(0) for _ in range(5)]
                frames[-2]["topics"][CORE_TOPICS[1]]["age_s"] = 0.5
                frames[-1]["topics"][CORE_TOPICS[1]]["age_s"] = 0.52
                snapshot = Mock(side_effect=frames)
                events = Mock()
                controller = TrialSequenceController(publisher, sequence, snapshot, events)
                controller._output_command = dict(ZERO_COMMAND)
                with patch("trial_sequence.time") as clock, patch.object(controller._stop_event, "wait"):
                    clock.monotonic.side_effect = [0, 30, 30.02, 30.52, 30.54]
                    controller._run()
                self.assertEqual(sequence.status, "aborted")
                self.assertEqual(snapshot.call_count, 5)
                self.assertEqual(updates, [0, 2])
                self.assertFalse(sequence.samples)
                publisher.stop.assert_called_once_with()
                self.assertEqual([c.args[0] for c in events.call_args_list], ["stage_start", "abort"])
                self.assertIn("超龄", events.call_args.args[1])

    def test_angle_ramp_rejects_invalid_feedback_and_stage_timeout(self):
        for fault in ("missing", "invalid", "timeout"):
            with self.subTest(fault=fault):
                sequence = build_trial_sequence("D01", {"angle_rate_deg_s": 1})
                sequence.start(0)
                publisher = Mock()
                controller = TrialSequenceController(publisher, sequence, None, None)
                controller._output_command = dict(ZERO_COMMAND)
                self.assertIsNone(controller._step(self._snapshot(0), 0))
                self.assertIsNone(controller._step(self._snapshot(0), 1))
                self.assertEqual(publisher.update.call_args.args[0]["port_angle"], 1)
                publisher.update.reset_mock()
                frame = self._snapshot(0)
                if fault == "missing":
                    del frame["latest"]["starboard_thruster_angle"]
                elif fault == "invalid":
                    frame["latest"]["port_thruster_throttle"] = math.nan
                event = controller._step(frame, 60.02 if fault == "timeout" else 2.0)
                self.assertEqual(event[:2], ("abort", ZERO_COMMAND))
                self.assertIn("超时" if fault == "timeout" else "字段无效", event[2])
                publisher.update.assert_not_called()

    def test_ramp_uses_mode_specific_topics_and_excludes_early_stability_samples(self):
        frame = self._snapshot(10)
        del frame["topics"][CORE_TOPICS[0]]
        for mode in ("motion_feedback", "actuator_time"):
            sequence = build_trial_sequence("A03", dict(self._config(), transition_mode=mode,
                                                        throttle_rate_pct_s=5, A03_stage_timeout_s=5))
            sequence.start(0)
            publisher = Mock()
            controller = TrialSequenceController(publisher, sequence, None, None)
            controller._output_command = dict(ZERO_COMMAND)
            first = controller._step(frame, 0)
            if mode == "motion_feedback":
                self.assertEqual(first[:2], ("abort", ZERO_COMMAND))
                publisher.update.assert_not_called()
                continue
            self.assertIsNone(first)
            # Even if the reported feedback is already at target, wait for the ramp.
            self.assertIsNone(controller._step(frame, 1.5))
            self.assertIsNone(controller._step(frame, 2.0))
            self.assertFalse(sequence.samples)
            self.assertIsNone(controller._step(frame, 2.02))
            self.assertIsNone(controller._step(frame, 2.20))
            self.assertEqual(controller._step(frame, 2.23)[0], "stage_start")

    def test_stability_requires_new_feedback_from_each_required_stream(self):
        for mode in ("actuator_time", "motion_feedback"):
            with self.subTest(mode=mode):
                sequence = build_trial_sequence("A01", dict(self._config(), transition_mode=mode))
                sequence.start(0)
                frame = self._snapshot(0)
                pose, feedback = (frame["topics"][topic] for topic in CORE_TOPICS)
                for topic in (pose, feedback):
                    topic["received_monotonic_s"] = 0.0
                self.assertIsNone(sequence.advance(frame, 0))
                # Polling the same message past the 0.2 s window cannot advance.
                pose["age_s"] = feedback["age_s"] = 0.21
                self.assertIsNone(sequence.advance(frame, 0.21))
                self.assertEqual(len(sequence.samples), 1)
                feedback.update(age_s=0.0, received_monotonic_s=0.22)
                pose["age_s"] = 0.22
                event = sequence.advance(frame, 0.22)
                if mode == "motion_feedback":
                    self.assertIsNone(event)
                    pose.update(age_s=0.0, received_monotonic_s=0.23)
                    feedback["age_s"] = 0.01
                    event = sequence.advance(frame, 0.23)
                self.assertEqual(event[0], "stage_start")

    def test_transition_mode_is_validated_and_traceable(self):
        self.assertEqual(default_sequence_config()["transition_mode"], "motion_feedback")
        with self.assertRaises(ValueError):
            build_trial_sequence("A01", dict(self._config(), transition_mode="invalid"))
        sequence = build_trial_sequence(
            "A01", dict(self._config(), transition_mode="actuator_time"))
        self.assertIn("执行器+时间", sequence_summary(sequence))

    def test_default_parameter_file_is_valid_and_versioned(self):
        config = load_sequence_config()
        self.assertEqual(config["schema_version"], 1)
        self.assertTrue(config["sequence_version"])
        for action_id in ("A01", "A02", "A03"):
            sequence = build_trial_sequence(action_id, config)
            self.assertEqual(sequence.parameter_card_version, config["parameter_card_version"])
        with self.assertRaises(ValueError):
            build_trial_sequence("A01", dict(config, throttle_rate_pct_s=0))

    def test_public_stop_cancels_active_sequence(self):
        backend = RosBackend()
        controller = Mock(active=True)
        backend.sequence_controller = controller
        backend.stop_command()
        controller.cancel.assert_called_once_with("人工停止航次序列并发送零指令")
        self.assertIsNone(backend.sequence_controller)
    def test_all_66_actions_have_executable_parameterized_stages(self):
        config = load_sequence_config()
        self.assertEqual(len(SUPPORTED_SEQUENCE_ACTIONS), 66)
        for action_id in SUPPORTED_SEQUENCE_ACTIONS:
            with self.subTest(action_id=action_id):
                sequence = build_trial_sequence(action_id, config)
                self.assertTrue(sequence.stages)
                self.assertEqual(sequence.action_id, action_id)
                for stage in sequence.stages:
                    normalize_command(stage["command"])
                    self.assertGreater(stage["timeout_s"], 0)
                    self.assertGreaterEqual(stage["timeout_s"], stage["min_duration_s"])
                    self.assertGreater(stage["stable_window_s"], 0)

    def test_representative_extended_actions_have_distinct_commands(self):
        config = load_sequence_config()
        self.assertEqual([stage["command"]["port_throttle"]
                          for stage in build_trial_sequence("A04", config).stages],
                         [35, 60, 35, 0])
        turning = build_trial_sequence("B01", config).stages
        self.assertTrue(any(stage["command"]["port_angle"] == 30 for stage in turning))
        s_turn = build_trial_sequence("C01", config).stages
        self.assertTrue(any(stage["command"]["port_angle"] == 10 for stage in s_turn))
        self.assertTrue(any(stage["command"]["port_angle"] == -10 for stage in s_turn))
        self.assertTrue(any(stage["command"]["port_angle"] == 180
                            for stage in build_trial_sequence("D02", config).stages))
        self.assertTrue(any(stage["command"]["port_throttle"] == 15
                            and stage["command"]["starboard_throttle"] == 10
                            for stage in build_trial_sequence("E01", config).stages))
        self.assertTrue(any(stage["command"]["port_angle"] == -90
                            for stage in build_trial_sequence("F01", config).stages))
        self.assertTrue(any(stage["command"]["port_angle"] == 2
                            for stage in build_trial_sequence("G01", config).stages))
        self.assertTrue(any(abs(stage["command"]["port_angle"]) == 60
                            for stage in build_trial_sequence("F07", config).stages))


class SimulatedTopicsTest(unittest.TestCase):
    def test_all_action_stages_have_finite_motion_and_expected_directions(self):
        config = load_sequence_config(Path(__file__).resolve().parents[1] /
                                      "ros1_trial_ui" / "sequence_params_sim.json")
        for action_id in SUPPORTED_SEQUENCE_ACTIONS:
            with self.subTest(action_id=action_id):
                simulator = TopicSimulator(config)
                simulator.set_action(action_id)
                for stage in simulator.stages:
                    simulator.stage = stage
                    simulator.command = dict(stage["command"])
                    u, v, r = simulator.motion()
                    self.assertTrue(all(math.isfinite(value) for value in (u, v, r)))
                    direction = stage.get("direction", 0)
                    if stage["kind"] == "turn" and direction:
                        self.assertGreater(r * direction * config["left_r_sign"], 0)
                    if stage["kind"] == "lateral" and direction:
                        self.assertGreater(v * direction * config["left_v_sign"], 0)
                    if stage["kind"] == "speed" and direction:
                        self.assertGreater(u * direction, 0)

    def test_all_66_simulated_actions_complete_the_sequence_state_machine(self):
        config = load_sequence_config(Path(__file__).resolve().parents[1] /
                                      "ros1_trial_ui" / "sequence_params_sim.json")
        completed = []
        for action_id in SUPPORTED_SEQUENCE_ACTIONS:
            with self.subTest(action_id=action_id):
                simulator = TopicSimulator(config)
                simulator.set_action(action_id)
                sequence = build_trial_sequence(action_id, config)
                sequence.start(0.0)
                simulator.on_event(SimpleNamespace(data=json.dumps({
                    "event": "trial_sequence_start", "note": action_id})))
                now = 0.0
                deadline = sum(stage["timeout_s"] for stage in sequence.stages) + 1.0
                while sequence.status == "running" and now <= deadline:
                    simulator.command = sequence.command
                    u, v, r = simulator.motion()
                    command = sequence.command
                    snapshot = {
                        "latest": {
                            "u_mps": u, "v_mps": v, "r_radps": r,
                            "port_thruster_throttle": command["port_throttle"],
                            "starboard_thruster_throttle": command["starboard_throttle"],
                            "port_thruster_angle": command["port_angle"],
                            "starboard_thruster_angle": command["starboard_angle"],
                        },
                        "topics": {topic: {"age_s": 0.0} for topic in CORE_TOPICS},
                    }
                    transition = sequence.advance(snapshot, now)
                    if transition is not None:
                        self.assertNotEqual(transition[0], "abort", transition[2])
                        simulator.on_event(SimpleNamespace(data=json.dumps({
                            "event": "trial_sequence_" + transition[0],
                            "note": transition[2],
                        })))
                    now += 0.02
                self.assertEqual(sequence.status, "completed")
                completed.append(action_id)
        self.assertEqual(completed, list(SUPPORTED_SEQUENCE_ACTIONS))

    def test_all_66_actions_complete_in_actuator_time_mode_without_motion_samples(self):
        config = load_sequence_config(Path(__file__).resolve().parents[1] /
                                      "ros1_trial_ui" / "sequence_params_sim.json")
        config["transition_mode"] = "actuator_time"
        for action_id in SUPPORTED_SEQUENCE_ACTIONS:
            with self.subTest(action_id=action_id):
                sequence = build_trial_sequence(action_id, config)
                sequence.start(0.0)
                now = 0.0
                deadline = sum(stage["timeout_s"] for stage in sequence.stages) + 1.0
                while sequence.status == "running" and now <= deadline:
                    command = sequence.command
                    snapshot = {
                        "latest": {
                            "port_thruster_throttle": command["port_throttle"],
                            "starboard_thruster_throttle": command["starboard_throttle"],
                            "port_thruster_angle": command["port_angle"],
                            "starboard_thruster_angle": command["starboard_angle"],
                        },
                        "topics": {
                            CORE_TOPICS[0]: {"age_s": 10.0},
                            CORE_TOPICS[1]: {"age_s": 0.0},
                        },
                    }
                    transition = sequence.advance(snapshot, now)
                    if transition is not None:
                        self.assertNotEqual(transition[0], "abort", transition[2])
                    now += 0.02
                self.assertEqual(sequence.status, "completed")

    def test_metadata_and_stage_events_change_simulated_action_and_stage(self):
        simulator = TopicSimulator(default_sequence_config())
        metadata = SimpleNamespace(data=json.dumps({"run": {"action_id": "B01"}}))
        simulator.on_metadata(metadata)
        self.assertEqual(simulator.action_id, "B01")
        event = SimpleNamespace(data=json.dumps({
            "event": "trial_sequence_stage_start",
            "note": "B01 · turn · 双机 10% / 30°",
        }))
        simulator.on_event(event)
        self.assertEqual(simulator.stage["kind"], "turn")
        self.assertEqual(simulator.stage["direction"], 1)
        simulator.on_event(SimpleNamespace(data=json.dumps({
            "event": "trial_sequence_complete", "note": "done"})))
        self.assertIsNone(simulator.stage)


class EmergencyStopTest(unittest.TestCase):
    def test_sequence_waits_for_zero_frames_and_both_actual_angles(self):
        sequence = EmergencyStopSequence(initial_sequence=10)
        self.assertIsNone(sequence.advance(14, 0, 0, 0.1, 0.0))
        kind, command, _note = sequence.advance(15, 0, 0, 0.1, 0.0)
        self.assertEqual(kind, "rotate")
        self.assertEqual(command, emergency_command(0, 180))
        self.assertIsNone(sequence.advance(16, 150, -151, 0.1, 0.1))
        self.assertIsNone(sequence.advance(17, 151, 149, 0.1, 0.2))
        kind, command, _note = sequence.advance(18, 151, -151, 0.1, 0.3)
        self.assertEqual(kind, "thrust")
        self.assertEqual(command, emergency_command(70, 180))
        kind, command, _note = sequence.advance(19, 151, -151, None, 0.4)
        self.assertEqual(kind, "aborted")
        self.assertEqual(command, emergency_command(0, 180))

    def test_rotate_timeout_and_stale_feedback_abort_without_thrust(self):
        sequence = EmergencyStopSequence(initial_sequence=0, rotate_timeout=10.0)
        sequence.advance(5, 0, 0, 0.1, 1.0)
        self.assertIsNone(sequence.advance(6, 175, 100, 0.1, 2.0))
        kind, command, note = sequence.advance(7, 175, 175, None, 11.1)
        self.assertEqual(kind, "aborted")
        self.assertIn("超时", note)
        self.assertEqual(command, emergency_command(0, 180))
        stale = EmergencyStopSequence(initial_sequence=0)
        stale.advance(5, 0, 0, 0.1, 1.0)
        kind, command, note = stale.advance(6, 175, 175, 0.6, 1.1)
        self.assertEqual(kind, "aborted")
        self.assertIn("超龄", note)
        self.assertEqual(command, emergency_command(0, 180))

    def test_manual_commands_are_rejected_during_emergency(self):
        backend = RosBackend()
        backend.emergency_controller = SimpleNamespace(active=True)
        with self.assertRaises(RecorderError):
            backend.update_command(emergency_command(20, 0))
        with self.assertRaises(RecorderError):
            backend.send_command_once(emergency_command(20, 0))


class LinkedCommandTest(unittest.TestCase):
    def test_control_subscriber_count_uses_master_subscriber_list(self):
        backend = RosBackend()
        backend.rospy = SimpleNamespace(get_name=lambda: "/sea_trial_test")
        master = Mock()
        master.getSystemState.return_value = [
            [("/control/control_cmd", ["/controller"])],
            [("/control/control_cmd", ["/rosbag", "/controller"]),
             ("/other_topic", ["/other_node"])],
            [],
        ]
        backend.rosgraph = SimpleNamespace(Master=lambda _name: master)
        self.assertEqual(backend.control_subscriber_count(), 2)

    def test_linked_command_waits_for_recorder_subscription(self):
        backend = SimpleNamespace(start_command=Mock(), stop_command=Mock())
        archive = SimpleNamespace(manifest={"status": "recording"})
        recorder = RosRunRecorder(backend, archive)
        recorder.mark = Mock()
        command = dict(ZERO_COMMAND, port_throttle=20, starboard_throttle=20)
        note = recorder.start_linked_command(command, "on-error", "左：20% / 0°")
        backend.start_command.assert_called_once_with(
            command, on_error="on-error", wait_for_subscribers=True)
        recorder.mark.assert_called_once_with("manual_control_enable", note)
        backend.stop_command.assert_not_called()

    def test_linked_command_failure_closes_interrupted_run(self):
        backend = SimpleNamespace(
            start_command=Mock(side_effect=RecorderError("conflicting publisher")),
            stop_command=Mock())
        archive = SimpleNamespace(manifest={"status": "recording"})
        recorder = RosRunRecorder(backend, archive)
        recorder.mark = Mock()
        def stop(coverage, note):
            archive.manifest.update(status="closed", coverage_status=coverage)
        recorder.stop = Mock(side_effect=stop)
        with self.assertRaises(RecorderError) as caught:
            recorder.start_linked_command(dict(ZERO_COMMAND), None, "zero")
        self.assertIn("本次 run 已按中断收尾", str(caught.exception))
        backend.stop_command.assert_not_called()
        self.assertEqual(recorder.mark.call_args.args[0], "manual_control_error")
        self.assertEqual(recorder.stop.call_args.args[0], "interrupted")

    def test_trial_sequence_start_failure_closes_interrupted_run(self):
        backend = SimpleNamespace(
            start_command=Mock(side_effect=RecorderError("conflicting publisher")),
            stop_command=Mock())
        archive = SimpleNamespace(manifest={"status": "recording"})
        recorder = RosRunRecorder(backend, archive)
        recorder.mark = Mock()
        def stop(coverage, note):
            archive.manifest.update(status="closed", coverage_status=coverage)
        recorder.stop = Mock(side_effect=stop)
        sequence = build_trial_sequence(
            "A01", dict(default_sequence_config(), transition_mode="actuator_time"))
        with self.assertRaises(RecorderError) as caught:
            recorder.start_trial_sequence(sequence, None, lambda _kind, _note: None)
        self.assertIn("本次 run 已按中断收尾", str(caught.exception))
        self.assertEqual(archive.manifest["trial_sequence"]["transition_mode"], "actuator_time")
        self.assertEqual(recorder.mark.call_args.args[0], "trial_sequence_error")
        self.assertEqual(recorder.stop.call_args.args[0], "interrupted")

    def test_linked_command_stops_output_if_event_marking_fails(self):
        backend = SimpleNamespace(start_command=Mock(), stop_command=Mock())
        archive = SimpleNamespace(manifest={"status": "recording"})
        recorder = RosRunRecorder(backend, archive)
        recorder.mark = Mock(side_effect=RecorderError("rosbag exited"))
        def stop(coverage, note):
            archive.manifest.update(status="closed", coverage_status=coverage)
        recorder.stop = Mock(side_effect=stop)
        with self.assertRaises(RecorderError):
            recorder.start_linked_command(dict(ZERO_COMMAND), None, "zero")
        backend.stop_command.assert_called_once_with()
        self.assertEqual(recorder.stop.call_args.args[0], "interrupted")


class ArchiveTest(unittest.TestCase):
    def test_events_segments_and_hashes_are_traceable(self):
        with tempfile.TemporaryDirectory() as root:
            config = trial_config()
            archive = RunArchive(root, config, list(CORE_TOPICS), {})
            archive.create()
            with self.assertRaises(FileExistsError):
                RunArchive(root, config, list(CORE_TOPICS), {}).create()
            archive.set_recording(100)
            first = archive.append_event("initial_state_start")
            first["ros_time_ns"] = 100
            archive.new_segment("M01.02", 200)
            archive.append_event("zero_cross_water", "test event")
            bag = archive.folder / "raw_test.bag"
            bag.write_bytes(b"test bag bytes")
            manifest = archive.finish("not_achieved", 300, 0, "fixture")
            self.assertEqual(manifest["status"], "closed")
            self.assertEqual(manifest["coverage_status"], "not_achieved")
            self.assertEqual(manifest["run"]["split"], "train")
            self.assertEqual(len(manifest["segments"]), 2)
            self.assertEqual(manifest["segments"][0]["plan_cell_id"], "M01.01")
            self.assertEqual(manifest["segments"][1]["segment_id"], "seg002")
            self.assertEqual(len(manifest["bag_files"][0]["sha256"]), 64)
            self.assertIn("sequence_params.json", manifest["source_sha256"])
            events = [json.loads(line) for line in (archive.folder / "events.jsonl").read_text().splitlines()]
            self.assertTrue(all(event["run_id"] == config["run_id"] for event in events))
            self.assertEqual(events[-1]["plan_cell_id"], "M01.02")
            self.assertIn("coverage_not_achieved", manifest["quality_flags"])


if __name__ == "__main__":
    unittest.main()
