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

HERE = Path(__file__).resolve().parents[1] / "ros1_trial_ui"
sys.path.insert(0, str(HERE))

from archive import RunArchive
from command_control import (COMMAND_KEYS, ZERO_COMMAND, CommandPublisher, apply_link,
                             normalize_command)
from ros_backend import extract_telemetry
from trial_plan import (ACTIONS, CORE_TOPICS, default_plan_cell, make_run_id,
                        normalize_topics, normalize_trial)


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
        self.assertEqual(normalize_topics([]), list(CORE_TOPICS))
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
                          "starboard_throttle": -25, "starboard_angle": 30})
        time.sleep(0.05)
        publisher.stop()
        independent = [message for message in messages
                       if message.port_thruster_throttle == 35]
        self.assertTrue(independent)
        self.assertEqual(independent[-1].starboard_thruster_throttle, -25)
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
            events = [json.loads(line) for line in (archive.folder / "events.jsonl").read_text().splitlines()]
            self.assertTrue(all(event["run_id"] == config["run_id"] for event in events))
            self.assertEqual(events[-1]["plan_cell_id"], "M01.02")
            self.assertIn("coverage_not_achieved", manifest["quality_flags"])


if __name__ == "__main__":
    unittest.main()
