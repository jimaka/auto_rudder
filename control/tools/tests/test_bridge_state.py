"""ROS1 bridge message and WebSocket state contracts, without a ROS installation."""
import json
import math
from pathlib import Path
import sys
import tempfile
from types import SimpleNamespace as Message
import unittest
from unittest.mock import Mock, patch

HERE = Path(__file__).resolve().parents[1] / "ros1_trial_ui"
sys.path.insert(0, str(HERE))

from bridge_state import BridgeState, fill_feedback
from ros1_bridge import SIM_CONFIG, attach_ros
from ros_backend import RecorderError, RosRunRecorder
from trial_sequence import load_sequence_config


def drive(pt=35, pa=-30, st=10, sa=90):
    return Message(port_thruster_throttle=pt, port_thruster_angle=pa,
                   starboard_thruster_throttle=st, starboard_thruster_angle=sa)


class BridgeStateTest(unittest.TestCase):
    def setUp(self):
        self.clock = Mock(return_value=10.0)
        self.config = load_sequence_config(SIM_CONFIG)
        self.master = "http://127.0.0.1:49152"
        self.state = BridgeState("simulation", self.master, self.config, self.clock)
        self.pose = Message(header=Message(), position=Message(), rpy=Message(),
                            orientation=Message(), velocity=Message(),
                            angular_velocity=Message(), velocity_enu=Message())
        self.feedback = Message(header=Message())
        vessel = Message(x=12, y=-5, yaw=math.pi / 2, u=2, v=-1, r=-0.3,
                         feedback=(25, -20, 6, 70))
        fill_feedback(self.pose, self.feedback, "stamp", 42, vessel, (35, -30, 10, 90))

    def test_ros_fields_and_websocket_units(self):
        p, f = self.pose, self.feedback
        for msg in (p, f):
            self.assertEqual((msg.header.stamp, msg.header.seq), ("stamp", 42))
        self.assertEqual(p.header.frame_id, "enu")
        self.assertAlmostEqual(p.orientation.z, math.sqrt(0.5))
        self.assertAlmostEqual(p.orientation.w, math.sqrt(0.5))
        self.assertAlmostEqual(p.velocity_enu.x, 1)
        self.assertAlmostEqual(p.velocity_enu.y, 2)
        self.assertEqual((f.thruster_system_type, f.driving_mode), (3, 5))
        for field, value in vars(drive()).items():
            self.assertEqual(getattr(f, field + "_request"), value)
        self.state.on_published(p, f)
        self.clock.return_value += 0.25
        frame = json.loads(json.dumps(self.state.snapshot(), allow_nan=False))
        self.assertEqual((frame["type"], frame["mode"], frame["master_uri"], frame["tick"]),
                         ("state", "simulation", self.master, 5))
        self.assertTrue(frame["valid"])
        self.assertEqual([frame[k] for k in ("x", "y", "yaw", "u", "v", "r")],
                         [12, -5, math.pi / 2, 2, -1, -0.3])
        self.assertEqual(frame["feedback"], [25, -20, 6, 70])
        self.assertEqual(frame["rpm"], [500, 120])
        self.assertEqual(frame["counts"], dict(pose=1, feedback=1, command=0))

    def test_command_watchdog_and_recovery(self):
        state = self.state
        self.assertIsNone(state.snapshot()["command"])
        self.assertEqual(state.target(self.clock()), (0, 0, 0, 0))
        state.on_command(drive(100, 180, 0, -180))
        self.clock.return_value += 0.5
        self.assertEqual(state.target(self.clock()), (100, 180, 0, -180))
        self.assertFalse(state.snapshot()["command_stale"])
        self.clock.return_value += 0.001
        self.assertEqual(state.target(self.clock()), (0, 0, 0, 0))
        self.assertTrue(state.snapshot()["command_stale"])
        state.on_command(drive())
        self.assertEqual(state.target(self.clock()), (35, -30, 10, 90))
        self.assertEqual(state.snapshot()["counts"]["command"], 2)

    def test_invalid_command_immediately_clears_previous_target(self):
        incomplete = drive()
        del incomplete.starboard_thruster_angle
        for msg in (incomplete, drive(pt=-1), drive(st=101), drive(pa=-181),
                    drive(sa=181), drive(st=0.5), drive(pa=math.nan), drive(sa=math.inf)):
            with self.subTest(msg=msg):
                self.state.on_command(drive())
                self.state.on_command(msg)
                self.assertEqual(self.state.target(self.clock()), (0, 0, 0, 0))
                self.assertIsNone(self.state.snapshot()["command"])
                self.assertTrue(self.state.snapshot()["command_stale"])

    def test_each_stream_must_be_fresh_and_complete(self):
        state = self.state
        state.on_pose(self.pose)
        frame = state.snapshot()
        self.assertFalse(frame["valid"])
        self.assertTrue(frame["pose_valid"])
        self.assertFalse(frame["feedback_valid"])
        state.on_feedback(self.feedback)
        self.assertTrue(state.snapshot()["valid"])
        for receive, msg in ((state.on_pose, self.pose), (state.on_feedback, self.feedback)):
            self.clock.return_value += 0.75
            receive(msg)
            frame = state.snapshot()
            self.assertFalse(frame["valid"])
            self.assertEqual(frame["pose_valid"], msg is self.pose)
            self.assertEqual(frame["feedback_valid"], msg is self.feedback)
            state.on_published(self.pose, self.feedback)
            self.assertTrue(state.snapshot()["valid"])
        del self.feedback.starboard_thruster_rpm
        state.on_feedback(self.feedback)
        self.assertFalse(state.snapshot()["valid"])
        self.feedback.starboard_thruster_rpm = 120
        state.on_feedback(self.feedback)
        self.assertTrue(state.snapshot()["valid"])
        self.pose.rpy.yaw = math.nan
        state.on_pose(self.pose)
        self.assertFalse(state.snapshot()["valid"])
        json.dumps(state.snapshot(), allow_nan=False)

    def test_run_events_and_latched_metadata(self):
        state = self.state
        run = dict(run_id="sim1", action_id="B03", segment_id="seg001")

        def event(name, note=""):
            state.on_event(Message(data=json.dumps(dict(run, event=name, note=note))))
            return state.snapshot()

        metadata = Message(data=json.dumps(dict(run=run)))
        state.on_metadata(metadata)
        self.assertFalse(state.snapshot()["recording"])
        self.assertTrue(event("run_start")["recording"])
        self.assertEqual(event("trial_sequence_start")["stage"], "turn_initial")
        self.assertEqual(event("trial_sequence_stage_start", "B03 · turn · 2/3")["stage"], "turn")
        state.on_pose(self.pose)
        self.clock.return_value += 0.25
        marks = event("custom")["marks"]
        self.assertEqual(marks, [dict(x=12, y=-5, tick=5)])
        stale = dict(run, run_id="previous")
        state.on_metadata(Message(data=json.dumps(dict(run=stale))))
        self.assertEqual(state.snapshot()["run_id"], "sim1")
        self.assertEqual(state.snapshot()["stage"], "turn")
        self.clock.return_value += 1
        self.assertEqual(event("command_change")["marks"], marks)
        self.assertEqual(event("trial_sequence_complete")["stage"], "")
        ended = event("run_end")
        self.assertFalse(ended["recording"])
        self.assertEqual(ended["event_id"], 7)
        state.on_metadata(metadata)
        state.on_event(Message(data="invalid"))
        state.on_event(Message(data=json.dumps(dict(run, event=None))))
        state.on_metadata(Message(data='{"run":null}'))
        self.assertEqual(state.snapshot(), ended)
        run.update(run_id="sim2", action_id="E05", segment_id="seg002")
        state.on_metadata(Message(data=json.dumps(dict(run=run))))
        frame = state.snapshot()
        self.assertEqual({key: frame[key] for key in run}, run)
        self.assertEqual((frame["marks"], frame["stage"], frame["event"]), ([], "", ""))

    def test_monitor_only_subscribes(self):
        state = BridgeState("monitor", self.master, self.config, self.clock)
        rospy = Mock()
        elane = Message(ControlCmd=Message, FusionPoseStamped=Message, ThrusterFeedback=Message)
        with patch.dict(sys.modules, {"elane_msgs.msg": elane, "std_msgs.msg": Message(String=Message)}):
            subscribers, timer = attach_ros(rospy, state)
        self.assertEqual(len(subscribers), 5)
        self.assertEqual({call.args[0]: call.args[2] for call in rospy.Subscriber.call_args_list}, {
            "/control/control_cmd": state.on_command, "/sea_trial/event": state.on_event,
            "/sea_trial/run_metadata": state.on_metadata, "/localization/fusion_pose": state.on_pose,
            "/system/chassis_feedback": state.on_feedback,
        })
        self.assertIsNone(timer)
        rospy.Publisher.assert_not_called()
        rospy.Timer.assert_not_called()


class RosbagConnectionTest(unittest.TestCase):
    def test_waits_for_last_split_before_hashing(self):
        with tempfile.TemporaryDirectory() as directory, patch("ros_backend.time.sleep") as sleep:
            folder = Path(directory)
            (folder / "raw_0.bag").touch()
            active = folder / "raw_1.bag.active"
            active.touch()
            archive = Mock(folder=folder, manifest={})
            recorder = RosRunRecorder(Mock(), archive)
            recorder.process = Mock()
            recorder.process.wait.return_value = 0
            recorder._event = Mock()

            def complete_write(delay):
                if delay == 0.05:
                    archive.finish.assert_not_called()
                    active.rename(folder / "raw_1.bag")

            sleep.side_effect = complete_write
            recorder.stop("not_assessed")
            self.assertTrue((folder / "raw_1.bag").exists())
            archive.finish.assert_called_once()

    def test_unfinished_split_times_out_without_closing_manifest(self):
        with tempfile.TemporaryDirectory() as directory, patch("ros_backend.time.sleep"), \
                patch("ros_backend.time.monotonic", side_effect=[0, 31]):
            folder = Path(directory)
            (folder / "raw_0.bag.active").touch()
            recorder = RosRunRecorder(Mock(), Mock(folder=folder, manifest={}))
            recorder.process = Mock()
            recorder.process.wait.return_value = 0
            recorder._event = Mock()
            with self.assertRaises(RecorderError):
                recorder.stop("not_assessed")
            recorder.archive.finish.assert_not_called()
            self.assertFalse(recorder.stopping)

    def test_run_start_waits_for_named_recorder_on_both_topics(self):
        with tempfile.TemporaryDirectory() as directory, \
                patch("ros_backend.subprocess.Popen") as launch, patch("ros_backend.time.sleep") as wait:
            folder = Path(directory)
            (folder / "raw_test.bag.active").touch()
            launch.return_value.poll.return_value = None
            backend = Mock()
            backend.rospy.get_namespace.return_value = "/test/"
            events, metadata = backend.event_publisher, backend.metadata_publisher
            for publisher in (events, metadata):
                publisher.get_num_connections.return_value = 2  # unrelated viewers
            events.impl.has_connection.side_effect = [False, True, True]
            metadata.impl.has_connection.side_effect = [False, True]
            recorder = RosRunRecorder(backend, Mock(folder=folder, manifest={"topics": []}))
            recorder._metadata_payload = Mock(return_value={})
            recorder._event = Mock()
            recorder.start()
            recorder.log_stream.close()
            command = launch.call_args.args[0]
            name = next(arg.split(":=")[1] for arg in command if arg.startswith("__name:="))
            self.assertIn("__ns:=/test/", command)
            self.assertEqual(wait.call_count, 2)
            events.impl.has_connection.assert_called_with("/test/" + name)
            metadata.impl.has_connection.assert_called_with("/test/" + name)
            self.assertEqual(recorder._event.call_args.args[0], "run_start")


if __name__ == "__main__":
    unittest.main()
