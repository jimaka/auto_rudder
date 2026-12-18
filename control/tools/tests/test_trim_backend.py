"""ROS-free checks for the straight-trim readback and its subscriber guard."""
from pathlib import Path
import sys
import threading
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "ros1_trial_ui"))

from command_control import CONTROL_TOPIC, ZERO_COMMAND
from ros_backend import RecorderError, RosBackend
from trial_plan import CORE_TOPICS


class TrimBackendTest(unittest.TestCase):
    def setUp(self):
        self.backend = RosBackend()
        self.ros = self.backend.rospy = Mock()
        self.ros.get_name.return_value = "/trial_ui"
        self.ros.get_published_topics.return_value = [
            (CORE_TOPICS[0], "elane_msgs/FusionPoseStamped"),
            (CORE_TOPICS[1], "elane_msgs/ThrusterFeedback"),
        ]
        self.backend.roslib_message = Mock()
        self.message = lambda: SimpleNamespace(header=SimpleNamespace())
        self.backend.roslib_message.get_message_class.return_value = self.message
        self.backend.rosgraph = Mock()
        self.backend.rosgraph.Master.return_value.getSystemState.return_value = [
            [], [(CONTROL_TOPIC, ["/trial_ui"])], []]
        self.publisher = self.ros.Publisher.return_value
        self.nodes = self.backend.rosgraph.Master.return_value.getSystemState.return_value[1][0][1]
        self.connected = {"/trial_ui"}
        self.publisher.impl.has_connection.side_effect = self.connected.__contains__

    def test_selected_command_topic_can_start_publishing_later(self):
        self.backend.subscribe(list(CORE_TOPICS) + [CONTROL_TOPIC, "/unpublished"])
        self.assertEqual(self.ros.Subscriber.call_count, 3)
        self.backend.roslib_message.get_message_class.assert_called_with("elane_msgs/ControlCmd")
        args, kwargs = self.ros.Subscriber.call_args
        self.assertEqual(args[:2], (CONTROL_TOPIC, self.message))
        self.assertIsNone(self.backend.snapshot()["topics"][CONTROL_TOPIC]["age_s"])
        args[2](SimpleNamespace(port_thruster_angle=4), kwargs["callback_args"])
        snapshot = self.backend.snapshot()
        self.assertEqual(snapshot["latest"]["cmd_port_thruster_angle"], 4)
        self.assertEqual(snapshot["topics"][CONTROL_TOPIC]["type"], "elane_msgs/ControlCmd")
        self.ros.Subscriber.reset_mock()
        self.backend.subscribe(list(CORE_TOPICS))
        self.assertEqual(self.ros.Subscriber.call_count, 2)
        self.assertNotIn(CONTROL_TOPIC, self.backend.snapshot()["topics"])

    def test_local_readback_alone_cannot_enable_single_or_linked_output(self):
        self.backend.subscribe([CONTROL_TOPIC])
        with patch("ros_backend.time.monotonic", side_effect=range(0, 100, 3)):
            with self.assertRaisesRegex(RecorderError, "订阅者连接超时"):
                self.backend.send_command_once(ZERO_COMMAND)
            with self.assertRaisesRegex(RecorderError, "订阅者连接超时"):
                self.backend.start_command(ZERO_COMMAND, wait_for_subscribers=True)
        self.assertIsNone(self.backend.command_publisher)
        self.backend.close()
        self.publisher.publish.assert_not_called()
        self.assertEqual(self.publisher.unregister.call_count, 2)

    def test_readback_and_external_subscriber_allow_single_output(self):
        self.backend.subscribe([CONTROL_TOPIC])
        self.nodes.append("/controller")
        self.connected.add("/controller")
        self.backend.send_command_once(dict(ZERO_COMMAND, port_angle=3))
        self.publisher.publish.assert_called_once()
        self.assertEqual(self.publisher.publish.call_args[0][0].port_thruster_angle, 3)

    def test_external_subscriber_alone_is_enough_without_ui_readback(self):
        self.backend.subscribe(list(CORE_TOPICS))
        self.nodes[:] = ["/controller"]
        self.connected.clear()
        self.connected.add("/controller")
        self.backend.send_command_once(ZERO_COMMAND)
        self.publisher.publish.assert_called_once()

    def prepare_run(self):
        self.bag = "/ship/sea_trial_record_123"
        self.backend.recorder = SimpleNamespace(control_bag_node=self.bag)
        self.nodes.extend(["/chassis_node", "/data_collection_node", "/rostopic_123", self.bag])
        self.connected.update({"/chassis_node", self.bag})

    def test_linked_start_ignores_unconnected_observers_and_checks_actual_recorder(self):
        self.prepare_run()
        first = threading.Event()
        self.publisher.publish.side_effect = lambda _: first.set()
        self.backend.start_command(ZERO_COMMAND, wait_for_subscribers=True)
        self.assertTrue(first.wait(1))
        self.backend.command_publisher.stop(zero_repeats=0)

    def test_recorder_or_receiver_cannot_be_replaced_by_unrelated_connections(self):
        self.prepare_run()
        self.connected.update(self.nodes)
        self.connected.add("/ship/sea_trial_record_previous")
        self.backend.control_receiver = "/chassis_node"
        for missing in (self.bag, "/chassis_node"):
            self.connected.remove(missing)
            with self.subTest(missing=missing), patch(
                    "ros_backend.time.monotonic", side_effect=[0, 10]):
                with self.assertRaises(RecorderError) as caught:
                    self.backend.start_command(ZERO_COMMAND, wait_for_subscribers=True)
                message = str(caught.exception)
                self.assertIn("连续输出未启动", message)
                self.assertIn("本次 rosbag", message)
                if missing == self.bag:
                    self.assertIn(self.bag + "  未连接", message)
                else:
                    self.assertIn("缺少必要连接  /chassis_node", message)
            self.connected.add(missing)
        self.publisher.publish.assert_not_called()

    def test_diagnostics_are_read_only_and_receiver_can_be_pinned(self):
        self.prepare_run()
        self.nodes.append("/unrelated")
        self.backend.control_receiver = "/chassis_node"
        report = self.backend.control_diagnostics()
        self.assertIn("/unrelated", report)
        self.assertIn("只能核对登记", report)
        self.ros.Publisher.assert_not_called()
        self.ros.Subscriber.assert_not_called()
        self.backend.send_command_once(ZERO_COMMAND)
        self.publisher.publish.assert_called_once()
        self.assertIn("登记但未连接", self.backend.control_diagnostics())

    def test_receiver_registers_after_advertising(self):
        self.prepare_run()
        self.backend.control_receiver = "/chassis_node"
        self.nodes.remove("/chassis_node")
        self.connected.remove("/chassis_node")

        def register(_delay):
            if "/chassis_node" not in self.nodes:
                self.nodes.append("/chassis_node")
                self.connected.add("/chassis_node")

        with patch("ros_backend.time.sleep", side_effect=register), patch(
                "ros_backend.time.monotonic", side_effect=[0, 0.1, 0.6, 2.1]):
            self.backend.send_command_once(ZERO_COMMAND)
        self.publisher.publish.assert_called_once()

    def test_manual_start_honors_selected_receiver(self):
        self.prepare_run()
        self.backend.control_receiver = "/wrong_receiver"
        with patch("ros_backend.time.monotonic", side_effect=[0, 10]):
            with self.assertRaisesRegex(RecorderError, "未登记  /wrong_receiver"):
                self.backend.start_command(ZERO_COMMAND)
        self.publisher.publish.assert_not_called()

    def test_observers_do_not_substitute_for_a_missing_receiver(self):
        self.prepare_run()
        self.nodes.remove("/chassis_node")
        self.nodes.append("/sea_trial_animation_bridge_321")
        self.connected.clear()
        self.connected.update(self.nodes)
        with patch("ros_backend.time.monotonic", side_effect=[0, 10]):
            with self.assertRaisesRegex(RecorderError, "未发现独立控制接收节点"):
                self.backend.start_command(ZERO_COMMAND, wait_for_subscribers=True)
        for observer in self.nodes:
            self.backend.control_receiver = observer
            with self.subTest(name=observer), self.assertRaisesRegex(RecorderError, "监视节点"):
                self.backend.send_command_once(ZERO_COMMAND)
        self.backend.control_receiver = "/chassis_node"
        with patch("ros_backend.time.monotonic", side_effect=[0, 10]):
            with self.assertRaisesRegex(RecorderError, "未登记  /chassis_node"):
                self.backend.send_command_once(ZERO_COMMAND)
        self.publisher.publish.assert_not_called()

    def test_invalid_or_missing_fields_expire_without_erasing_other_topics(self):
        self.backend.subscribe(list(CORE_TOPICS) + [CONTROL_TOPIC])
        pose, feedback = CORE_TOPICS
        receive = self.backend._on_message
        receive(SimpleNamespace(velocity=SimpleNamespace(x=2, y=0)), pose)
        receive(SimpleNamespace(port_thruster_angle=4, starboard_thruster_angle=5), feedback)
        receive(SimpleNamespace(port_thruster_angle=6), CONTROL_TOPIC)
        receive(SimpleNamespace(port_thruster_angle=float("nan")), feedback)
        self.assertEqual(self.backend.snapshot()["latest"],
                         {"u_mps": 2, "v_mps": 0, "cmd_port_thruster_angle": 6})
        receive(SimpleNamespace(port_thruster_angle=3), feedback)
        receive(SimpleNamespace(port_thruster_angle=float("inf")), CONTROL_TOPIC)
        receive(SimpleNamespace(velocity=SimpleNamespace(x=1)), pose)
        self.assertEqual(self.backend.snapshot()["latest"], {"u_mps": 1, "port_thruster_angle": 3})


if __name__ == "__main__":
    unittest.main()
