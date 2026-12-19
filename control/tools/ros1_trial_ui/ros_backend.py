"""ROS1 monitoring, managed rosbag recording and explicit manual control."""
from collections import deque
import importlib
import json
import math
import os
from pathlib import Path
import secrets
import signal
import subprocess
import threading
import time

from archive import RunArchive, host_time_ns, utc_now
from command_control import CONTROL_TOPIC, ZERO_COMMAND, CommandPublisher
from emergency_stop import EmergencyStopController, emergency_command
from trial_plan import CORE_TOPICS, EVENT_TOPIC, METADATA_TOPIC
from trial_sequence import TrialSequenceController, sequence_summary


class RecorderError(RuntimeError):
    pass


def _node_list(nodes):
    return "、".join(sorted(nodes)) or "无"


def _finite(value):
    try:
        number = float(value)
    except (TypeError, ValueError):
        return None
    return number if math.isfinite(number) else None


def extract_telemetry(message):
    """Extract the known elane_msgs fields without importing a vessel-specific package."""
    values = {}
    sources = (
        ("position", ("x", "y"), ("x_m", "y_m")),
        ("velocity", ("x", "y"), ("u_mps", "v_mps")),
        ("angular_velocity", ("z",), ("r_radps",)),
        ("rpy", ("roll", "pitch", "yaw"), ("roll_rad", "pitch_rad", "yaw_rad")),
        ("linear_acceleration", ("x", "y"), ("du_mps2", "dv_mps2")),
    )
    for parent, fields, names in sources:
        obj = getattr(message, parent, None)
        if obj is None:
            continue
        for field, name in zip(fields, names):
            number = _finite(getattr(obj, field, None))
            if number is not None:
                values[name] = number
    direct = (
        "port_thruster_throttle", "port_thruster_angle", "port_thruster_rpm",
        "starboard_thruster_throttle", "starboard_thruster_angle", "starboard_thruster_rpm",
        "port_thruster_torque", "starboard_thruster_torque", "port_thruster_power",
        "starboard_thruster_power", "driving_mode", "ship_power",
        "port_rudder_angle", "starboard_rudder_angle", "bow_thruster_throttle",
    )
    for field in direct:
        if hasattr(message, field):
            number = _finite(getattr(message, field))
            if number is not None:
                values[field] = number
    header = getattr(message, "header", None)
    stamp = getattr(header, "stamp", None)
    if stamp is not None and hasattr(stamp, "to_nsec"):
        values["header_time_ns"] = stamp.to_nsec()
    return values


class RosBackend:
    def __init__(self):
        self.rospy = None
        self.rosgraph = None
        self.roslib_message = None
        self.string_message = None
        self.event_publisher = None
        self.metadata_publisher = None
        self.subscribers = []
        self.stats = {}
        self.latest = {}
        self.history = deque(maxlen=3600)
        self.started_monotonic = time.monotonic()
        self.last_history_stamp = None
        self._lock = threading.Lock()
        self.recorder = None
        self.command_publisher = None
        self.control_receiver = ""
        self.emergency_controller = None
        self.sequence_controller = None
        self.field_safety = None

    def connect(self):
        if self.rospy is None:
            try:
                self.rospy = importlib.import_module("rospy")
                self.rosgraph = importlib.import_module("rosgraph")
                self.roslib_message = importlib.import_module("roslib.message")
                self.string_message = importlib.import_module("std_msgs.msg").String
            except ImportError as exc:
                raise RecorderError("ROS1 Python 模块未找到，请先 source ROS Noetic 环境：" + str(exc))
        if not self.rosgraph.is_master_online():
            raise RecorderError("无法连接 ROS Master；请启动 roscore 并检查 ROS_MASTER_URI")
        if not self.rospy.core.is_initialized():
            self.rospy.init_node("sea_trial_data_ui", anonymous=True, disable_signals=True)
        self.event_publisher = self.rospy.Publisher(EVENT_TOPIC, self.string_message, queue_size=100)
        self.metadata_publisher = self.rospy.Publisher(
            METADATA_TOPIC, self.string_message, queue_size=10, latch=True)
        return self.discover_topics()

    def discover_topics(self):
        if self.rospy is None:
            raise RecorderError("尚未连接 ROS")
        try:
            return dict(self.rospy.get_published_topics())
        except Exception as exc:
            raise RecorderError("读取 ROS 话题失败：" + str(exc))

    def subscribe(self, topics):
        if self.rospy is None:
            raise RecorderError("尚未连接 ROS")
        for subscriber in self.subscribers:
            subscriber.unregister()
        self.subscribers = []
        published = self.discover_topics()
        with self._lock:
            self.stats = {topic: {"type": published.get(topic, "未发布"), "count": 0,
                                  "stamps": deque(maxlen=256), "last_received": None,
                                  "header_time_ns": None} for topic in topics}
            self.latest = {}
            self.history.clear()
            self.last_history_stamp = None
        for topic in topics:
            message_type = published.get(topic)
            if topic == CONTROL_TOPIC and not message_type:
                # The UI may be the first publisher, after monitoring starts.
                message_type = "elane_msgs/ControlCmd"
            if not message_type:
                continue
            message_class = self.roslib_message.get_message_class(message_type)
            if message_class is None:
                continue
            subscriber = self.rospy.Subscriber(
                topic, message_class, self._on_message, callback_args=topic, queue_size=100)
            self.subscribers.append(subscriber)

    def _on_message(self, message, topic):
        received = time.monotonic()
        values = extract_telemetry(message)
        with self._lock:
            stat = self.stats.get(topic)
            if stat is None:
                return
            stat["count"] += 1
            stat["stamps"].append(received)
            stat["last_received"] = received
            stat["header_time_ns"] = values.pop("header_time_ns", None)
            if topic == CONTROL_TOPIC:
                stat["type"] = getattr(message, "_type", "elane_msgs/ControlCmd")
                values = {"cmd_" + key: value for key, value in values.items()}
            elif topic not in CORE_TOPICS:
                return
            # A fresh packet must not make absent or non-finite old fields fresh.
            for key in stat.get("fields", ()):
                self.latest.pop(key, None)
            stat["fields"] = tuple(values)
            self.latest.update(values)
            if topic == CORE_TOPICS[0] and (self.last_history_stamp is None
                                            or received - self.last_history_stamp >= 0.05):
                self.history.append((received, dict(self.latest)))
                self.last_history_stamp = received

    def snapshot(self):
        with self._lock:
            now = time.monotonic()
            topics = {}
            for topic, stat in self.stats.items():
                stamps = [stamp for stamp in stat["stamps"] if now - stamp <= 10.0]
                elapsed = max(0.001, now - self.started_monotonic)
                window = min(10.0, elapsed)
                topics[topic] = {
                    "type": stat["type"], "count": stat["count"],
                    "hz": len(stamps) / window if len(stamps) > 1 else 0.0,
                    "received_monotonic_s": stat["last_received"],
                    "age_s": now - stat["last_received"] if stat["last_received"] is not None else None,
                }
            return {"topics": topics, "latest": dict(self.latest), "history": list(self.history)}

    def reset_history(self):
        with self._lock:
            self.history.clear()
            self.last_history_stamp = None

    def start_recording(self, output_root, config, topics):
        if self.recorder is not None:
            raise RecorderError("已有一个采集任务")
        published = self.discover_topics()
        missing = [topic for topic in CORE_TOPICS
                   if topic not in published
                   or self.roslib_message.get_message_class(published[topic]) is None]
        if missing:
            raise RecorderError("必需话题必须已发布且可识别消息类型；缺失：" + "、".join(missing))
        topic_types = {topic: published.get(topic) for topic in topics}
        archive = RunArchive(output_root, config, topics, topic_types)
        archive.create()
        recorder = RosRunRecorder(self, archive)
        try:
            recorder.start()
        except Exception:
            self.recorder = None
            raise
        self.recorder = recorder
        self.reset_history()
        return recorder

    def other_control_publishers(self):
        if self.rospy is None:
            raise RecorderError("尚未连接 ROS")
        try:
            master = self.rosgraph.Master(self.rospy.get_name())
            publishers = master.getSystemState()[0]
            own_node = self.rospy.get_name()
            return sorted({node for topic, nodes in publishers if topic == CONTROL_TOPIC
                           for node in nodes if node != own_node})
        except Exception as exc:
            raise RecorderError("无法核对 /control/control_cmd 的现有发布节点：" + str(exc))

    def _control_subscribers(self):
        if self.rospy is None:
            raise RecorderError("尚未连接 ROS")
        try:
            master = self.rosgraph.Master(self.rospy.get_name())
            publishers, subscribers, _ = master.getSystemState()
            nodes = {node for topic, names in subscribers if topic == CONTROL_TOPIC
                     for node in names}
            # The same bridge can run as a passive monitor or as our simulator.
            feedback_sources = {node for topic, names in publishers if topic == CORE_TOPICS[1]
                                for node in names}
            observers = {self.rospy.get_name()}
            for node in nodes:
                name = node.rsplit("/", 1)[-1]
                if (name.startswith(("rostopic_", "sea_trial_record_", "sea_trial_data_ui_"))
                        or name == "data_collection_node"
                        or (name.startswith("sea_trial_animation_bridge_")
                            and node not in feedback_sources)):
                    observers.add(node)
            return nodes, nodes - observers
        except Exception as exc:
            raise RecorderError("无法核对 /control/control_cmd 的现有订阅节点：" + str(exc))

    def control_subscriber_count(self):
        return len(self._control_subscribers()[0])

    def control_diagnostics(self):
        """Read-only. Do not advertise a publisher or change subscriptions."""
        nodes, candidates = self._control_subscribers()
        command = self.command_publisher
        publisher = command.publisher if command else None
        lines = [CONTROL_TOPIC, "已登记订阅  " + _node_list(nodes),
                 "待核对的接收节点  " + _node_list(candidates),
                 "指定接收节点  " + (self.control_receiver or "未指定")]
        if self.control_receiver and self.control_receiver not in nodes:
            lines.append("指定节点未登记，请核对节点全名和接收程序。")
        elif self.control_receiver and self.control_receiver not in candidates:
            lines.append("请勿选择回读、录包或监视节点。")
        elif not candidates:
            lines.append("未发现独立控制接收节点。")
        if publisher is None:
            lines.append("本界面未建立发布端，当前只能核对登记信息。")
        else:
            connected = {n for n in nodes if publisher.impl.has_connection(n)}
            lines.extend(["本机已连接  " + _node_list(connected),
                          "登记但未连接  " + _node_list(nodes - connected)])
        lines.append("请按船端配置核实接收节点。连接状态不能证明推进器已执行命令。")
        return "\n".join(lines)

    def _wait_for_control(self, publisher, failure_message):
        """Check TCPROS caller IDs. An unrelated connection cannot replace a missing peer."""
        receiver = self.control_receiver
        bag = self.recorder.control_bag_node if self.recorder else None
        nodes, candidates = self._control_subscribers()
        if receiver and not receiver.startswith("/"):
            raise RecorderError("控制接收节点请填写以 / 开头的完整节点名")
        # Allow more startup time in the recording worker, not in Tk callbacks.
        timeout = 5.0 if bag and threading.current_thread() is not threading.main_thread() else 2.0
        start = time.monotonic()
        next_refresh = start + 0.5
        while True:
            if receiver and receiver in nodes and receiver not in candidates:
                raise RecorderError("指定节点是回读、录包或监视节点，不能用于控制接收校验  " + receiver)
            required = {receiver} if receiver else candidates
            connected = {node for node in nodes if publisher.impl.has_connection(node)}
            bag_ready = not bag or publisher.impl.has_connection(bag)
            if required and required <= connected and bag_ready:
                return
            now = time.monotonic()
            if now >= start + timeout:
                break
            # A late receiver may register after advertising the topic. Never
            # drop a previously required receiver just because it disappears.
            if now >= next_refresh and (not required or required - nodes):
                nodes, registered = self._control_subscribers()
                candidates |= registered
                next_refresh = now + 0.5
            time.sleep(0.05)
        missing = required - connected
        lines = ["等待控制话题订阅者连接超时，" + failure_message,
                 "%s  ·  %.0f 秒" % (CONTROL_TOPIC, timeout),
                 "已登记  " + _node_list(nodes), "已连接  " + _node_list(connected)]
        if not required:
            lines.append("未发现独立控制接收节点，请核对船端程序和话题名。")
        elif missing:
            lines.append("缺少必要连接  " + _node_list(missing))
            if missing - nodes:
                lines.append("未登记  " + _node_list(missing - nodes))
            if missing & nodes:
                lines.append("已登记但未连接，请核对节点可达性和 ControlCmd 消息版本。")
        if bag:
            lines.append("本次 rosbag  %s  %s" % (bag, "已连接" if bag_ready else "未连接"))
        raise RecorderError("\n".join(lines))

    def _require_no_emergency(self):
        if self.emergency_controller and self.emergency_controller.active:
            raise RecorderError("主动急停序列进行中，请先停止并发送零指令")

    def _require_no_sequence(self):
        if self.sequence_controller and self.sequence_controller.active:
            raise RecorderError("航次序列执行中，请先停止序列并发送零指令")

    def _stop_sequence(self, reason):
        controller = self.sequence_controller
        if controller and controller.active:
            try:
                controller.cancel(reason)
            except Exception as exc:
                raise RecorderError(str(exc))
        if self.sequence_controller is controller:
            self.sequence_controller = None

    def start_command(self, command, on_error=None, wait_for_subscribers=False):
        self._require_no_emergency()
        self._require_no_sequence()
        if self.rospy is None:
            raise RecorderError("尚未连接 ROS")
        if self.command_publisher and self.command_publisher.active:
            raise RecorderError("手动控制已经启用")
        others = self.other_control_publishers()
        if others:
            raise RecorderError(
                "检测到其他节点正在发布 /control/control_cmd：%s。为避免多源争抢，已拒绝启动；"
                "请先按现场规程停止其他控制源并确认接管。" % "、".join(others))
        message_class = self.roslib_message.get_message_class("elane_msgs/ControlCmd")
        if message_class is None:
            raise RecorderError("未找到 elane_msgs/ControlCmd，请 source ship_control 工作空间")
        if self.command_publisher is None:
            self.command_publisher = CommandPublisher(
                self.rospy, message_class, subscriber_check=self._wait_for_control)
        self.command_publisher.on_error = on_error
        try:
            self.command_publisher.start(
                command, wait_for_subscribers=wait_for_subscribers or bool(self.control_receiver))
        except Exception as exc:
            if self.command_publisher.publisher is None:
                self.command_publisher = None
            raise RecorderError(str(exc))

    def send_command_once(self, command):
        self._require_no_emergency()
        self._require_no_sequence()
        if self.rospy is None:
            raise RecorderError("尚未连接 ROS")
        if self.command_publisher and self.command_publisher.active:
            raise RecorderError("连续输出中不能发送单帧命令")
        others = self.other_control_publishers()
        if others:
            raise RecorderError(
                "检测到其他节点正在发布 /control/control_cmd：%s。为避免多源争抢，已拒绝发送；"
                "请先按现场规程停止其他控制源并确认接管。" % "、".join(others))
        message_class = self.roslib_message.get_message_class("elane_msgs/ControlCmd")
        if message_class is None:
            raise RecorderError("未找到 elane_msgs/ControlCmd，请 source ship_control 工作空间")
        if self.command_publisher is None:
            self.command_publisher = CommandPublisher(
                self.rospy, message_class, subscriber_check=self._wait_for_control)
        try:
            self.command_publisher.publish_once(command)
        except Exception as exc:
            if self.command_publisher.publisher is None:
                self.command_publisher = None
            raise RecorderError(str(exc))

    def update_command(self, command):
        self._require_no_emergency()
        self._require_no_sequence()
        if not self.command_publisher or not self.command_publisher.active:
            raise RecorderError("手动输出未启用")
        try:
            self.command_publisher.update(command)
        except Exception as exc:
            raise RecorderError(str(exc))

    def start_emergency(self, command, on_error, on_event):
        self._require_no_emergency()
        if self.rospy is None:
            raise RecorderError("尚未连接 ROS")
        others = self.other_control_publishers()
        if others:
            raise RecorderError(
                "检测到其他节点正在发布 /control/control_cmd：%s。为避免多源争抢，已拒绝急停；"
                "请先按现场规程停止其他控制源并确认接管。" % "、".join(others))
        started = False
        try:
            self._stop_sequence("主动急停接管航次序列")
            if self.command_publisher and self.command_publisher.active:
                # The sequence may have ramped or changed stage during confirmation.
                current = self.command_publisher.command
                command = emergency_command(0, current["port_angle"], current["starboard_angle"])
                self.command_publisher.on_error = on_error
                self.command_publisher.update(command)
            else:
                self.start_command(
                    command, on_error=on_error, wait_for_subscribers=self.recorder is not None)
            started = True
            controller = EmergencyStopController(self.command_publisher, self.snapshot, on_event)
            self.emergency_controller = controller
            controller.start()
            return command
        except Exception as exc:
            self.emergency_controller = None
            if started and self.command_publisher:
                self.command_publisher.stop()
            raise RecorderError(str(exc))

    def _stop_emergency(self):
        if self.emergency_controller:
            try:
                self.emergency_controller.stop()
            except Exception as exc:
                raise RecorderError(str(exc))
            self.emergency_controller = None

    def stop_command(self):
        self._stop_sequence("人工停止航次序列并发送零指令")
        self._stop_emergency()
        if self.command_publisher:
            try:
                self.command_publisher.stop()
            except Exception as exc:
                raise RecorderError(str(exc))

    def close(self):
        self._stop_sequence("关闭采集程序并取消航次序列")
        self._stop_emergency()
        if self.command_publisher:
            self.command_publisher.close()
        for subscriber in self.subscribers:
            subscriber.unregister()
        self.subscribers = []


class RosRunRecorder:
    def __init__(self, backend, archive):
        self.backend = backend
        self.archive = archive
        self.process = None
        self.log_stream = None
        self.stopping = False
        self.control_bag_node = None

    @property
    def folder(self):
        return self.archive.folder

    def _publish(self, publisher, payload):
        publisher.publish(self.backend.string_message(
            data=json.dumps(payload, ensure_ascii=False, allow_nan=False)))

    def _metadata_payload(self):
        return {
            "schema_version": 1,
            "kind": "run_metadata",
            "published_host_time_ns": host_time_ns(),
            "published_utc": utc_now(),
            "published_ros_time_ns": self.backend.rospy.Time.now().to_nsec(),
            "run": self.archive.manifest["run"],
            "topics": self.archive.manifest["topics"],
            "source_document": self.archive.manifest["source_document"],
            "training_readiness": "not_assessed",
        }

    def _event(self, event_type, note="", coverage_status=None):
        if self.archive.manifest["status"] not in ("recording", "stopping"):
            raise RecorderError("采集未运行，不能写入事件")
        event = self.archive.append_event(event_type, note, coverage_status)
        event["ros_time_ns"] = self.backend.rospy.Time.now().to_nsec()
        self._publish(self.backend.event_publisher, event)
        return event

    def start(self):
        topics = self.archive.manifest["topics"] + [EVENT_TOPIC, METADATA_TOPIC]
        node = "sea_trial_record_" + secrets.token_hex(8)
        namespace = self.backend.rospy.get_namespace()
        if CONTROL_TOPIC in topics:
            self.control_bag_node = namespace + node
        log_path = self.folder / "rosbag_record.log"
        self.log_stream = log_path.open("x", encoding="utf-8")
        command = [
            "rosbag", "record", "--lz4", "--split", "--size=4096", "--repeat-latched",
            "--output-prefix=" + str(self.folder / "raw"),
        ] + topics + ["__name:=" + node, "__ns:=" + namespace]
        try:
            # Noetic stores TCPROS subscriber caller IDs on Publisher.impl.
            # The bridge and other monitors also subscribe, so connection
            # counts cannot tell us when rosbag can receive run_start.
            publishers = (self.backend.event_publisher, self.backend.metadata_publisher)
            self.process = subprocess.Popen(
                command, cwd=str(self.folder), stdout=self.log_stream,
                stderr=subprocess.STDOUT, start_new_session=True)
            self._publish(self.backend.metadata_publisher, self._metadata_payload())
            deadline = time.monotonic() + 15.0
            while time.monotonic() < deadline:
                if self.process.poll() is not None:
                    raise RecorderError("rosbag 启动失败，详见 " + str(log_path))
                active = list(self.folder.glob("raw_*.bag.active"))
                if active and all(pub.impl.has_connection(namespace + node) for pub in publishers):
                    break
                time.sleep(0.05)
            else:
                raise RecorderError("等待 rosbag 就绪超时；原始目录已保留，请检查日志")
            self.archive.set_recording(self.backend.rospy.Time.now().to_nsec())
            self._event("run_start", "必需话题已发布；实际消息计数须由收尾审计确认")
            self._publish(self.backend.metadata_publisher, self._metadata_payload())
        except Exception as exc:
            self._abort_start()
            self.archive.fail(str(exc))
            raise

    def _abort_start(self):
        if self.process and self.process.poll() is None:
            try:
                os.killpg(self.process.pid, signal.SIGINT)
                self.process.wait(timeout=15)
            except (ProcessLookupError, subprocess.TimeoutExpired):
                pass
        if self.log_stream and not self.log_stream.closed:
            self.log_stream.close()

    def mark(self, event_type, note=""):
        if self.stopping:
            raise RecorderError("正在收尾，不能追加事件")
        if self.process.poll() is not None:
            raise RecorderError("rosbag 已意外退出，请按异常试验停止并检查日志")
        return self._event(event_type, note)

    def new_segment(self, plan_cell_id):
        if self.stopping:
            raise RecorderError("正在收尾，不能新建子段")
        previous = self.archive.manifest["segments"][-1]["segment_id"]
        self._event("segment_end", "结束 " + previous)
        segment_id = self.archive.new_segment(
            plan_cell_id, self.backend.rospy.Time.now().to_nsec())
        self._event("segment_start", "开始 " + segment_id + " / " + plan_cell_id)
        self._publish(self.backend.metadata_publisher, self._metadata_payload())
        return segment_id

    def start_linked_command(self, command, on_error, summary):
        note = "录后自动输出 · " + summary
        started = False
        try:
            self.backend.start_command(
                command, on_error=on_error, wait_for_subscribers=True)
            started = True
            self.mark("manual_control_enable", note)
        except Exception as exc:
            reason = "录后自动输出启动失败：" + str(exc)
            cleanup_errors = []
            if started:
                try:
                    self.backend.stop_command()
                except Exception as cleanup_exc:
                    cleanup_errors.append("控制停止异常：" + str(cleanup_exc))
            try:
                self.mark("manual_control_error", reason)
            except Exception as cleanup_exc:
                cleanup_errors.append("异常事件写入失败：" + str(cleanup_exc))
            try:
                self.stop("interrupted", reason)
            except Exception as cleanup_exc:
                cleanup_errors.append("采集中断收尾失败：" + str(cleanup_exc))
            finalized = self.archive.manifest.get("status") in ("closed", "recorder_error")
            outcome = "本次 run 已按中断收尾" if finalized else "本次 run 仍需结束并保存"
            if cleanup_errors:
                outcome += "；" + "；".join(cleanup_errors)
            raise RecorderError(reason + "；" + outcome) from exc
        return note

    def start_trial_sequence(self, sequence, on_error, on_event,
                             on_stopped=None, on_stop_error=None):
        note = "航次序列 · " + sequence_summary(sequence)
        started = False
        controller = None
        self.archive.manifest["trial_sequence"] = {
            "action_id": sequence.action_id,
            "sequence_version": sequence.sequence_version,
            "parameter_card_version": sequence.parameter_card_version,
            "transition_mode": sequence.transition_mode,
            "motion_feedback_used_for_transition": sequence.transition_mode == "motion_feedback",
        }
        try:
            # Start a trimmed first leg from zero so the controller also
            # observes the configured slew rates on its way to that target.
            initial = ZERO_COMMAND if "nominal_command" in sequence.stage else sequence.command
            self.backend.start_command(
                initial, on_error=on_error, wait_for_subscribers=True)
            started = True
            self.mark("trial_sequence_start", note)
            def handle_event(kind, event_note):
                self.mark("trial_sequence_" + kind, event_note)
                on_event(kind, event_note)
                if kind in ("complete", "abort"):
                    coverage = "not_assessed" if kind == "complete" else "interrupted"
                    try:
                        manifest = self.stop(coverage, event_note)
                    except Exception as stop_exc:
                        if on_stop_error:
                            on_stop_error(str(stop_exc))
                    else:
                        if on_stopped:
                            on_stopped(manifest)
            controller = TrialSequenceController(
                self.backend.command_publisher, sequence, self.backend.snapshot, handle_event,
                field_safety=getattr(self.backend, "field_safety", None))
            self.backend.sequence_controller = controller
            controller.start()
        except Exception as exc:
            reason = "航次序列启动失败：" + str(exc)
            cleanup_errors = []
            if controller:
                try:
                    controller.cancel("启动失败")
                except Exception as cleanup_exc:
                    cleanup_errors.append("序列停止异常：" + str(cleanup_exc))
            self.backend.sequence_controller = None
            if started:
                try:
                    self.backend.stop_command()
                except Exception as cleanup_exc:
                    cleanup_errors.append("控制停止异常：" + str(cleanup_exc))
            try:
                self.mark("trial_sequence_error", reason)
            except Exception as cleanup_exc:
                cleanup_errors.append("异常事件写入失败：" + str(cleanup_exc))
            try:
                self.stop("interrupted", reason)
            except Exception as cleanup_exc:
                cleanup_errors.append("采集中断收尾失败：" + str(cleanup_exc))
            finalized = self.archive.manifest.get("status") in ("closed", "recorder_error")
            outcome = "本次 run 已按中断收尾" if finalized else "本次 run 仍需结束并保存"
            if cleanup_errors:
                outcome += "；" + "；".join(cleanup_errors)
            raise RecorderError(reason + "；" + outcome) from exc
        return note

    def stop(self, coverage_status, note=""):
        if self.stopping:
            raise RecorderError("正在收尾，请等待 rosbag 关闭")
        self.stopping = True
        self.archive.manifest["status"] = "stopping"
        try:
            self._event("run_end", note, coverage_status)
        except RecorderError:
            pass
        time.sleep(0.25)
        if self.process.poll() is None:
            os.killpg(self.process.pid, signal.SIGINT)
        deadline = time.monotonic() + 30
        try:
            exit_code = self.process.wait(timeout=30)
            # On Noetic the rosbag CLI can exit before its recorder child
            # finishes indexing and renaming the last split. Hash only final files.
            while exit_code == 0 and any(self.folder.glob("raw_*.bag.active")):
                if time.monotonic() >= deadline:
                    raise subprocess.TimeoutExpired("rosbag record", 30)
                time.sleep(0.05)
        except subprocess.TimeoutExpired:
            self.stopping = False
            self.archive.manifest["status"] = "recording"
            raise RecorderError("rosbag 未在 30 秒内完成收尾；未强制杀进程，请检查磁盘后可再次停止")
        finally:
            if self.log_stream and not self.log_stream.closed:
                self.log_stream.close()
        manifest = self.archive.finish(
            coverage_status, self.backend.rospy.Time.now().to_nsec(), exit_code, note)
        self.backend.recorder = None
        return manifest
