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
from command_control import CONTROL_TOPIC, CommandPublisher
from emergency_stop import EmergencyStopController
from trial_plan import CORE_TOPICS, EVENT_TOPIC, METADATA_TOPIC
from trial_sequence import TrialSequenceController, sequence_summary


class RecorderError(RuntimeError):
    pass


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
        self.emergency_controller = None
        self.sequence_controller = None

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
            stat["header_time_ns"] = values.get("header_time_ns")
            if topic == CORE_TOPICS[0]:
                self.latest.update({key: value for key, value in values.items() if key != "header_time_ns"})
                if self.last_history_stamp is None or received - self.last_history_stamp >= 0.05:
                    self.history.append((received, dict(self.latest)))
                    self.last_history_stamp = received
            elif topic == CORE_TOPICS[1]:
                self.latest.update({key: value for key, value in values.items() if key != "header_time_ns"})
            elif topic == CONTROL_TOPIC:
                self.latest.update({"cmd_" + key: value for key, value in values.items()
                                    if key != "header_time_ns"})

    def snapshot(self):
        now = time.monotonic()
        with self._lock:
            topics = {}
            for topic, stat in self.stats.items():
                stamps = [stamp for stamp in stat["stamps"] if now - stamp <= 10.0]
                elapsed = max(0.001, now - self.started_monotonic)
                window = min(10.0, elapsed)
                topics[topic] = {
                    "type": stat["type"], "count": stat["count"],
                    "hz": len(stamps) / window if len(stamps) > 1 else 0.0,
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

    def control_subscriber_count(self):
        if self.rospy is None:
            raise RecorderError("尚未连接 ROS")
        try:
            master = self.rosgraph.Master(self.rospy.get_name())
            subscribers = master.getSystemState()[1]
            return len({node for topic, nodes in subscribers if topic == CONTROL_TOPIC
                        for node in nodes})
        except Exception as exc:
            raise RecorderError("无法核对 /control/control_cmd 的现有订阅节点：" + str(exc))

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
            self.command_publisher = CommandPublisher(self.rospy, message_class, on_error=on_error)
        self.command_publisher.on_error = on_error
        required_subscribers = max(1, self.control_subscriber_count()) if wait_for_subscribers else 1
        try:
            self.command_publisher.start(
                command, wait_for_subscribers=wait_for_subscribers,
                required_subscribers=required_subscribers)
        except Exception as exc:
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
            self.command_publisher = CommandPublisher(self.rospy, message_class)
        try:
            self.command_publisher.publish_once(command)
        except Exception as exc:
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
                self.command_publisher.on_error = on_error
                self.command_publisher.update(command)
            else:
                self.start_command(
                    command, on_error=on_error, wait_for_subscribers=self.recorder is not None)
            started = True
            controller = EmergencyStopController(self.command_publisher, self.snapshot, on_event)
            self.emergency_controller = controller
            controller.start()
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
        try:
            self.backend.start_command(
                sequence.command, on_error=on_error, wait_for_subscribers=True)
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
                self.backend.command_publisher, sequence, self.backend.snapshot, handle_event)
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
