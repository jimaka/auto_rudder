"""Dual-azimuth ControlCmd validation and continuous publishing."""
import math
import threading
import time


CONTROL_TOPIC = "/control/control_cmd"
COMMAND_KEYS = (
    "port_throttle", "port_angle", "starboard_throttle", "starboard_angle",
)
ZERO_COMMAND = {key: 0 for key in COMMAND_KEYS}


def normalize_command(values, throttle_limit=100, angle_limit=180):
    try:
        throttle_limit = int(throttle_limit)
        angle_limit = int(angle_limit)
    except (TypeError, ValueError):
        raise ValueError("控制限幅必须为整数")
    if not 0 <= throttle_limit <= 100:
        raise ValueError("油门限幅须在 0—100% 之间")
    if not 0 <= angle_limit <= 180:
        raise ValueError("方位角限幅须在 0—180° 之间")
    result = {}
    for key in COMMAND_KEYS:
        try:
            number = float(values.get(key, 0))
        except (TypeError, ValueError):
            raise ValueError("控制值必须为数值：" + key)
        if not math.isfinite(number) or not number.is_integer():
            raise ValueError("ControlCmd 为 int32，控制值必须为有限整数：" + key)
        if key.endswith("throttle"):
            if not 0 <= number <= throttle_limit:
                raise ValueError("油门须在 0—%d%% 内：%s=%g" % (throttle_limit, key, number))
        elif abs(number) > angle_limit:
            raise ValueError("方位角须在 ±%d° 内：%s=%g" % (angle_limit, key, number))
        result[key] = int(number)
    return result


def apply_link(values, linked):
    command = dict(values)
    if linked:
        command["starboard_throttle"] = command.get("port_throttle", 0)
        command["starboard_angle"] = command.get("port_angle", 0)
    return command


class CommandPublisher:
    def __init__(self, rospy, message_class, on_error=None, rate_hz=10.0, subscriber_check=None):
        self.rospy = rospy
        self.message_class = message_class
        self.on_error = on_error
        self.subscriber_check = subscriber_check
        self.period = 1.0 / rate_hz
        self.publisher = None
        self.command = dict(ZERO_COMMAND)
        self.sequence = 0
        self._lock = threading.Lock()
        self._stop_event = threading.Event()
        self._thread = None
        self._active = False

    @property
    def active(self):
        return self._active and self._thread is not None and self._thread.is_alive()

    def _ensure_publisher(self):
        if self.publisher is None:
            self.publisher = self.rospy.Publisher(CONTROL_TOPIC, self.message_class, queue_size=10)

    def start(self, command, wait_for_subscribers=False):
        if self.active:
            raise RuntimeError("手动控制已经启用")
        command = normalize_command(command)
        self._prepare("连续输出未启动" if wait_for_subscribers else None)
        self.command = command
        self._stop_event.clear()
        self._active = True
        self._thread = threading.Thread(target=self._run, name="control_cmd_publisher", daemon=True)
        self._thread.start()

    def _prepare(self, failure_message):
        created = self.publisher is None
        self._ensure_publisher()
        if not failure_message:
            return
        try:
            if self.subscriber_check:
                self.subscriber_check(self.publisher, failure_message)
            elif hasattr(self.publisher, "get_num_connections"):
                deadline = time.monotonic() + 2.0
                while not self.publisher.get_num_connections():
                    if time.monotonic() >= deadline:
                        raise RuntimeError("等待控制话题订阅者连接超时，" + failure_message)
                    time.sleep(0.01)
        except Exception:
            # Never emit stop frames on close for an attempt that sent nothing.
            # Keep an earlier successful publisher available for normal stopping.
            if created:
                publisher, self.publisher = self.publisher, None
                publisher.unregister()
            raise

    def publish_once(self, command):
        if self.active:
            raise RuntimeError("连续输出中不能发送单帧命令")
        command = normalize_command(command)
        self._prepare("单帧命令未发送")
        self._publish(command)

    def update(self, command):
        with self._lock:
            self.command = normalize_command(command)

    def _message(self, command):
        message = self.message_class()
        message.header.stamp = self.rospy.Time.now()
        message.header.seq = self.sequence
        message.header.frame_id = "RotateThruster"
        self.sequence += 1
        message.port_thruster_throttle = command["port_throttle"]
        message.port_thruster_angle = command["port_angle"]
        message.starboard_thruster_throttle = command["starboard_throttle"]
        message.starboard_thruster_angle = command["starboard_angle"]
        message.bow_thruster_throttle = 0
        message.port_rudder_angle = 0
        message.starboard_rudder_angle = 0
        return message

    def _publish(self, command):
        self._ensure_publisher()
        self.publisher.publish(self._message(command))

    def _run(self):
        try:
            while not self._stop_event.is_set():
                with self._lock:
                    command = dict(self.command)
                self._publish(command)
                self._stop_event.wait(self.period)
        except Exception as exc:
            self._active = False
            if self.on_error:
                self.on_error("控制命令发布异常：" + str(exc))

    def stop(self, zero_repeats=5):
        was_initialized = self.publisher is not None
        self._stop_event.set()
        self._active = False
        thread = self._thread
        if thread and thread.is_alive() and thread is not threading.current_thread():
            thread.join(timeout=2.0)
            if thread.is_alive():
                raise RuntimeError("控制发布线程未能停止；未假装已归零")
        if was_initialized:
            for _ in range(zero_repeats):
                self._publish(ZERO_COMMAND)
                time.sleep(self.period)
        self._thread = None

    def close(self):
        self.stop()
        if self.publisher is not None:
            self.publisher.unregister()
            self.publisher = None
