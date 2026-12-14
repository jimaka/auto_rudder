"""Background active-stop sequence for dual azimuth thrusters."""
import threading
import time


FEEDBACK_TOPIC = "/system/chassis_feedback"


def emergency_command(throttle, port_angle, starboard_angle=None):
    if starboard_angle is None:
        starboard_angle = port_angle
    return {
        "port_throttle": throttle,
        "port_angle": port_angle,
        "starboard_throttle": throttle,
        "starboard_angle": starboard_angle,
    }


class EmergencyStopSequence:
    def __init__(self, initial_sequence, zero_frames=5, rotate_timeout=10.0,
                 max_feedback_age=0.5):
        self.initial_sequence = initial_sequence
        self.zero_frames = zero_frames
        self.rotate_timeout = rotate_timeout
        self.max_feedback_age = max_feedback_age
        self.stage = "zero_throttle"
        self.rotate_deadline = None

    def _abort(self, reason):
        self.stage = "aborted"
        return "aborted", emergency_command(0, 180), reason

    def advance(self, sequence, port_angle, starboard_angle, feedback_age, now):
        if self.stage == "zero_throttle":
            if sequence < self.initial_sequence + self.zero_frames:
                return None
            self.stage = "rotate"
            self.rotate_deadline = now + self.rotate_timeout
            return "rotate", emergency_command(0, 180), "已连续发送零油门，双机转向 +180°"
        if self.stage == "rotate":
            if feedback_age is not None and feedback_age > self.max_feedback_age:
                return self._abort("舵角反馈超龄，保持 0% / +180°")
            angles_ready = port_angle is not None and starboard_angle is not None \
                and abs(port_angle) > 150 and abs(starboard_angle) > 150
            if feedback_age is not None and feedback_age <= self.max_feedback_age and angles_ready:
                self.stage = "thrust"
                return "thrust", emergency_command(70, 180), (
                    "左右实际舵角 %.1f° / %.1f°，双机油门推进至 70%%" % (
                        port_angle, starboard_angle))
            if now >= self.rotate_deadline:
                return self._abort("等待双机 |舵角| > 150° 超时，保持 0% / +180°")
            return None
        if self.stage == "thrust":
            if feedback_age is None or feedback_age > self.max_feedback_age:
                return self._abort("70% 主动制动期间反馈中断，保持 0% / +180°")
        return None


class EmergencyStopController:
    def __init__(self, publisher, snapshot, on_event, poll_period=0.02, **sequence_options):
        self.publisher = publisher
        self.snapshot = snapshot
        self.on_event = on_event
        self.poll_period = poll_period
        self.sequence = EmergencyStopSequence(publisher.sequence, **sequence_options)
        self._stop_event = threading.Event()
        self._thread = None

    @property
    def active(self):
        return self._thread is not None and self._thread.is_alive()

    def start(self):
        if self.active:
            raise RuntimeError("主动急停序列已经启用")
        self._stop_event.clear()
        self._thread = threading.Thread(target=self._run, name="active_emergency_stop", daemon=True)
        self._thread.start()

    def _run(self):
        try:
            while not self._stop_event.is_set():
                if not self.publisher.active:
                    raise RuntimeError("控制发布线程已停止")
                snapshot = self.snapshot()
                latest = snapshot.get("latest", {})
                feedback = snapshot.get("topics", {}).get(FEEDBACK_TOPIC, {})
                transition = self.sequence.advance(
                    self.publisher.sequence,
                    latest.get("port_thruster_angle"),
                    latest.get("starboard_thruster_angle"),
                    feedback.get("age_s"),
                    time.monotonic())
                if transition is not None:
                    kind, command, note = transition
                    self.publisher.update(command)
                    self.on_event(kind, note)
                    if kind == "aborted":
                        return
                self._stop_event.wait(self.poll_period)
        except Exception as exc:
            note = "主动急停序列异常：" + str(exc)
            try:
                if self.publisher.active:
                    self.publisher.update(emergency_command(0, 180))
            except Exception as cleanup_exc:
                note += "；回零失败：" + str(cleanup_exc)
            self.on_event("error", note)

    def stop(self):
        self._stop_event.set()
        thread = self._thread
        if thread and thread.is_alive() and thread is not threading.current_thread():
            thread.join(timeout=2.0)
            if thread.is_alive():
                raise RuntimeError("主动急停状态机未能停止")
        self._thread = None
