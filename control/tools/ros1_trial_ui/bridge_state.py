"""Thread-safe ROS callbacks and state frames for the read-only animation."""
from collections import deque
import json
import math
import secrets
from threading import Lock
import time

from command_control import COMMAND_KEYS, normalize_command
from ros_backend import extract_telemetry
from trial_sequence import SUPPORTED_SEQUENCE_ACTIONS, build_trial_sequence


HZ = 20
MAX_AGE = 0.5
POSE_KEYS = ("x_m", "y_m", "yaw_rad", "u_mps", "v_mps", "r_radps")
DRIVE_KEYS = tuple(key.replace("_", "_thruster_", 1) for key in COMMAND_KEYS)
RPM_KEYS = ("port_thruster_rpm", "starboard_thruster_rpm")
ZERO = (0, 0, 0, 0)


def fill_feedback(pose, feedback, stamp, seq, vessel, target):
    """Populate the project's two elane_msgs using the same pose and timestamp."""
    for message in (pose, feedback):
        message.header.seq = seq
        message.header.stamp = stamp
    pose.header.frame_id = "enu"
    pose.position.x, pose.position.y = vessel.x, vessel.y
    pose.rpy.yaw = vessel.yaw
    pose.orientation.z = math.sin(vessel.yaw / 2)
    pose.orientation.w = math.cos(vessel.yaw / 2)
    pose.velocity.x, pose.velocity.y = vessel.u, vessel.v
    pose.angular_velocity.z = vessel.r
    c, s = math.cos(vessel.yaw), math.sin(vessel.yaw)
    pose.velocity_enu.x = vessel.u * c - vessel.v * s
    pose.velocity_enu.y = vessel.u * s + vessel.v * c
    feedback.thruster_system_type = 3
    feedback.driving_mode = 5
    for key, actual, requested in zip(DRIVE_KEYS, vessel.feedback, target):
        setattr(feedback, key, actual)
        setattr(feedback, key + "_request", requested)
    for key, throttle in zip(RPM_KEYS, vessel.feedback[::2]):
        setattr(feedback, key, int(round(throttle * 20)))


class BridgeState:
    def __init__(self, mode, master_uri, config, clock=time.monotonic):
        self.mode = mode
        self.master_uri = master_uri
        self.session = secrets.token_hex(8)
        self.clock = clock
        self.started = clock()
        self.lock = Lock()
        self.counts = dict(pose=0, feedback=0, command=0)
        self.stamps = {}
        self.command = None
        self.pose = (0.0,) * 6
        self.feedback = ZERO
        self.rpm = (0, 0)
        self.first_stage = {key: build_trial_sequence(key, config).stage["name"]
                            for key in SUPPORTED_SEQUENCE_ACTIONS}
        self.run_id = self.action_id = self.segment_id = self.stage = self.event = ""
        self.recording = False
        self.event_id = 0
        self.marks = deque(maxlen=100)

    def _fresh(self, key, now):
        return key in self.stamps and now - self.stamps[key] <= MAX_AGE

    def target(self, now):
        with self.lock:
            return self.command if self._fresh("command", now) else ZERO

    def on_command(self, msg):
        # Reject missing fields instead of turning them into zero-valued actuators.
        with self.lock:
            self.counts["command"] += 1
            try:
                values = normalize_command(dict(zip(COMMAND_KEYS, (getattr(msg, key) for key in DRIVE_KEYS))))
            except (ValueError, AttributeError):
                self.stamps.pop("command", None)
                self.command = None
                return
            self.command = tuple(values[k] for k in COMMAND_KEYS)
            self.stamps["command"] = self.clock()

    def _receive(self, key, values, fields):
        self.counts[key] += 1
        if not all(k in values for k in fields):
            self.stamps.pop(key, None)
            return
        self.stamps[key] = self.clock()
        if key == "pose":
            self.pose = tuple(values[k] for k in POSE_KEYS)
        else:
            self.feedback = tuple(values[k] for k in DRIVE_KEYS)
            self.rpm = tuple(values[k] for k in RPM_KEYS)

    def on_pose(self, msg):
        with self.lock:
            self._receive("pose", extract_telemetry(msg), POSE_KEYS)

    def on_feedback(self, msg):
        with self.lock:
            self._receive("feedback", extract_telemetry(msg), DRIVE_KEYS + RPM_KEYS)

    def on_published(self, pose, feedback):
        # A frame in simulation always comes from the exact pair sent to ROS.
        with self.lock:
            self._receive("pose", extract_telemetry(pose), POSE_KEYS)
            self._receive("feedback", extract_telemetry(feedback), DRIVE_KEYS + RPM_KEYS)

    def on_metadata(self, msg):
        self._run_message(msg.data, metadata=True)

    def on_event(self, msg):
        self._run_message(msg.data, metadata=False)

    def _run_message(self, data, metadata):
        try:
            payload = json.loads(data)
            run = payload["run"] if metadata else payload
            run_id, action_id = run["run_id"], run["action_id"]
            segment = run.get("segment_id", "")
            event = "" if metadata else payload["event"]
            note = "" if metadata else payload.get("note", "")
        except (TypeError, ValueError, KeyError, AttributeError):
            return
        if not run_id or not all(isinstance(v, str) for v in (run_id, action_id, segment, event, note)):
            return
        with self.lock:
            if run_id != self.run_id or event == "run_start":
                if metadata and self.recording:
                    return
                self.recording = False
                self.stage = self.event = ""
                self.marks.clear()
            self.run_id, self.action_id, self.segment_id = run_id, action_id, segment
            # Metadata is latched and can be delivered again after run_end.
            if metadata:
                return
            self.event_id += 1
            self.event = event
            self.recording = event != "run_end"
            if event == "trial_sequence_start":
                self.stage = self.first_stage.get(action_id, "")
            elif event == "trial_sequence_stage_start":
                parts = note.split("·")
                self.stage = parts[1].strip() if len(parts) > 1 else ""
            elif event in ("run_start", "run_end", "trial_sequence_complete", "trial_sequence_abort",
                           "trial_sequence_cancel", "emergency_stop_start"):
                self.stage = ""
            elif event in ("initial_state_start", "command_change", "reverse_trigger",
                           "zero_cross_water", "zero_cross_ground", "steady_state_start",
                           "recovery_start", "manual_intervention", "abnormal_stop", "custom"):
                now = self.clock()
                if self._fresh("pose", now):
                    self.marks.append(dict(x=self.pose[0], y=self.pose[1], tick=self._tick(now)))

    def _tick(self, now):
        return int((now - self.started) * HZ)

    def snapshot(self):
        with self.lock:
            now = self.clock()
            x, y, yaw, u, v, r = self.pose
            pose_valid = self._fresh("pose", now)
            feedback_valid = self._fresh("feedback", now)
            return dict(
                type="state", mode=self.mode, master_uri=self.master_uri, session=self.session,
                tick=self._tick(now), x=x, y=y, yaw=yaw, u=u, v=v, r=r, command=self.command,
                feedback=self.feedback, rpm=self.rpm, counts=dict(self.counts),
                pose_valid=pose_valid, feedback_valid=feedback_valid,
                valid=pose_valid and feedback_valid,
                command_stale=not self._fresh("command", now),
                run_id=self.run_id, action_id=self.action_id, segment_id=self.segment_id,
                stage=self.stage, event=self.event, recording=self.recording,
                event_id=self.event_id, marks=list(self.marks))

