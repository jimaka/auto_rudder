"""Parameterized trial-sequence plans and execution state."""
from collections import deque
import json
import math
from pathlib import Path
import threading
import time

from command_control import normalize_command
from sequence_catalog import build_extended_stages
from trial_plan import ACTIONS, CORE_TOPICS


SUPPORTED_SEQUENCE_ACTIONS = tuple(action for action in ACTIONS if action != "P00")


def default_sequence_config():
    return {
        "schema_version": 1,
        "sequence_version": "ALL66_DRAFT_V1",
        "parameter_card_version": "P00_V1",
        "low_throttle": 10,
        "mid_throttle": 35,
        "high_throttle": 60,
        "reverse_throttle": 10,
        "reverse_brake_throttle": 20,
        "small_angle": 10,
        "medium_angle": 30,
        "large_angle": 50,
        "response_time_constant_s": 30.0,
        "baseline_duration_s": 10.0,
        "init_window_s": 30.0,
        "steady_window_s": 60.0,
        "recover_window_s": 60.0,
        "initial_timeout_s": 60.0,
        "recovery_timeout_s": 300.0,
        "feedback_max_age_s": 0.5,
        "throttle_rate_pct_s": 5.0,
        "angle_rate_deg_s": 30.0,
        "duration_scale": 1.0,
        "timeout_floor_s": 0.0,
        "turn_rate_min_degps": 0.20,
        "turn_rate_range_degps": 0.50,
        "lateral_speed_min_mps": 0.05,
        "lateral_speed_range_mps": 0.05,
        "signed_speed_min_mps": 0.10,
        "left_r_sign": 1,
        "left_v_sign": 1,
        "throttle_tolerance": 2.0,
        "angle_tolerance_deg": 2.0,
        "speed_range_mps": 0.10,
        "v_abs_max_mps": 0.15,
        "r_abs_max_degps": 2.0,
        "rest_u_abs_max_mps": 0.20,
        "A01_stage_min_s": 120.0,
        "A01_stage_timeout_s": 240.0,
        "A02_stage_min_s": 180.0,
        "A02_stage_timeout_s": 300.0,
        "A03_stage_min_s": 120.0,
        "A03_stage_timeout_s": 240.0,
    }


def load_sequence_config(path=None):
    source = Path(path) if path else Path(__file__).with_name("sequence_params.json")
    try:
        values = json.loads(source.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError) as exc:
        raise ValueError("无法读取航次序列参数 %s：%s" % (source, exc))
    if values.get("schema_version") != 1:
        raise ValueError("航次序列参数 schema_version 必须为 1")
    for action_id in SUPPORTED_SEQUENCE_ACTIONS:
        build_trial_sequence(action_id, values)
    merged = default_sequence_config()
    merged.update(values)
    return merged


def sequence_summary(sequence):
    stages = " → ".join(stage["name"] for stage in sequence.stages)
    return "%s · %s · %s · %s" % (
        sequence.action_id, sequence.sequence_version,
        sequence.parameter_card_version, stages)


def _dual(throttle):
    return normalize_command({
        "port_throttle": throttle, "port_angle": 0,
        "starboard_throttle": throttle, "starboard_angle": 0,
    })


def _stage(name, command, kind, minimum, window, timeout):
    if minimum < 0 or window <= 0 or timeout <= 0 or timeout < minimum:
        raise ValueError("航次阶段时长无效：" + name)
    return {
        "name": name, "command": command, "kind": kind,
        "min_duration_s": float(minimum), "stable_window_s": float(window),
        "timeout_s": float(timeout),
    }


def build_trial_sequence(action_id, config):
    if action_id not in SUPPORTED_SEQUENCE_ACTIONS:
        raise ValueError("未知或未开放的航次动作：" + action_id)
    values = default_sequence_config()
    values.update(config)
    for key, value in values.items():
        if key.endswith(("_s", "_mps", "_degps")) or key in (
                "throttle_tolerance", "angle_tolerance_deg"):
            try:
                number = float(value)
            except (TypeError, ValueError):
                raise ValueError("航次参数必须为数值：" + key)
            if not math.isfinite(number) or number < 0:
                raise ValueError("航次参数必须为非负有限数值：" + key)
            values[key] = number
    if not str(values["parameter_card_version"]).strip():
        raise ValueError("航次序列必须绑定 parameter_card_version")
    if values["throttle_rate_pct_s"] <= 0 or values["angle_rate_deg_s"] <= 0:
        raise ValueError("油门和方位角变化率必须大于 0")
    if values["duration_scale"] <= 0:
        raise ValueError("duration_scale 必须大于 0")
    low = _dual(values["low_throttle"])
    mid = _dual(values["mid_throttle"])
    zero = _dual(0)
    response = values["response_time_constant_s"]
    init = values["init_window_s"]
    steady = values["steady_window_s"]
    recover = values["recover_window_s"]
    stage_minimum = values[action_id + "_stage_min_s"] if action_id in ("A01", "A02", "A03") else 0
    stage_timeout = values[action_id + "_stage_timeout_s"] if action_id in ("A01", "A02", "A03") else 0
    if action_id not in ("A01", "A02", "A03"):
        return TrialSequence(action_id, build_extended_stages(action_id, values), values)
    active_minimum = max(stage_minimum, 4 * response + steady)
    recovery = _stage("recover", zero, "rest", 0, recover, values["recovery_timeout_s"])
    if action_id == "A01":
        stages = [
            _stage("baseline", zero, "rest", max(values["baseline_duration_s"], init),
                   init, values["initial_timeout_s"]),
            _stage("low", low, "straight", active_minimum, steady, stage_timeout),
            recovery,
        ]
    elif action_id == "A02":
        stages = [
            _stage("baseline", zero, "rest", max(values["baseline_duration_s"], init),
                   init, values["initial_timeout_s"]),
            _stage("mid", mid, "straight", active_minimum, steady, stage_timeout),
            recovery,
        ]
    else:
        stages = [
            _stage("initial_low", low, "straight", max(stage_minimum, 4 * response + init),
                   init, stage_timeout),
            _stage("mid", mid, "straight", active_minimum, steady, stage_timeout),
            _stage("low_return", low, "straight", active_minimum, steady, stage_timeout),
            recovery,
        ]
    return TrialSequence(action_id, stages, values)


class TrialSequence:
    def __init__(self, action_id, stages, config):
        self.action_id = action_id
        self.stages = stages
        self.config = config
        self.parameter_card_version = str(config["parameter_card_version"])
        self.sequence_version = str(config["sequence_version"])
        self.stage_index = 0
        self.stage_started = None
        self.samples = deque()
        self.status = "idle"

    @property
    def stage(self):
        return self.stages[self.stage_index]

    @property
    def command(self):
        return dict(self.stage["command"])

    def start(self, now):
        if self.status != "idle":
            raise RuntimeError("航次序列已经启动")
        self.status = "running"
        self.stage_started = now
        self.samples.clear()

    def _abort(self, reason):
        self.status = "aborted"
        return "abort", _dual(0), self.action_id + " · " + reason

    def _fresh(self, snapshot):
        maximum = self.config["feedback_max_age_s"]
        for topic in CORE_TOPICS:
            age = snapshot.get("topics", {}).get(topic, {}).get("age_s")
            if age is None or not math.isfinite(age) or age > maximum:
                return False
        return True

    def _sample(self, snapshot):
        latest = snapshot.get("latest", {})
        keys = (
            "u_mps", "v_mps", "r_radps",
            "port_thruster_throttle", "starboard_thruster_throttle",
            "port_thruster_angle", "starboard_thruster_angle",
        )
        values = {}
        for key in keys:
            value = latest.get(key)
            if value is None or not math.isfinite(value):
                return None
            values[key] = float(value)
        return values

    def _within_stage(self, sample):
        command = self.stage["command"]
        for side in ("port", "starboard"):
            if abs(sample[side + "_thruster_throttle"] - command[side + "_throttle"]) \
                    > self.config["throttle_tolerance"]:
                return False
            if abs(sample[side + "_thruster_angle"] - command[side + "_angle"]) \
                    > self.config["angle_tolerance_deg"]:
                return False
        if self.stage["kind"] in ("rest", "straight"):
            if abs(sample["v_mps"]) > self.config["v_abs_max_mps"]:
                return False
            if abs(sample["r_radps"]) * 180.0 / math.pi > self.config["r_abs_max_degps"]:
                return False
        if self.stage["kind"] == "rest" \
                and abs(sample["u_mps"]) > self.config["rest_u_abs_max_mps"]:
            return False
        return True

    def _stable(self, now):
        window = self.stage["stable_window_s"]
        while len(self.samples) > 1 and self.samples[1][0] <= now - window:
            self.samples.popleft()
        if not self.samples or now - self.samples[0][0] < window - 1e-9:
            return False
        samples = [sample for stamp, sample in self.samples if stamp >= now - window]
        if not all(self._within_stage(sample) for sample in samples):
            return False
        if self.stage["kind"] == "rest":
            return True
        kind = self.stage["kind"]
        if kind == "input":
            return True
        if kind == "turn":
            direction = self.stage.get("direction", 0)
            if direction == 0:
                return True
            expected = direction * self.config["left_r_sign"]
            rates = [sample["r_radps"] * 180.0 / math.pi for sample in samples]
            mean = sum(rates) / len(rates)
            return mean * expected >= self.config["turn_rate_min_degps"] \
                and max(rates) - min(rates) <= self.config["turn_rate_range_degps"]
        if kind == "speed":
            expected = self.stage.get("direction", 0)
            speeds = [sample["u_mps"] for sample in samples]
            mean = sum(speeds) / len(speeds)
            return mean * expected >= self.config["signed_speed_min_mps"] \
                and max(speeds) - min(speeds) <= self.config["speed_range_mps"]
        if kind == "lateral":
            expected = self.stage.get("direction", 0) * self.config["left_v_sign"]
            speeds = [sample["v_mps"] for sample in samples]
            mean = sum(speeds) / len(speeds)
            return mean * expected >= self.config["lateral_speed_min_mps"] \
                and max(speeds) - min(speeds) <= self.config["lateral_speed_range_mps"]
        speeds = [sample["u_mps"] for sample in samples]
        return max(speeds) - min(speeds) <= self.config["speed_range_mps"]

    def advance(self, snapshot, now):
        if self.status != "running":
            return None
        if not self._fresh(snapshot):
            return self._abort("定位或推进器反馈缺失/超龄，已切换至零指令")
        sample = self._sample(snapshot)
        if sample is None:
            return self._abort("定位或推进器反馈字段无效，已切换至零指令")
        elapsed = now - self.stage_started
        self.samples.append((now, sample))
        if elapsed > self.stage["timeout_s"]:
            return self._abort(self.stage["name"] + " 阶段稳定等待超时，已切换至零指令")
        if elapsed < self.stage["min_duration_s"] - 1e-9 or not self._stable(now):
            return None
        if self.stage_index + 1 < len(self.stages):
            self.stage_index += 1
            self.stage_started = now
            self.samples.clear()
            stage = self.stage
            note = "%s · %s · 双机 %d%% / %d°" % (
                self.action_id, stage["name"], stage["command"]["port_throttle"],
                stage["command"]["port_angle"])
            return "stage_start", self.command, note
        self.status = "completed"
        return "complete", _dual(0), self.action_id + " · 序列执行完成，激励充分性仍待审计"


class TrialSequenceController:
    def __init__(self, publisher, sequence, snapshot, on_event, poll_period=0.02):
        self.publisher = publisher
        self.sequence = sequence
        self.snapshot = snapshot
        self.on_event = on_event
        self.poll_period = poll_period
        self._stop_event = threading.Event()
        self._thread = None
        self._output_command = None
        self._ramp_origin = None
        self._ramp_target = None
        self._ramp_started = None

    @property
    def active(self):
        return self._thread is not None and self._thread.is_alive()

    def start(self):
        if self.active:
            raise RuntimeError("航次序列已经启用")
        if not self.publisher.active:
            raise RuntimeError("航次序列要求控制发布线程已启动")
        self._stop_event.clear()
        self.sequence.start(time.monotonic())
        self._output_command = dict(self.publisher.command)
        self._ramp_origin = dict(self._output_command)
        self._ramp_target = self.sequence.command
        self._ramp_started = time.monotonic()
        self._thread = threading.Thread(target=self._run, name="trial_sequence", daemon=True)
        self._thread.start()

    def _emit(self, kind, note):
        try:
            self.on_event(kind, note)
        except Exception:
            pass

    def _ramp(self, target, now):
        if self._ramp_target != target:
            self._ramp_origin = dict(self._output_command)
            self._ramp_target = dict(target)
            self._ramp_started = now
        elapsed = max(0.0, now - self._ramp_started)
        output = {}
        for key, target_value in target.items():
            origin = self._ramp_origin[key]
            difference = target_value - origin
            if key.endswith("throttle"):
                allowed = self.sequence.config["throttle_rate_pct_s"] * elapsed
            elif key.endswith("angle"):
                allowed = self.sequence.config["angle_rate_deg_s"] * elapsed
            else:
                allowed = abs(difference)
            output[key] = int(round(origin + max(-allowed, min(allowed, difference)))) \
                if abs(difference) > allowed else target_value
        self._output_command = output
        self.publisher.update(output)
        return output == target

    def _run(self):
        try:
            while not self._stop_event.is_set():
                if not self.publisher.active:
                    raise RuntimeError("控制发布线程已停止")
                now = time.monotonic()
                if not self._ramp(self.sequence.command, now):
                    self._stop_event.wait(self.poll_period)
                    continue
                transition = self.sequence.advance(self.snapshot(), now)
                if transition is not None:
                    kind, command, note = transition
                    if kind == "stage_start":
                        self.on_event(kind, note)
                    else:
                        self.publisher.stop()
                        self._emit(kind, note)
                        return
                self._stop_event.wait(self.poll_period)
        except Exception as exc:
            note = self.sequence.action_id + " · 序列执行异常：" + str(exc)
            try:
                self.publisher.stop()
            except Exception as cleanup_exc:
                note += "；归零失败：" + str(cleanup_exc)
            self._emit("abort", note)

    def cancel(self, reason="人工取消航次序列"):
        self._stop_event.set()
        thread = self._thread
        if thread and thread.is_alive() and thread is not threading.current_thread():
            thread.join(timeout=2.0)
            if thread.is_alive():
                raise RuntimeError("航次序列状态机未能停止")
        self._thread = None
        if self.sequence.status == "running":
            self.sequence.status = "cancelled"
            self._emit("cancel", self.sequence.action_id + " · " + reason)
