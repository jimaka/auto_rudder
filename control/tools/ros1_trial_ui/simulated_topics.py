#!/usr/bin/env python3
"""Publish isolated simulated ROS1 topics for manually exercising all 66 trial sequences."""
import argparse
import json
import math
import os
from pathlib import Path
import signal
import socket
import subprocess
import sys
import tempfile
import threading
import time

from trial_sequence import build_trial_sequence, load_sequence_config


HERE = Path(__file__).resolve().parent


class TopicSimulator:
    def __init__(self, config):
        self.config = config
        self.command = {
            "port_throttle": 0, "port_angle": 0,
            "starboard_throttle": 0, "starboard_angle": 0,
        }
        self.action_id = None
        self.stages = []
        self.stage_index = 0
        self.stage = None
        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.last_stamp = None
        self._lock = threading.Lock()

    def set_action(self, action_id):
        if action_id == self.action_id:
            return
        self.action_id = action_id
        self.stages = build_trial_sequence(action_id, self.config).stages
        self.stage_index = 0
        self.stage = self.stages[0]

    def on_metadata(self, message):
        try:
            payload = json.loads(message.data)
            action_id = payload["run"]["action_id"]
            with self._lock:
                self.set_action(action_id)
        except (KeyError, TypeError, ValueError) as exc:
            print("模拟器忽略无效 run_metadata：%s" % exc, flush=True)

    def on_event(self, message):
        try:
            payload = json.loads(message.data)
            event = payload["event"]
            note = payload.get("note", "")
        except (KeyError, TypeError, ValueError):
            return
        with self._lock:
            if event == "trial_sequence_start":
                self.stage_index = 0
                self.stage = self.stages[0] if self.stages else None
                return
            if event in ("trial_sequence_complete", "trial_sequence_abort",
                         "trial_sequence_cancel", "emergency_stop_start"):
                self.stage = None
                return
            if event != "trial_sequence_stage_start" or not self.stages:
                return
            parts = [part.strip() for part in note.split("·")]
            if len(parts) < 2:
                return
            name = parts[1]
            candidates = list(range(self.stage_index + 1, len(self.stages))) + \
                list(range(len(self.stages)))
            for index in candidates:
                if self.stages[index]["name"] == name:
                    self.stage_index = index
                    self.stage = self.stages[index]
                    return

    def on_command(self, message):
        with self._lock:
            self.command = {
                "port_throttle": message.port_thruster_throttle,
                "port_angle": message.port_thruster_angle,
                "starboard_throttle": message.starboard_thruster_throttle,
                "starboard_angle": message.starboard_thruster_angle,
            }

    def motion(self):
        with self._lock:
            command = dict(self.command)
            stage = dict(self.stage) if self.stage else None
        throttle = command["port_throttle"]
        u = 0.0 if throttle == 0 else (0.8 if throttle <= 10 else 1.5)
        v = 0.0
        r = 0.0
        if stage:
            kind = stage["kind"]
            direction = stage.get("direction", 0)
            if kind == "rest":
                u = 0.0
            elif kind == "speed":
                u = direction * 0.5
            elif kind == "lateral":
                v = direction * self.config["left_v_sign"] * 0.1
            elif kind == "turn":
                r = math.radians(direction * self.config["left_r_sign"])
        return u, v, r

    def next_pose(self, now):
        u, v, r = self.motion()
        if self.last_stamp is not None:
            dt = max(0.0, min(0.2, now - self.last_stamp))
            self.x += (u * math.cos(self.yaw) - v * math.sin(self.yaw)) * dt
            self.y += (u * math.sin(self.yaw) + v * math.cos(self.yaw)) * dt
            self.yaw += r * dt
        self.last_stamp = now
        return self.x, self.y, self.yaw, u, v, r


def free_port():
    with socket.socket() as sock:
        sock.bind(("127.0.0.1", 0))
        return sock.getsockname()[1]


def start_master():
    port = free_port()
    uri = "http://127.0.0.1:%d" % port
    os.environ["ROS_MASTER_URI"] = uri
    os.environ["ROS_HOSTNAME"] = "127.0.0.1"
    log = tempfile.TemporaryFile(prefix="ros1_simulated_master_", suffix=".log")
    process = subprocess.Popen(["roscore", "-p", str(port)], stdout=log,
                               stderr=subprocess.STDOUT, start_new_session=True)
    return process, log, uri


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--launch-ui", action="store_true", help="launch the trial UI in the same isolated master")
    parser.add_argument("--output", help="directory for simulated runs; default is a new temporary directory")
    parser.add_argument("--action", default="A01", help="initial action before run_metadata arrives")
    parser.add_argument("--ros-master", help="use an existing ROS master only with --allow-existing-master")
    parser.add_argument("--allow-existing-master", action="store_true",
                        help="explicitly allow using an existing master; never use this on a real vessel")
    args = parser.parse_args(argv)
    if args.ros_master and not args.allow_existing_master:
        parser.error("使用已有 ROS Master 会同时发布模拟反馈；仅隔离测试可加 --allow-existing-master")
    if args.ros_master:
        os.environ["ROS_MASTER_URI"] = args.ros_master
        os.environ.setdefault("ROS_HOSTNAME", "127.0.0.1")
        master = log = None
        uri = args.ros_master
    else:
        master, log, uri = start_master()

    timer = None
    ui = None
    master_log = log
    try:
        import rosgraph
        import rospy
        from elane_msgs.msg import ControlCmd, FusionPoseStamped, ThrusterFeedback
        from std_msgs.msg import String

        deadline = time.monotonic() + 15
        while time.monotonic() < deadline:
            try:
                rosgraph.Master("/simulated_topics").getPid()
                break
            except Exception:
                if master and master.poll() is not None:
                    raise RuntimeError("隔离 roscore 启动失败")
                time.sleep(0.1)
        else:
            raise RuntimeError("隔离 roscore 启动超时")
        rospy.init_node("sea_trial_simulated_topics", disable_signals=True)
        simulator = TopicSimulator(load_sequence_config(HERE / "sequence_params_sim.json"))
        simulator.set_action(args.action)
        pose_pub = rospy.Publisher("/localization/fusion_pose", FusionPoseStamped, queue_size=100)
        feedback_pub = rospy.Publisher("/system/chassis_feedback", ThrusterFeedback, queue_size=100)
        rospy.Subscriber("/control/control_cmd", ControlCmd, simulator.on_command, queue_size=100)
        rospy.Subscriber("/sea_trial/run_metadata", String, simulator.on_metadata, queue_size=10)
        rospy.Subscriber("/sea_trial/event", String, simulator.on_event, queue_size=100)
        sequence = {"value": 0}

        def publish(_event):
            x, y, yaw, u, v, r = simulator.next_pose(time.monotonic())
            stamp = rospy.Time.now()
            pose = FusionPoseStamped()
            pose.header.seq = sequence["value"]
            pose.header.stamp = stamp
            pose.header.frame_id = "enu"
            pose.position.x = x
            pose.position.y = y
            pose.rpy.yaw = yaw
            pose.velocity.x = u
            pose.velocity.y = v
            pose.angular_velocity.z = r
            pose_pub.publish(pose)
            feedback = ThrusterFeedback()
            feedback.header.seq = sequence["value"]
            feedback.header.stamp = stamp
            feedback.thruster_system_type = 3
            command = simulator.command
            for side in ("port", "starboard"):
                throttle = command[side + "_throttle"]
                setattr(feedback, side + "_thruster_throttle", throttle)
                setattr(feedback, side + "_thruster_angle", command[side + "_angle"])
                setattr(feedback, side + "_thruster_rpm", int(round(throttle * 20)))
            feedback.driving_mode = 5
            feedback_pub.publish(feedback)
            sequence["value"] += 1

        timer = rospy.Timer(rospy.Duration(0.05), publish)
        print("模拟话题已启动：%s" % uri, flush=True)
        print("仅用于隔离接口测试，不连接真实推进器。", flush=True)
        if args.launch_ui:
            output = args.output or tempfile.mkdtemp(prefix="ros1_trial_sim_runs_")
            Path(output).mkdir(parents=True, exist_ok=True)
            print("模拟 run 输出目录：%s" % output, flush=True)
            ui = subprocess.Popen([
                sys.executable, str(HERE / "app.py"),
                "--sequence-config", str(HERE / "sequence_params_sim.json"),
                "--ros-master", uri, "--output", output,
            ])
            ui.wait()
        else:
            print("在另一个终端启动 UI：", flush=True)
            print("python3 %s --sequence-config %s --ros-master %s" % (
                HERE / "app.py", HERE / "sequence_params_sim.json", uri), flush=True)
            while not rospy.is_shutdown():
                time.sleep(0.1)
        return 0
    except KeyboardInterrupt:
        return 0
    finally:
        if timer is not None:
            timer.shutdown()
        if ui is not None and ui.poll() is None:
            ui.terminate()
            try:
                ui.wait(timeout=5)
            except subprocess.TimeoutExpired:
                ui.kill()
        try:
            import rospy
            if rospy.core.is_initialized():
                rospy.signal_shutdown("simulated topics complete")
        except Exception:
            pass
        if master is not None and master.poll() is None:
            os.killpg(master.pid, signal.SIGINT)
            try:
                master.wait(timeout=10)
            except subprocess.TimeoutExpired:
                os.killpg(master.pid, signal.SIGTERM)
                master.wait(timeout=5)
        if master_log is not None:
            master_log.close()


if __name__ == "__main__":
    raise SystemExit(main())
