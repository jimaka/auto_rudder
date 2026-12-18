#!/usr/bin/env python3
"""Real ROS1 + Tkinter end-to-end smoke test; run in the Noetic container."""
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
import time
import traceback

HERE = Path(__file__).resolve().parents[1] / "ros1_trial_ui"
sys.path.insert(0, str(HERE))

from app import TrialApp
from command_control import CONTROL_TOPIC
from ros_backend import RecorderError
from trial_plan import CORE_TOPICS, EVENT_TOPIC
from trial_sequence import SUPPORTED_SEQUENCE_ACTIONS, build_trial_sequence


# A second Subscriber in the Tk process would share the UI's caller ID.
RECEIVER_NODE = "/sea_trial_test_receiver"
RECEIVER_CODE = """
from pathlib import Path
import sys
import rospy
from elane_msgs.msg import ControlCmd

def receive(message):
    if (message.port_thruster_throttle, message.port_thruster_angle,
            message.starboard_thruster_throttle, message.starboard_thruster_angle) == (20, 8, 20, 8):
        Path(sys.argv[1]).touch()

rospy.init_node("sea_trial_test_receiver")
subscriber = rospy.Subscriber("/control/control_cmd", ControlCmd, receive, queue_size=100)
rospy.spin()
"""


def verify_throttle_stages(messages, stages, action_id):
    expected = [(stage["command"]["port_throttle"],
                 stage["command"]["starboard_throttle"]) for stage in stages]
    actual = [(message.port_thruster_throttle, message.starboard_thruster_throttle)
              for message in messages]
    assert actual, "%s has no control commands" % action_id
    assert actual[0] == expected[0], (action_id, "initial throttle", actual[0], expected[0])
    cursor = 0
    for stage_index, target in enumerate(expected):
        while cursor < len(actual) and actual[cursor] != target:
            cursor += 1
        if cursor == len(actual):
            raise AssertionError((action_id, "missing throttle stage", stage_index, target))
    return expected


def free_port():
    with socket.socket() as sock:
        sock.bind(("127.0.0.1", 0))
        return sock.getsockname()[1]


def capture(root, path):
    root.update_idletasks()
    root.update()
    root.lift()
    time.sleep(0.2)
    path.parent.mkdir(parents=True, exist_ok=True)
    subprocess.run(["import", "-display", os.environ.get("DISPLAY", ":0"),
                    "-window", hex(root.winfo_id()), str(path)], check=True)


def verify_independent_a01(app, pump_until, rosbag, images):
    """Reproduce A01 with both link checkboxes off and two saved +2° offsets."""
    original_config = app.sequence_config
    original_link = app.command_linked.get()
    original_tab = app.notebook.select()
    # Leave several Tk refreshes at each plateau, including before final zero frames.
    app.sequence_config = dict(original_config, baseline_duration_s=0.6, A01_stage_min_s=2.0,
                               A01_stage_timeout_s=5.0, recover_window_s=0.7, recovery_timeout_s=3.0)
    app.vars["action_id"].set("A01")
    app._action_changed()
    app.command_linked.set(False)
    for variable in app.command_vars.values():
        variable.set("0")
    app._command_link_changed()
    app.notebook.select(app.trim)
    app.trim.draft_linked.set(False)
    app.trim.draft_angle.set("+2")
    app.trim.draft_starboard.set("+2")
    app.trim.draft_enabled.set(True)
    app.trim.save_button.invoke()
    app.sequence_on_record.set(True)
    app._sequence_on_record_changed()
    assert app.sequence_on_record.get() and not app.command_on_record.get()
    assert not app.command_linked.get() and not app.trim.linked and app.trim.enabled
    run_dir = Path(app.vars["output_root"].get()) / app.vars["run_id"].get()
    app.start_recording()

    def low_visible():
        controller = app.backend.sequence_controller
        return (controller is not None and controller.active
                and controller.sequence.stage["name"] == "low"
                and all(app.trim.cells[side, field].get() == expected
                        for side in ("port", "starboard")
                        for field, expected in (("nominal", "0"), ("target", "2"),
                                                ("command", "2.00"), ("actual", "2.00"))))

    pump_until(low_visible)
    assert not app.command_linked.get() and not app.trim.draft_linked.get()
    assert app.trim.draft_enabled.get() and app.trim.save_button.instate(["disabled"])
    if images:
        capture(app.root, images / "12_trim_a01_low.png")
    pump_until(lambda: app.recorder is None and not app.busy, timeout=40)
    assert app.backend.sequence_controller.sequence.status == "completed"
    assert not app.backend.command_publisher.active
    assert app.trim.enabled and all(app.trim.cells[side, "target"].get() == "0"
                                    for side in ("port", "starboard"))
    manifest = json.loads((run_dir / "manifest.json").read_text(encoding="utf-8"))
    assert manifest["run"]["action_id"] == "A01" and manifest["status"] == "closed"
    trim = manifest["run"]["straight_trim"]
    assert trim["enabled"] and not trim["linked"] and trim["port_deg"] == trim["starboard_deg"] == 2
    adjusted, = trim["adjusted_stages"]
    assert (adjusted["index"], adjusted["name"], adjusted["nominal_deg"],
            adjusted["port_target_deg"], adjusted["starboard_target_deg"]) == (1, "low", 0, 2, 2)

    frames = {CONTROL_TOPIC: [], CORE_TOPICS[1]: []}
    changes = []
    for path in sorted(run_dir.glob("raw_*.bag")):
        with rosbag.Bag(str(path), "r") as bag:
            for topic, message, _ in bag.read_messages(topics=[*frames, EVENT_TOPIC]):
                if topic == EVENT_TOPIC:
                    event = json.loads(message.data)
                    if event["event"] == "trial_sequence_stage_start":
                        changes.append(event["ros_time_ns"])
                else:
                    frames[topic].append((message.header.stamp.to_nsec(), (
                        message.port_thruster_throttle, message.port_thruster_angle,
                        message.starboard_thruster_throttle, message.starboard_thruster_angle)))
    low_start, recover_start = changes
    commands = frames[CONTROL_TOPIC]
    baseline = [v for stamp, v in commands if stamp < low_start]
    low = [v for stamp, v in commands if low_start <= stamp < recover_start]
    recover = [v for stamp, v in commands if stamp >= recover_start]
    zero, target = (0, 0, 0, 0), (10, 2, 10, 2)
    assert baseline and all(v == zero for v in baseline), baseline
    assert low.count(target) >= 5 and all(v == target for v in low if 10 in v[::2]), low
    assert any(v == target for stamp, v in frames[CORE_TOPICS[1]] if low_start <= stamp < recover_start)
    # The slew back to zero is followed by the recovery hold, then five stop frames.
    assert zero in recover[:-5] and recover[-5:] == [zero] * 5, recover
    app.sequence_config = original_config
    app.sequence_on_record.set(False)
    app.trim.reset_button.invoke()
    app.trim.save_button.invoke()
    app.command_linked.set(original_link)
    app._command_link_changed()
    app.notebook.select(original_tab)
    print("SMOKE: A01 both links off, UI and bag verified 0/0 -> 10/+2 both -> 0/0", flush=True)
    return {"run_id": manifest["run"]["run_id"], "low_frames": low.count(target),
            "low_command": target, "final_zero_frames": 5}


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--images", type=Path, help="directory for actual UI screenshots")
    parser.add_argument("--all-sequences", action="store_true",
                        help="execute all 66 parameterized trial sequences with short simulated windows")
    parser.add_argument("--sequence-start", default="A01",
                        help="first action to execute when used with --all-sequences")
    args = parser.parse_args(argv)
    import rosbag
    import rosgraph
    import rospy
    import tkinter as tk
    from tkinter import messagebox, simpledialog
    from elane_msgs.msg import ControlCmd, FusionPoseStamped, ThrusterFeedback

    port = free_port()
    os.environ["ROS_MASTER_URI"] = "http://127.0.0.1:%d" % port
    os.environ["ROS_HOSTNAME"] = "127.0.0.1"
    os.environ.pop("ROS_IP", None)
    os.environ.pop("ROS_NAMESPACE", None)
    with tempfile.TemporaryDirectory(prefix="ros1_trial_ui_smoke_") as temporary:
        root_dir = Path(temporary)
        master_log = (root_dir / "roscore.log").open("w")
        master = subprocess.Popen(["roscore", "-p", str(port)], stdout=master_log,
                                  stderr=subprocess.STDOUT, start_new_session=True)
        app = None
        timer = None
        receiver = None
        try:
            deadline = time.monotonic() + 15
            while time.monotonic() < deadline:
                try:
                    rosgraph.Master("/smoke").getPid()
                    break
                except Exception:
                    if master.poll() is not None:
                        raise RuntimeError("roscore failed; see " + str(root_dir / "roscore.log"))
                    time.sleep(0.1)
            else:
                raise RuntimeError("roscore startup timeout")
            rospy.init_node("sea_trial_smoke_fixture", disable_signals=True)
            pose_pub = rospy.Publisher("/localization/fusion_pose", FusionPoseStamped, queue_size=10)
            feedback_pub = rospy.Publisher("/system/chassis_feedback", ThrusterFeedback, queue_size=10)
            command_pub = rospy.Publisher("/control/control_cmd", ControlCmd, queue_size=10)
            fixture_command = {"enabled": True}
            fixture_angles = {"values": None}
            fixture_follow = {"enabled": False, "throttle": 0, "angle": 0,
                              "port_throttle": 0, "starboard_throttle": 0,
                              "port_angle": 0, "starboard_angle": 0}

            def publish(_event):
                now = time.monotonic() - fixture_started
                stamp = rospy.Time.now()
                pose = FusionPoseStamped()
                pose.header.stamp = stamp
                pose.header.frame_id = "enu"
                pose.position.x = 10.0 + now * 0.1
                pose.position.y = 20.0 + math.sin(now)
                pose.rpy.yaw = 0.2 * math.sin(now / 4)
                if fixture_follow["enabled"]:
                    throttle = fixture_follow["throttle"]
                    controller = app.backend.sequence_controller if app is not None else None
                    stage = controller.sequence.stage if controller is not None else {}
                    kind = stage.get("kind", "straight")
                    direction = stage.get("direction", 0)
                    pose.velocity.x = 0.0 if throttle == 0 else (0.8 if throttle <= 10 else 1.5)
                    pose.velocity.y = 0.0
                    pose.angular_velocity.z = 0.0
                    if kind == "rest":
                        pose.velocity.x = 0.0
                    elif kind == "speed":
                        pose.velocity.x = direction * 0.5
                    elif kind == "lateral":
                        pose.velocity.y = direction * app.sequence_config["left_v_sign"] * 0.1
                    elif kind == "turn":
                        pose.angular_velocity.z = (direction * app.sequence_config["left_r_sign"]
                                                   * math.radians(1.0))
                else:
                    pose.velocity.x = 2.0 + 0.2 * math.sin(now)
                    pose.velocity.y = 0.15 * math.cos(now)
                    pose.angular_velocity.z = 0.03 * math.sin(now / 2)
                pose_pub.publish(pose)
                feedback = ThrusterFeedback()
                feedback.header.stamp = stamp
                feedback.thruster_system_type = 3
                if fixture_follow["enabled"]:
                    feedback.port_thruster_throttle = fixture_follow["port_throttle"]
                    feedback.starboard_thruster_throttle = fixture_follow["starboard_throttle"]
                    feedback.port_thruster_angle = fixture_follow["port_angle"]
                    feedback.starboard_thruster_angle = fixture_follow["starboard_angle"]
                else:
                    feedback.port_thruster_throttle = 35.0 + math.sin(now) * 3
                    feedback.starboard_thruster_throttle = 37.0 + math.cos(now) * 3
                    if fixture_angles["values"] is None:
                        feedback.port_thruster_angle = 12.0 + math.sin(now / 2) * 4
                        feedback.starboard_thruster_angle = 14.0 + math.cos(now / 2) * 4
                    else:
                        feedback.port_thruster_angle, feedback.starboard_thruster_angle = \
                            fixture_angles["values"]
                feedback.port_thruster_rpm = 620
                feedback.starboard_thruster_rpm = 640
                feedback.driving_mode = 5
                feedback_pub.publish(feedback)
                command = ControlCmd()
                command.header.stamp = stamp
                command.port_thruster_throttle = 35
                command.starboard_thruster_throttle = 37
                command.port_thruster_angle = 12
                command.starboard_thruster_angle = 14
                if fixture_command["enabled"]:
                    command_pub.publish(command)

            fixture_started = time.monotonic()
            timer = rospy.Timer(rospy.Duration(0.05), publish)
            time.sleep(0.4)
            root = tk.Tk()
            callback_errors = []
            def report_callback_exception(exception, value, tb):
                callback_errors.append("".join(traceback.format_exception(exception, value, tb)))
            root.report_callback_exception = report_callback_exception
            app = TrialApp(root, output_root=str(root_dir / "runs"))
            assert app.command_limits["angle"].get() == "180"
            assert float(app.command_scales["throttle"][0][0].cget("from")) == 0
            assert float(app.command_scales["angle"][0][0].cget("from")) == -180
            app.vars["action_id"].set("B01")
            app._action_changed(show_preview=True)
            app.flow_profile_vars["angle_medium"].set("30")
            app._flow_profile_changed()
            flow_rows = app.flow_tree.get_children()
            assert flow_rows
            first_flow = app.flow_tree.item(flow_rows[0], "values")
            assert "低档=0—20%" in first_flow[1]
            assert "左转" in first_flow[2] and "中幅=30°" in first_flow[2]
            assert "中档 20—50%、较高档 50—70%" in app.flow_status.get()
            assert app.notebook.select() == str(app.flow_tab)
            print("SMOKE: action flow preview and command ranges verified", flush=True)
            if args.images:
                capture(root, args.images / "04_flow.png")
            app.vars["action_id"].set("A01")
            app._action_changed()
            app.notebook.select(app.trial_tab)
            app.vars["operator"].set("自动化冒烟测试")
            app.vars["session_id"].set("SMOKE")
            app.vars["plan_cell_id"].set("M01.01")
            app.generate_run_id()
            messagebox.askokcancel = lambda *args, **kwargs: True
            messagebox.showerror = lambda *args, **kwargs: (_ for _ in ()).throw(
                RecorderError("UI error dialog: " + str(args)))
            messagebox.showwarning = lambda *args, **kwargs: print("UI warning:", args, flush=True)
            simpledialog.askstring = lambda *args, **kwargs: "M01.02"
            app.connect_ros()
            app.control_receiver.set(RECEIVER_NODE)
            print("SMOKE: ROS connected", flush=True)

            def pump_until(predicate, timeout=20):
                end = time.monotonic() + timeout
                while time.monotonic() < end:
                    root.update()
                    if callback_errors:
                        raise RuntimeError("Tk callback failed:\n" + "\n".join(callback_errors))
                    if predicate():
                        return
                    time.sleep(0.02)
                raise RuntimeError("UI condition timeout")

            pump_until(lambda: app.backend.snapshot()["topics"]["/localization/fusion_pose"]["count"] >= 5)
            print("SMOKE: live messages received", flush=True)
            if args.images:
                app.notebook.select(app.topics_tab)
                root.update()
                capture(root, args.images / "02_topics.png")
                app.notebook.select(app.trial_tab)
            app.start_recording()
            pump_until(lambda: app.recorder is not None and not app.busy)
            print("SMOKE: recording started", flush=True)
            pump_until(lambda: app.backend.snapshot()["topics"]["/localization/fusion_pose"]["count"] >= 25)
            app.mark_event("initial_state_start", "冒烟测试初态")
            print("SMOKE: first event marked", flush=True)
            app.event_note.set("自动化人工干预标记")
            app.mark_event("manual_intervention")
            app.new_segment()
            print("SMOKE: second segment created", flush=True)
            app.mark_event("zero_cross_water", "对水过零事件测试")

            fixture_command["enabled"] = False
            command_pub.unregister()
            conflict_log = (root_dir / "conflict.log").open("w")
            conflict = subprocess.Popen(["rostopic", "pub", "-r", "10", "/control/control_cmd",
                                         "elane_msgs/ControlCmd", "{}"], stdout=conflict_log,
                                        stderr=subprocess.STDOUT)
            try:
                pump_until(lambda: bool(app.backend.other_control_publishers()))
                rejected = False
                try:
                    app.toggle_command_output()
                except RecorderError:
                    rejected = True
                assert rejected, "existing control publisher was not rejected"
            finally:
                conflict.terminate()
                conflict.wait(timeout=5)
                conflict_log.close()
            pump_until(lambda: not app.backend.other_control_publishers())
            print("SMOKE: conflicting publisher rejected", flush=True)

            received_commands = []
            command_subscriber = rospy.Subscriber("/control/control_cmd", ControlCmd,
                                                  received_commands.append, queue_size=200)
            app.command_linked.set(True)
            app.command_vars["port_throttle"].set("20")
            app.command_vars["port_angle"].set("8")
            app._command_link_changed()

            def control_subscribers():
                nodes = rosgraph.Master("/smoke").getSystemState()[1]
                return set(dict(nodes).get("/control/control_cmd", []))

            observers = {rospy.get_name(), app.recorder.control_bag_node}
            pump_until(lambda: observers <= control_subscribers())
            assert RECEIVER_NODE not in control_subscribers()
            try:
                app.send_command_once()
            except RecorderError as exc:
                assert "超时" in str(exc) and RECEIVER_NODE in str(exc), str(exc)
            else:
                raise AssertionError("UI and rosbag incorrectly satisfied the receiver guard")
            assert not received_commands, "command sent before the receiver was connected"
            print("SMOKE: UI and rosbag alone cannot enable control", flush=True)

            # Inherit only the isolated loopback master started above.
            received_once = root_dir / "receiver_got_single_frame"
            receiver = subprocess.Popen([sys.executable, "-c", RECEIVER_CODE, str(received_once)])
            pump_until(lambda: receiver.poll() is not None or RECEIVER_NODE in control_subscribers())
            assert receiver.poll() is None, "test receiver failed to start"
            app.send_command_once()
            pump_until(received_once.is_file)
            pump_until(lambda: any(message.port_thruster_throttle == 20
                                   and message.starboard_thruster_throttle == 20
                                   and message.port_thruster_angle == 8
                                   and message.starboard_thruster_angle == 8
                                   for message in received_commands))
            single_count = len(received_commands)
            settle_deadline = time.monotonic() + 0.35
            while time.monotonic() < settle_deadline:
                root.update()
                time.sleep(0.02)
            assert len(received_commands) == single_count, "single send became continuous"
            assert not app.backend.command_publisher.active
            print("SMOKE: exactly one command frame verified", flush=True)

            app.command_vars["port_throttle"].set("25")
            app.command_vars["port_angle"].set("12")
            app._command_link_changed()
            app.toggle_command_output()
            pump_until(lambda: any(message.port_thruster_throttle == 25
                                   and message.starboard_thruster_throttle == 25
                                   and message.port_thruster_angle == 12
                                   and message.starboard_thruster_angle == 12
                                   for message in received_commands))
            synchronized = received_commands[-1]
            assert synchronized.header.frame_id == "RotateThruster"
            assert synchronized.bow_thruster_throttle == 0
            assert synchronized.port_rudder_angle == 0
            assert synchronized.starboard_rudder_angle == 0
            print("SMOKE: synchronized command verified", flush=True)

            app.command_linked.set(False)
            app._command_link_changed()
            for key, value in (("port_throttle", "35"), ("port_angle", "-15"),
                               ("starboard_throttle", "25"), ("starboard_angle", "30")):
                app.command_vars[key].set(value)
                app._command_changed()
            pump_until(lambda: any(message.port_thruster_throttle == 35
                                   and message.starboard_thruster_throttle == 25
                                   and message.port_thruster_angle == -15
                                   and message.starboard_thruster_angle == 30
                                   for message in received_commands))
            print("SMOKE: independent command verified", flush=True)
            app.stop_command_output()
            if args.images:
                app.notebook.select(app.command_tab)
                capture(root, args.images / "03_control.png")
                app.notebook.select(app.trial_tab)
            assert not app.backend.command_publisher.active
            assert len(received_commands) >= 5
            for message in received_commands[-5:]:
                assert message.port_thruster_throttle == 0
                assert message.starboard_thruster_throttle == 0
                assert message.port_thruster_angle == 0
                assert message.starboard_thruster_angle == 0
            command_subscriber.unregister()
            print("SMOKE: final zero commands verified", flush=True)

            pump_until(lambda: app.backend.snapshot()["topics"]["/system/chassis_feedback"]["count"] >= 100)
            if args.images:
                capture(root, args.images / "01_main.png")
            run_dir = app.recorder.folder
            run_id = app.recorder.archive.manifest["run"]["run_id"]
            app.coverage_label.set("未达目标")
            app.event_note.set("自动化测试：保留原始数据，不判为合格试验")
            app.stop_recording()
            pump_until(lambda: app.recorder is None and not app.busy, timeout=40)
            print("SMOKE: recording closed; auditing", flush=True)
            audited = subprocess.run([sys.executable, str(HERE / "audit.py"), str(run_dir)],
                                     capture_output=True, text=True)
            assert audited.returncode == 0, audited.stdout + audited.stderr
            report = json.loads(audited.stdout)
            assert not report["integrity_errors"], report["integrity_errors"]
            assert report["run_id"] == run_id
            assert report["coverage_status"] == "not_achieved"
            for topic in ("/localization/fusion_pose", "/system/chassis_feedback", "/control/control_cmd"):
                assert report["message_counts"][topic] > 0, topic
            events = [json.loads(line) for line in (run_dir / "events.jsonl").read_text().splitlines()]
            names = {event["event"] for event in events}
            assert {"run_start", "initial_state_start", "manual_intervention", "segment_start",
                    "segment_end", "zero_cross_water", "manual_control_single",
                    "manual_control_enable", "manual_control_stop", "run_end"} <= names
            assert all(event["run_id"] == run_id for event in events)
            assert all(event["split"] == "train" for event in events)
            if args.images:
                report_path = args.images / "audit_result.json"
                report_path.write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding="utf-8")

            app.backend.command_publisher.close()
            app.backend.command_publisher = None
            app.topic_enabled["/control/control_cmd"] = False
            app.topic_tree.set("/control/control_cmd", "record", "否")
            app.backend.subscribe(app._selected_topics())
            app.event_note.set("无 control_cmd 可选采集测试")
            app.start_recording()
            pump_until(lambda: app.recorder is not None and not app.busy)
            second_run_dir = app.recorder.folder
            second_run_id = app.recorder.archive.manifest["run"]["run_id"]
            pump_until(lambda: app.backend.snapshot()["topics"]["/localization/fusion_pose"]["count"] >= 8)
            app.stop_recording()
            pump_until(lambda: app.recorder is None and not app.busy, timeout=40)
            audited_second = subprocess.run([sys.executable, str(HERE / "audit.py"), str(second_run_dir)],
                                            capture_output=True, text=True)
            assert audited_second.returncode == 0, audited_second.stdout + audited_second.stderr
            second_report = json.loads(audited_second.stdout)
            assert not second_report["integrity_errors"], second_report["integrity_errors"]
            assert second_report["message_counts"].get("/control/control_cmd", 0) == 0
            assert not any("/control/control_cmd" in warning
                           for warning in second_report["warnings"])
            second_manifest = json.loads((second_run_dir / "manifest.json").read_text(encoding="utf-8"))
            assert "/control/control_cmd" not in second_manifest["topics"]
            print("SMOKE: recording without control_cmd verified", flush=True)

            linked_commands = []
            linked_subscriber = rospy.Subscriber("/control/control_cmd", ControlCmd,
                                                 linked_commands.append, queue_size=200)
            # Exercise the exact automatic-sequence failure path. A different
            # working receiver, UI and rosbag must not cover a missing target.
            app.control_receiver.set("/missing_chassis")
            app.sequence_on_record.set(True)
            app._sequence_on_record_changed()
            failed_dir = Path(app.vars["output_root"].get()) / app.vars["run_id"].get()
            errors = []
            original_showerror = messagebox.showerror
            messagebox.showerror = lambda title, text, **kw: errors.append(text)
            try:
                app.start_recording()
                pump_until(lambda: bool(errors) and not app.busy, timeout=40)
                assert len(errors) == 1 and "连续输出未启动" in errors[0], errors
                assert "/missing_chassis" in errors[0] and "本次 rosbag" in errors[0]
                assert not linked_commands and app.backend.command_publisher is None
                assert not app.recorder and not app.backend.sequence_controller
                manifest = json.loads((failed_dir / "manifest.json").read_text())
                assert manifest["run"]["control_receiver"] == "/missing_chassis"
                assert manifest["coverage_status"] == "interrupted"
                failed_events = [json.loads(line) for line in
                                 (failed_dir / "events.jsonl").read_text().splitlines()]
                assert any(e["event"] == "trial_sequence_error" and "/missing_chassis" in e["note"]
                           for e in failed_events)
                for path in failed_dir.glob("raw_*.bag"):
                    with rosbag.Bag(str(path), "r") as bag:
                        assert bag.get_message_count(topic_filters=["/control/control_cmd"]) == 0
            finally:
                messagebox.showerror = original_showerror
                app.sequence_on_record.set(False)
                app.control_receiver.set(RECEIVER_NODE)
            print("SMOKE: missing sequence receiver blocked, no commands, saved interrupted", flush=True)
            app.notebook.select(app.trim)
            app.trim.draft_linked.set(False)
            app.trim.draft_angle.set("+2")
            app.trim.draft_starboard.set("+3")
            app.trim.draft_enabled.set(True)
            app.trim.save_button.invoke()
            assert app.trim.degrees == (2, 3) and not linked_commands
            app.command_linked.set(True)
            app.command_vars["port_throttle"].set("22")
            app.command_vars["port_angle"].set("3")
            app._command_link_changed()
            app.command_on_record.set(True)
            app._command_on_record_changed()
            assert app.topic_enabled["/control/control_cmd"]
            app.start_recording()
            pump_until(lambda: app.recorder is not None and not app.busy
                       and app.backend.command_publisher is not None
                       and app.backend.command_publisher.active)
            third_run_dir = app.recorder.folder
            third_run_id = app.recorder.archive.manifest["run"]["run_id"]
            assert app.command_output_automatic
            assert app.trim.save_button.instate(["disabled"])
            assert app.recorder.archive.manifest["run"]["straight_trim"] == {
                "enabled": True, "linked": False, "port_deg": 2, "starboard_deg": 3}
            pump_until(lambda: app.trim.cells["port", "command"].get() == "5.00"
                       and app.trim.cells["starboard", "command"].get() == "6.00")
            assert app.trim.cells["port", "nominal"].get() == "3"
            assert app.trim.cells["starboard", "nominal"].get() == "3"
            assert app.trim.cells["port", "target"].get() == "5"
            assert app.trim.cells["starboard", "target"].get() == "6"
            assert "/control/control_cmd" in app.recorder.archive.manifest["topics"]
            pump_until(lambda: any(message.port_thruster_throttle == 22
                                   and message.starboard_thruster_throttle == 22
                                   and message.port_thruster_angle == 5
                                   and message.starboard_thruster_angle == 6
                                   for message in linked_commands))
            app.trim.start_button.invoke()
            assert app.trim.statistics.active
            pump_until(lambda: app.trim.statistics.elapsed_s > 0
                       and app.trim.statistics.heading_delta_deg is not None)
            app.trim.reset_stats_button.invoke()
            assert not app.trim.statistics.active and app.trim.statistics.elapsed_s == 0
            assert app.trim.statistics.heading_delta_deg is None
            assert app.trim.degrees == (2, 3) and app.backend.command_publisher.active
            print("SMOKE: independent trim and live statistics reset verified", flush=True)
            print("SMOKE: recording-triggered continuous command verified", flush=True)
            app.stop_recording()
            pump_until(lambda: app.recorder is None and not app.busy, timeout=40)
            assert not app.backend.command_publisher.active
            for message in linked_commands[-5:]:
                assert message.port_thruster_throttle == 0
                assert message.starboard_thruster_throttle == 0
                assert message.port_thruster_angle == 0
                assert message.starboard_thruster_angle == 0
            linked_subscriber.unregister()
            audited_third = subprocess.run([sys.executable, str(HERE / "audit.py"), str(third_run_dir)],
                                           capture_output=True, text=True)
            assert audited_third.returncode == 0, audited_third.stdout + audited_third.stderr
            third_report = json.loads(audited_third.stdout)
            assert not third_report["integrity_errors"], third_report["integrity_errors"]
            assert third_report["message_counts"]["/control/control_cmd"] > 0
            third_events = [json.loads(line) for line in
                            (third_run_dir / "events.jsonl").read_text().splitlines()]
            assert any(event["event"] == "manual_control_enable"
                       and "录后自动输出" in event["note"] for event in third_events)
            assert any(event["event"] == "manual_control_stop" for event in third_events)
            recorded_commands = []
            for bag_path in sorted(third_run_dir.glob("raw_*.bag")):
                with rosbag.Bag(str(bag_path), "r") as bag:
                    for topic, message, _stamp in bag.read_messages(topics=["/control/control_cmd"]):
                        recorded_commands.append(message)
            assert len(recorded_commands) >= 6
            assert any(message.port_thruster_throttle == 22
                       and message.starboard_thruster_throttle == 22
                       and message.port_thruster_angle == 5
                       and message.starboard_thruster_angle == 6
                       for message in recorded_commands)
            for message in recorded_commands[-5:]:
                assert message.port_thruster_throttle == 0
                assert message.starboard_thruster_throttle == 0
                assert message.port_thruster_angle == 0
                assert message.starboard_thruster_angle == 0
            print("SMOKE: linked command bag, events and final zero frames verified", flush=True)
            app.trim.reset_button.invoke()
            app.trim.save_button.invoke()
            assert not app.trim.enabled
            app.command_vars["port_angle"].set("6")
            app._command_link_changed()
            app.notebook.select(app.trial_tab)

            emergency_commands = []
            emergency_subscriber = rospy.Subscriber("/control/control_cmd", ControlCmd,
                                                    emergency_commands.append, queue_size=300)
            app.command_on_record.set(False)
            app.start_recording()
            pump_until(lambda: app.recorder is not None and not app.busy)
            fourth_run_dir = app.recorder.folder
            fourth_run_id = app.recorder.archive.manifest["run"]["run_id"]
            app.start_emergency_stop()
            assert app.emergency_active
            pump_until(lambda: any(message.port_thruster_throttle == 0
                                   and message.starboard_thruster_throttle == 0
                                   and message.port_thruster_angle == 6
                                   and message.starboard_thruster_angle == 6
                                   for message in emergency_commands))
            pump_until(lambda: any(message.port_thruster_throttle == 0
                                   and message.starboard_thruster_throttle == 0
                                   and message.port_thruster_angle == 180
                                   and message.starboard_thruster_angle == 180
                                   for message in emergency_commands))
            fixture_angles["values"] = (151.0, -160.0)
            pump_until(lambda: any(message.port_thruster_throttle == 70
                                   and message.starboard_thruster_throttle == 70
                                   and message.port_thruster_angle == 180
                                   and message.starboard_thruster_angle == 180
                                   for message in emergency_commands))
            pump_until(lambda: "70%" in app.command_status.get())
            if args.images:
                app.notebook.select(app.command_tab)
                capture(root, args.images / "05_emergency.png")
            print("SMOKE: active emergency 0/180/70 sequence verified", flush=True)
            app.stop_recording()
            pump_until(lambda: app.recorder is None and not app.busy, timeout=40)
            assert not app.emergency_active
            for message in emergency_commands[-5:]:
                assert message.port_thruster_throttle == 0
                assert message.starboard_thruster_throttle == 0
                assert message.port_thruster_angle == 0
                assert message.starboard_thruster_angle == 0
            emergency_subscriber.unregister()
            fixture_angles["values"] = None
            audited_fourth = subprocess.run([sys.executable, str(HERE / "audit.py"), str(fourth_run_dir)],
                                            capture_output=True, text=True)
            assert audited_fourth.returncode == 0, audited_fourth.stdout + audited_fourth.stderr
            fourth_report = json.loads(audited_fourth.stdout)
            assert not fourth_report["integrity_errors"], fourth_report["integrity_errors"]
            fourth_events = [json.loads(line) for line in
                             (fourth_run_dir / "events.jsonl").read_text().splitlines()]
            emergency_event_names = {event["event"] for event in fourth_events}
            assert {"emergency_stop_start", "emergency_stop_rotate",
                    "emergency_stop_thrust", "emergency_stop_cancel",
                    "manual_control_stop"} <= emergency_event_names
            bag_emergency_commands = []
            for bag_path in sorted(fourth_run_dir.glob("raw_*.bag")):
                with rosbag.Bag(str(bag_path), "r") as bag:
                    for topic, message, _stamp in bag.read_messages(topics=["/control/control_cmd"]):
                        bag_emergency_commands.append(message)
            def is_command(message, throttle, angle):
                return (message.port_thruster_throttle == throttle
                        and message.starboard_thruster_throttle == throttle
                        and message.port_thruster_angle == angle
                        and message.starboard_thruster_angle == angle)
            initial_index = next(i for i, message in enumerate(bag_emergency_commands)
                                 if is_command(message, 0, 6))
            rotate_index = next(i for i, message in enumerate(bag_emergency_commands)
                                if is_command(message, 0, 180))
            thrust_index = next(i for i, message in enumerate(bag_emergency_commands)
                                if is_command(message, 70, 180))
            assert initial_index < rotate_index < thrust_index
            assert sum(is_command(message, 0, 6)
                       for message in bag_emergency_commands[initial_index:rotate_index]) >= 5
            for message in bag_emergency_commands[-5:]:
                assert is_command(message, 0, 0)
            print("SMOKE: emergency bag order, events and final zero frames verified", flush=True)

            def follow_sequence_command(message):
                fixture_follow["throttle"] = message.port_thruster_throttle
                fixture_follow["angle"] = message.port_thruster_angle
                fixture_follow["port_throttle"] = message.port_thruster_throttle
                fixture_follow["starboard_throttle"] = message.starboard_thruster_throttle
                fixture_follow["port_angle"] = message.port_thruster_angle
                fixture_follow["starboard_angle"] = message.starboard_thruster_angle

            follower = rospy.Subscriber("/control/control_cmd", ControlCmd,
                                        follow_sequence_command, queue_size=100)
            fixture_follow["enabled"] = True
            app.sequence_config.update(
                response_time_constant_s=0, baseline_duration_s=0.1,
                throttle_rate_pct_s=50.0,
                init_window_s=0.2, steady_window_s=0.2, recover_window_s=0.2,
                initial_timeout_s=2.0, recovery_timeout_s=2.0,
                A01_stage_min_s=0.2, A01_stage_timeout_s=2.0,
                A02_stage_min_s=0.2, A02_stage_timeout_s=2.0,
                A03_stage_min_s=0.2, A03_stage_timeout_s=2.0)
            sequence_reports = {}
            expected_sequences = {
                "A01": [(0, 0), (10, 0), (0, 0)],
                "A02": [(0, 0), (35, 0), (0, 0)],
                "A03": [(10, 0), (35, 0), (10, 0), (0, 0)],
            }
            actions_to_run = list(SUPPORTED_SEQUENCE_ACTIONS) if args.all_sequences \
                else list(expected_sequences)
            if args.sequence_start not in actions_to_run:
                raise ValueError("未知或不在本次范围内的起始动作：" + args.sequence_start)
            actions_to_run = actions_to_run[actions_to_run.index(args.sequence_start):]
            if "A01" in actions_to_run:
                sequence_reports["A01_independent_trim"] = verify_independent_a01(
                    app, pump_until, rosbag, args.images)
            if args.all_sequences:
                app.sequence_config.update(duration_scale=0.001,
                                           throttle_rate_pct_s=1000.0,
                                           angle_rate_deg_s=10000.0,
                                           initial_timeout_s=60.0,
                                           recovery_timeout_s=300.0,
                                           timeout_floor_s=2.0)
            for action_id in actions_to_run:
                expected = expected_sequences.get(action_id)
                if action_id == "A02":
                    app.trim.draft_linked.set(True)
                    app.trim.draft_angle.set("-4")
                    app.trim.draft_enabled.set(True)
                    app.trim.save_button.invoke()
                    expected = [(0, 0), (35, -4), (0, 0)]
                app.vars["action_id"].set(action_id)
                app._action_changed()
                app.sequence_on_record.set(True)
                app._sequence_on_record_changed()
                assert app.sequence_on_record.get()
                sequence_run_dir = Path(app.vars["output_root"].get()) / app.vars["run_id"].get()
                app.start_recording()
                if args.images and action_id == "A01":
                    pump_until(lambda: app.backend.sequence_controller is not None
                               and app.backend.sequence_controller.sequence.stage["name"] == "low")
                    app.notebook.select(app.command_tab)
                    capture(root, args.images / "06_sequence_running.png")
                try:
                    pump_until(lambda: app.recorder is None and not app.busy
                               and app.backend.sequence_controller is not None
                               and app.backend.sequence_controller.sequence.status == "completed",
                               timeout=120)
                except Exception:
                    controller = app.backend.sequence_controller
                    if controller:
                        print("SEQUENCE FAILURE:", action_id, controller.sequence.status,
                              controller.sequence.stage,
                              "started=", controller.sequence.stage_started,
                              "samples=", list(controller.sequence.samples),
                              "latest=", app.backend.snapshot().get("latest", {}), flush=True)
                    raise
                assert not app.backend.command_publisher.active
                assert not app.recorder
                if action_id == "A02":
                    manifest = json.loads((sequence_run_dir / "manifest.json").read_text())
                    assert manifest["run"]["straight_trim"]["adjusted_stages"] == [
                        {"index": 1, "name": "mid", "nominal_deg": 0, "target_deg": -4,
                         "port_target_deg": -4, "starboard_target_deg": -4}]
                    app.trim.reset_button.invoke()
                    app.trim.save_button.invoke()
                    assert not app.trim.enabled
                if args.images and action_id == "A01":
                    app.notebook.select(app.trial_tab)
                    capture(root, args.images / "07_sequence_saved.png")
                audited_sequence = subprocess.run(
                    [sys.executable, str(HERE / "audit.py"), str(sequence_run_dir)],
                    capture_output=True, text=True)
                assert audited_sequence.returncode == 0, audited_sequence.stdout + audited_sequence.stderr
                sequence_report = json.loads(audited_sequence.stdout)
                assert not sequence_report["integrity_errors"], sequence_report["integrity_errors"]
                bag_commands = []
                for bag_path in sorted(sequence_run_dir.glob("raw_*.bag")):
                    with rosbag.Bag(str(bag_path), "r") as bag:
                        for topic, message, _stamp in bag.read_messages(topics=["/control/control_cmd"]):
                            bag_commands.append(message)
                actual = []
                throttle_stages = verify_throttle_stages(
                    bag_commands, build_trial_sequence(action_id, app.sequence_config).stages,
                    action_id)
                for message in bag_commands:
                    command = (message.port_thruster_throttle, message.port_thruster_angle)
                    if expected is not None:
                        assert message.starboard_thruster_throttle == command[0]
                        assert message.starboard_thruster_angle == command[1]
                    if not actual or actual[-1] != command:
                        actual.append(command)
                if expected is not None:
                    plateaus = []
                    for command in actual:
                        if command in expected and (not plateaus or plateaus[-1] != command):
                            plateaus.append(command)
                    assert plateaus == expected, (action_id, actual, expected)
                    if action_id == "A03" and not args.all_sequences:
                        assert any(message.port_thruster_throttle not in (0, 10, 35)
                                   for message in bag_commands), "throttle slew rate was not exercised"
                else:
                    plateaus = []
                for message in bag_commands[-5:]:
                    assert message.port_thruster_throttle == 0
                    assert message.starboard_thruster_throttle == 0
                    assert message.port_thruster_angle == 0
                    assert message.starboard_thruster_angle == 0
                sequence_events = [json.loads(line) for line in
                                   (sequence_run_dir / "events.jsonl").read_text().splitlines()]
                sequence_event_names = {event["event"] for event in sequence_events}
                assert {"trial_sequence_start", "trial_sequence_stage_start",
                        "trial_sequence_complete"} <= sequence_event_names
                sequence_reports[action_id] = {
                    "audit": "PASS", "commands": plateaus,
                    "throttle_stages": throttle_stages,
                    "control_frames": len(bag_commands),
                    "message_counts": sequence_report["message_counts"]}
                print("SMOKE: %s throttle stages, events and final zero frames verified" %
                      action_id, flush=True)
            original_showerror = messagebox.showerror
            messagebox.showerror = lambda *args, **kwargs: print("EXPECTED ABORT:", args, flush=True)
            try:
                app.sequence_config["initial_timeout_s"] = 2.0
                fixture_follow["enabled"] = False
                app.vars["action_id"].set("A01")
                app._action_changed()
                app.sequence_on_record.set(True)
                app._sequence_on_record_changed()
                abort_run_dir = Path(app.vars["output_root"].get()) / app.vars["run_id"].get()
                app.start_recording()
                pump_until(lambda: app.recorder is None and not app.busy
                           and app.backend.sequence_controller is not None
                           and app.backend.sequence_controller.sequence.status == "aborted",
                           timeout=40)
                audited_abort = subprocess.run(
                    [sys.executable, str(HERE / "audit.py"), str(abort_run_dir)],
                    capture_output=True, text=True)
                assert audited_abort.returncode == 0, audited_abort.stdout + audited_abort.stderr
                abort_report = json.loads(audited_abort.stdout)
                assert abort_report["coverage_status"] == "interrupted"
                abort_events = [json.loads(line) for line in
                                (abort_run_dir / "events.jsonl").read_text().splitlines()]
                assert any(event["event"] == "trial_sequence_abort" for event in abort_events)
                sequence_reports["A01_abort"] = {
                    "audit": "PASS", "coverage_status": abort_report["coverage_status"]}
                print("SMOKE: aborted sequence auto-saved as interrupted verified", flush=True)
            finally:
                messagebox.showerror = original_showerror
                fixture_follow["enabled"] = True

            app.sequence_config["A03_stage_min_s"] = 5.0
            app.sequence_config["A03_stage_timeout_s"] = 10.0
            app.vars["action_id"].set("A03")
            app._action_changed()
            app.sequence_on_record.set(True)
            app._sequence_on_record_changed()
            app.start_recording()
            pump_until(lambda: app.backend.sequence_controller is not None
                       and app.backend.sequence_controller.active and not app.busy)
            interrupted_controller = app.backend.sequence_controller
            app.start_emergency_stop()
            pump_until(lambda: "70%" in app.command_status.get())
            assert interrupted_controller.sequence.status == "cancelled"
            assert not interrupted_controller.active
            interrupted_run_dir = app.recorder.folder
            app.stop_recording()
            pump_until(lambda: app.recorder is None and not app.busy, timeout=40)
            audited_interrupt = subprocess.run(
                [sys.executable, str(HERE / "audit.py"), str(interrupted_run_dir)],
                capture_output=True, text=True)
            assert audited_interrupt.returncode == 0, audited_interrupt.stdout + audited_interrupt.stderr
            interrupt_report = json.loads(audited_interrupt.stdout)
            assert not interrupt_report["integrity_errors"], interrupt_report["integrity_errors"]
            interrupt_events = [json.loads(line) for line in
                                (interrupted_run_dir / "events.jsonl").read_text().splitlines()]
            interrupt_names = {event["event"] for event in interrupt_events}
            assert {"trial_sequence_cancel", "emergency_stop_thrust",
                    "manual_control_stop"} <= interrupt_names
            sequence_reports["A03_emergency_interrupt"] = {
                "audit": "PASS", "sequence_cancelled": True,
                "emergency_thrust_reached": True,
                "message_counts": interrupt_report["message_counts"]}
            print("SMOKE: emergency preempts trial sequence verified", flush=True)
            follower.unregister()
            fixture_follow["enabled"] = False
            app.sequence_on_record.set(False)

            print(json.dumps({"result": "PASS", "run_id": run_id,
                              "control_modes": ["synchronized", "independent"],
                              "single_frame_verified": True,
                              "missing_receiver_rejected": True,
                              "conflicting_publisher_rejected": True, "final_zero_frames": 5,
                              "message_counts": report["message_counts"],
                              "event_count": len(events),
                              "coverage_status": report["coverage_status"],
                              "optional_control_disabled_run": {
                                  "run_id": second_run_id, "audit": "PASS",
                                  "message_counts": second_report["message_counts"]},
                              "record_linked_command_run": {
                                  "run_id": third_run_id, "audit": "PASS",
                                  "command": [22, 5, 22, 6], "final_zero_frames": 5,
                                  "message_counts": third_report["message_counts"]},
                              "active_emergency_run": {
                                  "run_id": fourth_run_id, "audit": "PASS",
                                  "sequence": [[0, 6], [0, 180], [70, 180], [0, 0]],
                                  "minimum_initial_zero_frames": 5, "final_zero_frames": 5,
                                  "message_counts": fourth_report["message_counts"]},
                              "trial_sequence_runs": sequence_reports,
                              "warnings": report["warnings"]}, ensure_ascii=False, indent=2))
            app.on_close()
            app = None
            return 0
        except Exception:
            traceback.print_exc()
            raise
        finally:
            if receiver is not None and receiver.poll() is None:
                receiver.send_signal(signal.SIGINT)
                try:
                    receiver.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    receiver.kill()
                    receiver.wait(timeout=5)
            if app is not None:
                if app.recorder is not None:
                    try:
                        app.recorder.stop("interrupted", "smoke test failure cleanup")
                    except Exception:
                        traceback.print_exc()
                app.backend.close()
                app.root.destroy()
            if timer is not None:
                timer.shutdown()
            if rospy.core.is_initialized():
                rospy.signal_shutdown("smoke complete")
            if master.poll() is None:
                os.killpg(master.pid, signal.SIGINT)
                try:
                    master.wait(timeout=10)
                except subprocess.TimeoutExpired:
                    os.killpg(master.pid, signal.SIGTERM)
                    master.wait(timeout=5)
            master_log.close()


if __name__ == "__main__":
    raise SystemExit(main())
