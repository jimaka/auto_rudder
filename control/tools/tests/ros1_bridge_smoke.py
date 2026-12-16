#!/usr/bin/env python3
"""Exercise the isolated --no-ui ROS1 bridge with a real Tk client and rosbag.

Export ROS_MASTER_URI, BRIDGE_URL and BRIDGE_CONFIG printed by the bridge,
set SIM_UI_OUTPUT to a fresh directory, then run with --actions B03 E05 or --all.
"""
import argparse
import asyncio
import json
import os
from pathlib import Path
import sys
import time
import tkinter as tk
from tkinter import messagebox
from urllib.parse import urljoin, urlsplit

HERE = Path(__file__).resolve().parents[1] / "ros1_trial_ui"
sys.path.insert(0, str(HERE))

from bridge_ui import create_app
from audit import audit_run
from bridge_state import DRIVE_KEYS
from command_control import CONTROL_TOPIC
from trial_plan import CORE_TOPICS, EVENT_TOPIC
from trial_sequence import SUPPORTED_SEQUENCE_ACTIONS


async def connect_viewer(states, errors):
    from autobahn.asyncio.websocket import WebSocketClientFactory, WebSocketClientProtocol

    class Viewer(WebSocketClientProtocol):
        def onMessage(self, payload, isBinary):
            states.append(json.loads(payload))

        def onClose(self, wasClean, code, reason):
            errors.append(RuntimeError("WebSocket closed: %s %s" % (code, reason)))

    url = os.environ["BRIDGE_URL"]
    address = urlsplit(url)
    origin = "http://" + address.netloc
    factory = WebSocketClientFactory(urljoin(url, "ws").replace("http:", "ws:", 1), origin=origin)
    factory.protocol = Viewer
    transport, _ = await asyncio.get_running_loop().create_connection(
        factory, address.hostname, address.port)
    return transport


def check_bag(folder, states, sequence):
    import rosbag

    audit = audit_run(folder)
    assert not audit["integrity_errors"], audit
    assert not audit["warnings"], audit
    assert audit["coverage_status"] == "not_assessed", audit
    commands, feedback, poses, events, stages = [], [], [], [], []
    for filename in audit["bag_files"]:
        with rosbag.Bag(str(folder / filename)) as bag:
            for topic, msg, _ in bag.read_messages():
                if topic == CONTROL_TOPIC:
                    commands.append(tuple(getattr(msg, k) for k in DRIVE_KEYS))
                elif topic == CORE_TOPICS[1]:
                    actual = tuple(getattr(msg, k) for k in DRIVE_KEYS)
                    target = tuple(getattr(msg, k + "_request") for k in DRIVE_KEYS)
                    if actual == target:
                        feedback.append(actual)
                elif topic == CORE_TOPICS[0]:
                    poses.append((msg.position.x, msg.position.y, msg.rpy.yaw))
                elif topic == EVENT_TOPIC:
                    event = json.loads(msg.data)
                    events.append(event["event"])
                    if event["event"] == "trial_sequence_stage_start":
                        stages.append(event["note"].split("·")[1].strip())
    assert stages == [stage["name"] for stage in sequence.stages[1:]], stages
    assert events == [json.loads(line)["event"] for line in
                      (folder / "events.jsonl").read_text(encoding="utf-8").splitlines()], events
    assert {"run_start", "custom", "trial_sequence_start", "trial_sequence_stage_start",
            "trial_sequence_complete", "run_end"} <= set(events), events
    assert commands[-5:] == [(0, 0, 0, 0)] * 5
    # Match an active drive tuple and a moving pose across both transports.
    live = [s for s in states if s["run_id"] == folder.name and s["stage"] and s["recording"]]
    shared = set(commands) & set(feedback) & {tuple(s["feedback"]) for s in live}
    assert any(t[0] or t[2] for t in shared), shared
    assert len(set(poses)) > 1 and len({(s["x"], s["y"], s["yaw"]) for s in live}) > 1
    assert any(s["marks"] for s in live)
    assert any(s["event"] == "run_end" and not s["recording"] for s in states)
    if live[0]["action_id"] == "B03":
        assert any(s["stage"] == "turn" and s["r"] > 0 for s in live)
    with (folder / "quality_report.json").open("x", encoding="utf-8") as output:
        json.dump(audit, output, indent=2, ensure_ascii=False)
    return {"run_id": folder.name, "audit": "PASS", "ws_frames": len(live),
            "stage_count": len(sequence.stages),
            "stages": sorted({s["stage"] for s in live}), "counts": audit["message_counts"]}


async def exercise(actions, hide_window=False):
    import rospy
    states, errors = [], []
    root = app = None

    async def wait_for(predicate, description, timeout=10):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if root is not None:
                root.update()
            if errors:
                raise errors[0]
            if states and predicate(states[-1]):
                return
            await asyncio.sleep(0.02)
        raise RuntimeError("Timeout waiting for %s: %s" % (description, states[-1:]))

    def dialog_error(title, message, **kwargs):
        raise RuntimeError("%s: %s" % (title, message))

    transport = await connect_viewer(states, errors)
    try:
        await wait_for(lambda s: s["valid"], "initial bridge telemetry")
        state = states[-1]
        master = os.environ["ROS_MASTER_URI"].rstrip("/")
        if (state["mode"] != "simulation" or state["master_uri"].rstrip("/") != master
                or urlsplit(master).hostname != "127.0.0.1" or state["recording"]):
            raise RuntimeError("An idle isolated bridge and its own local ROS Master are required")
        rospy.init_node("ros1_bridge_smoke", disable_signals=True)
        root = tk.Tk()
        if hide_window:
            root.withdraw()
        root.report_callback_exception = lambda kind, error, tb: errors.append(error)
        messagebox.askokcancel = lambda *args, **kwargs: True
        messagebox.showerror = dialog_error
        app = create_app(root, os.environ["SIM_UI_OUTPUT"], os.environ["BRIDGE_CONFIG"])
        app.vars["operator"].set("桥接联调")

        app.command_vars["port_throttle"].set("20")
        app._command_link_changed()
        app.toggle_command_output()
        await wait_for(lambda s: s["command"] == s["feedback"] == [20, 0, 20, 0]
                       and s["rpm"] == [400, 400] and s["u"] > 0, "linked thrust")
        app.command_linked.set(False)
        app.command_vars["starboard_throttle"].set("35")
        app._command_link_changed()
        await wait_for(lambda s: s["command"] == s["feedback"] == [20, 0, 35, 0]
                       and s["r"] > 0, "differential thrust")
        app.stop_command_output()
        await wait_for(lambda s: s["feedback"] == [0] * 4 and abs(s["u"]) < 0.1, "stop")
        print("PASS: synchronized, independent and zero commands", flush=True)

        reports = []
        for action in actions:
            states.clear()
            app.vars["action_id"].set(action)
            app._action_changed()
            app.sequence_on_record.set(True)
            app._sequence_on_record_changed()
            folder = Path(app.vars["output_root"].get()) / app.vars["run_id"].get()
            app.start_recording()
            await wait_for(lambda s: app.recorder is not None and not app.busy
                           and s["action_id"] == action and s["run_id"] == folder.name
                           and s["recording"] and s["stage"], "run metadata and first stage", 25)
            app.mark_event("custom", "桥接验证")
            sequence = app.backend.sequence_controller.sequence
            timeout = 40 + sum(stage["timeout_s"] for stage in sequence.stages)
            await wait_for(lambda s: not app.busy and app.recorder is None and not s["recording"],
                           "automatic save", timeout)
            assert sequence.status == "completed" and not app.backend.command_publisher.active
            reports.append(check_bag(folder, states, sequence))
            print("PASS: " + action, flush=True)
        print(json.dumps({"result": "PASS", "runs": reports}, indent=2))
    finally:
        transport.close()
        if app:
            app.backend.close()
            if app.recorder and not app.recorder.stopping:
                app.recorder.stop("interrupted", "smoke test cleanup")
        if root:
            root.destroy()
        if rospy.core.is_initialized():
            rospy.signal_shutdown("bridge smoke complete")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    group = parser.add_mutually_exclusive_group()
    group.add_argument("--actions", nargs="+", choices=SUPPORTED_SEQUENCE_ACTIONS, default=["B03"])
    group.add_argument("--all", action="store_true", help="run the complete catalog")
    parser.add_argument("--hide-window", action="store_true", help="run Tk without mapping its window")
    args = parser.parse_args()
    asyncio.run(exercise(SUPPORTED_SEQUENCE_ACTIONS if args.all else args.actions, args.hide_window))
