"""Tk child for the isolated bridge. All control still goes through TrialApp."""
import os
from pathlib import Path
import signal
import sys
import tkinter as tk
from urllib.parse import urlsplit

from app import TrialApp
from command_control import CONTROL_TOPIC
from trial_plan import CORE_TOPICS


def create_app(root, output, config):
    app = TrialApp(root, output_root=output, sequence_config_path=config)
    root.title("【隔离仿真】" + root.title())
    app.vars["session_id"].set("SIM_BRIDGE")
    app.generate_run_id()
    # Other recommended topics are supplied by the vessel, not this simulation.
    for topic in app.topic_enabled:
        if topic not in CORE_TOPICS and topic != CONTROL_TOPIC:
            app.topic_enabled[topic] = False
            app.topic_tree.set(topic, "record", "否")
    app.connect_ros()
    return app


def main(output, config, ready_path=None):
    uri = os.environ["ROS_MASTER_URI"]
    if urlsplit(uri).hostname != "127.0.0.1":
        raise RuntimeError("仿真采集台需要独立的本机 Master")
    closing = False

    def request_close(*_):
        nonlocal closing
        closing = True

    signal.signal(signal.SIGTERM, request_close)
    signal.signal(signal.SIGINT, request_close)
    try:
        root = tk.Tk()
    except tk.TclError as exc:
        raise SystemExit("无法打开隔离仿真采集台，请检查图形显示和 DISPLAY：%s" % exc)
    app = create_app(root, output, config)
    if not app.connected:
        root.destroy()
        raise SystemExit("隔离仿真采集台未连接到 ROS Master")
    if ready_path:
        root.after_idle(Path(ready_path).touch)

    def poll():
        # Never touch Tk or rosbag from the signal handler. Let in-flight
        # startup / automatic finalization finish before taking ownership.
        if not closing or app.busy or (app.recorder and app.recorder.stopping):
            root.after(100, poll)
            return
        try:
            app.backend.close()
            if app.recorder:
                app.recorder.stop("interrupted", "闭环仿真已退出")
        finally:
            root.destroy()

    root.after(100, poll)
    root.mainloop()


if __name__ == "__main__":
    main(*sys.argv[1:])
