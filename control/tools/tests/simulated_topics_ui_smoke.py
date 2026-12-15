#!/usr/bin/env python3
"""Exercise the standalone simulated topic publisher through the real Tk UI."""
import argparse
import json
import os
from pathlib import Path
import subprocess
import sys
import time
import traceback

HERE = Path(__file__).resolve().parents[1] / "ros1_trial_ui"
sys.path.insert(0, str(HERE))

from app import TrialApp
from ros_backend import RecorderError
from trial_sequence import SUPPORTED_SEQUENCE_ACTIONS


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--all", action="store_true", help="exercise all 66 trial actions")
    args = parser.parse_args(argv)
    import rospy
    import tkinter as tk
    from tkinter import messagebox

    output = Path(os.environ["SIM_UI_OUTPUT"])
    output.mkdir(parents=True, exist_ok=True)
    rospy.init_node("simulated_ui_smoke_client", disable_signals=True)
    root = tk.Tk()
    callback_errors = []
    def report_callback_exception(exception, value, tb):
        callback_errors.append("".join(traceback.format_exception(exception, value, tb)))
    root.report_callback_exception = report_callback_exception
    messagebox.askokcancel = lambda *args, **kwargs: True
    messagebox.showerror = lambda *args, **kwargs: (_ for _ in ()).throw(
        RecorderError("UI error dialog: " + str(args)))
    app = TrialApp(root, output_root=str(output),
                   sequence_config_path=str(HERE / "sequence_params_sim.json"))
    reports = {}
    try:
        app.vars["operator"].set("独立模拟话题测试")
        app.vars["session_id"].set("SIM_TOPICS")
        app.connect_ros()

        def pump_until(predicate, timeout=300):
            deadline = time.monotonic() + timeout
            while time.monotonic() < deadline:
                root.update()
                if callback_errors:
                    raise RuntimeError("Tk callback failed:\n" + "\n".join(callback_errors))
                if predicate():
                    return
                time.sleep(0.02)
            raise RuntimeError("UI condition timeout")

        actions = SUPPORTED_SEQUENCE_ACTIONS if args.all else ("A01", "B01", "D02", "E01", "F01", "G01")
        for action_id in actions:
            app.vars["action_id"].set(action_id)
            app._action_changed()
            app.sequence_on_record.set(True)
            app._sequence_on_record_changed()
            assert app.sequence_on_record.get()
            run_dir = Path(app.vars["output_root"].get()) / app.vars["run_id"].get()
            app.start_recording()
            pump_until(lambda: app.recorder is None and not app.busy
                       and app.backend.sequence_controller is not None
                       and app.backend.sequence_controller.sequence.status == "completed")
            assert not app.backend.command_publisher.active
            assert not app.recorder
            audited = subprocess.run([sys.executable, str(HERE / "audit.py"), str(run_dir)],
                                     capture_output=True, text=True)
            assert audited.returncode == 0, audited.stdout + audited.stderr
            report = json.loads(audited.stdout)
            assert not report["integrity_errors"], report["integrity_errors"]
            events = [json.loads(line) for line in (run_dir / "events.jsonl").read_text().splitlines()]
            names = {event["event"] for event in events}
            assert {"trial_sequence_start", "trial_sequence_stage_start",
                    "trial_sequence_complete"} <= names
            reports[action_id] = {"audit": "PASS", "run_id": report["run_id"],
                                  "message_counts": report["message_counts"]}
            print("SIMULATED UI: %s complete and audited" % action_id, flush=True)
        print(json.dumps({"result": "PASS", "actions": reports}, ensure_ascii=False, indent=2))
        app.on_close()
        return 0
    finally:
        if app.recorder is not None:
            try:
                app.recorder.stop("interrupted", "simulated UI smoke failure")
            except Exception:
                pass
        app.backend.close()
        try:
            if root.winfo_exists():
                root.destroy()
        except tk.TclError:
            pass
        if rospy.core.is_initialized():
            rospy.signal_shutdown("simulated UI smoke complete")


if __name__ == "__main__":
    raise SystemExit(main())
