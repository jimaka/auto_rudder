#!/usr/bin/env python3
"""Tkinter UI for ROS1 sea-trial acquisition and explicit dual-thruster control."""
import argparse
from datetime import datetime
import os
from pathlib import Path
import queue
import threading
import time
import tkinter as tk
from tkinter import messagebox, simpledialog, ttk

from command_control import CONTROL_TOPIC, ZERO_COMMAND, apply_link, normalize_command
from emergency_stop import emergency_command
from field_panel import FieldMap, FieldPanel
from field_safety import FieldSafety
from flow_preview import PROFILE_FIELDS, build_action_flow
from ros_backend import RecorderError, RosBackend
from straight_trim import apply_straight_trim
from trim_panel import TrimPanel
from trial_plan import (ACTIONS, CORE_TOPICS, RECOMMENDED_TOPICS, default_plan_cell,
                        make_run_id, normalize_topics, normalize_trial)
from trial_sequence import (SUPPORTED_SEQUENCE_ACTIONS, build_trial_sequence, command_summary,
                            load_sequence_config, sequence_summary)


COLORS = {
    "background": "#edf2f6", "panel": "#ffffff", "navy": "#15324a",
    "teal": "#087f8c", "blue": "#2474b5", "green": "#16866b",
    "orange": "#c56b17", "red": "#bd3f4b", "muted": "#64748b",
}
EVENTS = (
    ("初态开始", "initial_state_start"), ("指令变化", "command_change"),
    ("反向触发", "reverse_trigger"), ("对水过零", "zero_cross_water"),
    ("对地过零", "zero_cross_ground"), ("稳定保持", "steady_state_start"),
    ("恢复开始", "recovery_start"), ("人工干预", "manual_intervention"),
    ("异常/终止", "abnormal_stop"), ("自定义标记", "custom"),
)
COVERAGE = {
    "未评估（默认）": "not_assessed", "完成": "completed", "未达目标": "not_achieved",
    "中断": "interrupted", "缺测不合格": "quality_invalid",
}
DRIVING_MODES = {0: "STANDBY", 1: "EMERGENCY", 2: "MANUAL", 3: "JOY_STICK",
                 4: "REMOTE", 5: "AUTO"}


class StripChart(ttk.Frame):
    def __init__(self, parent, title, series, window_seconds=120):
        super().__init__(parent, style="Panel.TFrame")
        self.series = series
        self.window_seconds = window_seconds
        self.title = tk.StringVar(value=title)
        self.canvas = tk.Canvas(self, background="#ffffff", highlightthickness=1,
                                highlightbackground="#d6e0e8", height=148)
        self.canvas.pack(fill="both", expand=True, padx=3, pady=3)
        self.canvas.bind("<Configure>", lambda event: self.redraw([]))
        self.data = []

    def redraw(self, history):
        self.data = history
        canvas = self.canvas
        canvas.delete("all")
        width = max(300, canvas.winfo_width())
        height = max(120, canvas.winfo_height())
        left, right, top, bottom = 56, width - 18, 46, height - 22
        canvas.create_text(left, 6, anchor="nw", text=self.title.get(),
                           fill=COLORS["navy"], font=("TkDefaultFont", 10, "bold"))
        now = history[-1][0] if history else time.monotonic()
        start = now - self.window_seconds
        selected = [(stamp, values) for stamp, values in history if stamp >= start]
        numeric = [values[key] for _, values in selected for key, _, _ in self.series
                   if key in values]
        if numeric:
            low, high = min(numeric), max(numeric)
            margin = max(0.1, (high - low) * 0.15)
            low, high = low - margin, high + margin
        else:
            low, high = -1.0, 1.0
        if high - low < 0.2:
            middle = (high + low) / 2
            low, high = middle - 0.1, middle + 0.1
        for index in range(5):
            y = top + (bottom - top) * index / 4
            value = high - (high - low) * index / 4
            canvas.create_line(left, y, right, y, fill="#e5edf2")
            canvas.create_text(left - 6, y, anchor="e", text="%.2f" % value,
                               fill=COLORS["muted"], font=("TkDefaultFont", 8))
        canvas.create_line(left, top, left, bottom, fill="#9fb2c1")
        canvas.create_line(left, bottom, right, bottom, fill="#9fb2c1")
        canvas.create_text(left, bottom + 4, anchor="nw", text="-%ds" % self.window_seconds,
                           fill=COLORS["muted"], font=("TkDefaultFont", 8))
        canvas.create_text(right, bottom + 4, anchor="ne", text="现在",
                           fill=COLORS["muted"], font=("TkDefaultFont", 8))
        x = left
        for key, label, color in self.series:
            canvas.create_line(x, 31, x + 18, 31, fill=color, width=2)
            canvas.create_text(x + 22, 31, anchor="w", text=label, fill=color,
                               font=("TkDefaultFont", 8))
            x += 22 + max(74, len(label) * 12)
        for key, _, color in self.series:
            points = []
            for stamp, values in selected:
                if key not in values:
                    continue
                x = left + (right - left) * (stamp - start) / self.window_seconds
                y = bottom - (bottom - top) * (values[key] - low) / (high - low)
                points.extend((x, y))
            if len(points) >= 4:
                canvas.create_line(*points, fill=color, width=2)


class TrialApp:
    def __init__(self, root, backend=None, output_root=None, sequence_config_path=None):
        self.root = root
        self.backend = backend or RosBackend()
        self.field_map = FieldMap.load_default()
        self.field_safety = FieldSafety()
        self.backend.field_safety = self.field_safety
        self.recorder = None
        self.connected = False
        self.busy = False
        self.ui_queue = queue.Queue()
        self.vars = {}
        self.metadata_widgets = []
        self.topic_enabled = {}
        self.topic_types = {}
        self.log_lines = []
        default_output = output_root or os.environ.get("SEA_TRIAL_OUTPUT")
        if not default_output:
            container_data = Path("/home/elane/intelligent_shipping_ws/sea_trial_data")
            default_output = str(container_data if container_data.parent.exists()
                                 else Path.home() / "sea_trial_data")
        self._build_variables(default_output)
        try:
            self.sequence_config = load_sequence_config(sequence_config_path)
            self.sequence_config_error = ""
            self.sequence_actuator_time.set(
                self.sequence_config["transition_mode"] == "actuator_time")
            if sequence_config_path:
                self.vars["parameter_card_version"].set(
                    self.sequence_config["parameter_card_version"])
        except ValueError as exc:
            self.sequence_config = None
            self.sequence_config_error = str(exc)
        self._configure_style()
        self._build_ui()
        self._action_changed()
        self.root.protocol("WM_DELETE_WINDOW", self.on_close)
        self.root.after(200, self._poll)
        self.log("界面已就绪。采集订阅与手动控制默认分离；手动输出保持禁用。")

    def _build_variables(self, output_root):
        defaults = {
            "vessel_id": "1800DWT_BULKER_01", "action_id": "A01", "split": "train",
            "day_id": datetime.now().strftime("%Y%m%d"), "session_id": "S01",
            "repeat": "1", "run_id": "", "plan_cell_id": "M01.01",
            "parameter_card_version": "P00_V1", "load_id": "LOAD_01",
            "environment_id": "ENV_01", "operator": "", "reviewer": "",
            "control_mode": "UNKNOWN", "initial_speed_reference": "UNKNOWN",
            "displacement_kg": "", "draft_forward_m": "", "draft_aft_m": "",
            "cargo_ballast": "", "water_depth_m": "", "wind_speed_mps": "",
            "wind_direction_deg": "", "current_speed_mps": "", "current_direction_deg": "",
            "wave_condition": "", "location": "", "clock_sync_evidence": "",
            "notes": "", "output_root": output_root,
        }
        for key, value in defaults.items():
            self.vars[key] = tk.StringVar(value=value)
        self.ros_status = tk.StringVar(value="ROS 未连接")
        self.record_status = tk.StringVar(value="未采集")
        self.current_run = tk.StringVar(value="—")
        self.current_segment = tk.StringVar(value="seg001 / M01.01")
        self.event_note = tk.StringVar()
        self.coverage_label = tk.StringVar(value="未评估（默认）")
        self.final_note = tk.StringVar()
        self.new_topic = tk.StringVar()
        self.control_receiver = tk.StringVar(value=self.backend.control_receiver)
        self.control_receiver.trace_add("write", self._receiver_changed)
        self.command_vars = {key: tk.StringVar(value="0") for key in (
            "port_throttle", "port_angle", "starboard_throttle", "starboard_angle")}
        self.command_limits = {"throttle": tk.StringVar(value="100"),
                               "angle": tk.StringVar(value="180")}
        self.flow_profile_vars = {key: tk.StringVar() for key, _label, _min, _max in PROFILE_FIELDS}
        self.flow_title = tk.StringVar()
        self.flow_status = tk.StringVar(value="档位留空显示范围，其他项显示 P00；流程预览不会发令。")
        self.command_linked = tk.BooleanVar(value=True)
        self.command_on_record = tk.BooleanVar(value=False)
        self.sequence_on_record = tk.BooleanVar(value=False)
        self.sequence_actuator_time = tk.BooleanVar(value=False)
        self.command_output_automatic = False
        self.emergency_active = False
        self.last_single_command = None
        self._manual_trim_applied = None
        self.command_status = tk.StringVar(value="手动输出禁用")
        self.command_summary = tk.StringVar(value="左：0% / 0°    右：0% / 0°")
        self.command_widgets = []
        self.starboard_command_widgets = []
        self._command_update_guard = False
        self.telemetry = {key: tk.StringVar(value="—") for key in (
            "x_m", "y_m", "yaw_deg", "u_mps", "v_mps", "r_degps",
            "port_thruster_throttle", "starboard_thruster_throttle",
            "port_thruster_angle", "starboard_thruster_angle",
            "port_thruster_rpm", "starboard_thruster_rpm", "driving_mode", "bag_size")}

    def _configure_style(self):
        style = ttk.Style()
        if "clam" in style.theme_names():
            style.theme_use("clam")
        style.configure(".", font=("TkDefaultFont", 10))
        style.configure("TFrame", background=COLORS["background"])
        style.configure("Panel.TFrame", background=COLORS["panel"])
        style.configure("TLabel", background=COLORS["background"], foreground=COLORS["navy"])
        style.configure("Panel.TLabel", background=COLORS["panel"], foreground=COLORS["navy"])
        style.configure("Muted.Panel.TLabel", background=COLORS["panel"], foreground=COLORS["muted"])
        style.configure("Title.TLabel", background=COLORS["navy"], foreground="#ffffff",
                        font=("TkDefaultFont", 18, "bold"))
        style.configure("Subtitle.TLabel", background=COLORS["navy"], foreground="#c8e4eb")
        style.configure("TNotebook.Tab", padding=(7, 7))
        style.configure("TButton", padding=(8, 5))
        style.configure("Accent.TButton", foreground="#ffffff", background=COLORS["teal"])
        style.map("Accent.TButton", background=[("active", "#05636d"), ("disabled", "#91a8ad")])
        style.configure("Stop.TButton", foreground="#ffffff", background=COLORS["red"])
        style.map("Stop.TButton", background=[("active", "#95313b"), ("disabled", "#c5a3a7")])
        style.configure("Card.TFrame", background="#e8f2f4", relief="flat")
        style.configure("CardName.TLabel", background="#e8f2f4", foreground=COLORS["muted"])
        style.configure("CardValue.TLabel", background="#e8f2f4", foreground=COLORS["navy"],
                        font=("TkDefaultFont", 13, "bold"))
        style.configure("Treeview", rowheight=26, background="#ffffff", fieldbackground="#ffffff")
        style.configure("Treeview.Heading", font=("TkDefaultFont", 9, "bold"))

    def _build_ui(self):
        self.root.title("1800 吨散货船｜ROS1 试航数据采集")
        self.root.geometry("1540x940")
        self.root.minsize(1180, 760)
        header = ttk.Frame(self.root, style="Panel.TFrame")
        header.pack(fill="x")
        header.configure(style="TFrame")
        title = tk.Frame(header, bg=COLORS["navy"], height=70)
        title.pack(fill="x")
        title.pack_propagate(False)
        tk.Label(title, text="试航数据采集台", bg=COLORS["navy"], fg="#ffffff",
                 font=("TkDefaultFont", 18, "bold")).pack(side="left", padx=(20, 12), pady=18)
        tk.Label(title, text="1800 吨散货船 · 双全回转推进器 · V2.1 / ROS Noetic",
                 bg=COLORS["navy"], fg="#c8e4eb").pack(side="left", pady=22)
        tk.Label(title, textvariable=self.ros_status, bg=COLORS["navy"], fg="#a7f3d0",
                 font=("TkDefaultFont", 10, "bold")).pack(side="right", padx=20)
        self._build_footer()

        body = ttk.Panedwindow(self.root, orient="horizontal")
        body.pack(fill="both", expand=True, padx=10, pady=8)
        left = ttk.Frame(body, style="Panel.TFrame", width=570)
        right = ttk.Frame(body)
        body.add(left, weight=0)
        body.add(right, weight=1)
        self.notebook = ttk.Notebook(left)
        self.notebook.pack(fill="both", expand=True, padx=6, pady=6)
        self.trial_tab = ttk.Frame(self.notebook, style="Panel.TFrame", padding=10)
        self.environment_tab = ttk.Frame(self.notebook, style="Panel.TFrame", padding=10)
        self.topics_tab = ttk.Frame(self.notebook, style="Panel.TFrame", padding=8)
        self.flow_tab = ttk.Frame(self.notebook, style="Panel.TFrame", padding=8)
        self.command_tab = ttk.Frame(self.notebook, style="Panel.TFrame", padding=7)
        self.trim = TrimPanel(self.notebook, self._trim_context, self._trim_locked,
                              self._refresh_manual_preview)
        self.field = FieldPanel(self.notebook, self.field_map, self.field_safety,
                                self._field_context, self._trim_locked, self._field_changed)
        self.notebook.add(self.trial_tab, text=" 试验信息 ")
        self.notebook.add(self.environment_tab, text=" 载况与环境 ")
        self.notebook.add(self.topics_tab, text=" ROS 话题 ")
        self.notebook.add(self.flow_tab, text=" 流程预览 ")
        self.notebook.add(self.command_tab, text=" 控制输出 ")
        self.notebook.add(self.trim, text=" 直航标定 ")
        self.notebook.add(self.field, text=" 小场地 ")
        self._build_trial_tab()
        self._build_environment_tab()
        self._build_topics_tab()
        self._build_flow_tab()
        self._build_command_tab()
        self._build_right(right)
        self.trim.refresh()
        self.notebook.bind("<<NotebookTabChanged>>", self._notebook_changed)

    def _field(self, parent, row, key, label, required=False, width=28, values=None, readonly=False):
        ttk.Label(parent, text=label + (" *" if required else ""), style="Panel.TLabel").grid(
            row=row, column=0, sticky="w", padx=(0, 8), pady=4)
        if values is not None:
            widget = ttk.Combobox(parent, textvariable=self.vars[key], values=values,
                                  width=width, state="readonly" if readonly else "normal")
        else:
            widget = ttk.Entry(parent, textvariable=self.vars[key], width=width + 3)
            if readonly:
                widget.configure(state="readonly")
        widget.grid(row=row, column=1, sticky="ew", pady=4)
        self.metadata_widgets.append(widget)
        return widget

    def _build_trial_tab(self):
        tab = self.trial_tab
        tab.columnconfigure(1, weight=1)
        ttk.Label(tab, text="每次完整执行生成独立 run；split 随动作编号锁定",
                  style="Muted.Panel.TLabel").grid(row=0, column=0, columnspan=2, sticky="w", pady=(0, 7))
        self._field(tab, 1, "vessel_id", "船舶标识", True)
        action = self._field(tab, 2, "action_id", "动作编号", True,
                             values=list(ACTIONS.keys()), readonly=True)
        action.bind("<<ComboboxSelected>>", lambda event: self._action_changed(show_preview=True))
        self._field(tab, 3, "split", "数据集 split", readonly=True)
        self.action_description = tk.Text(tab, height=3, wrap="word", relief="flat",
                                         bg="#e8f2f4", fg=COLORS["navy"], padx=8, pady=6)
        self.action_description.grid(row=4, column=0, columnspan=2, sticky="ew", pady=(2, 7))
        self._field(tab, 5, "day_id", "日期 YYYYMMDD", True)
        session = self._field(tab, 6, "session_id", "会话 session_id", True)
        session.bind("<FocusOut>", lambda event: self.generate_run_id())
        repeat = self._field(tab, 7, "repeat", "重复序号", True)
        repeat.bind("<FocusOut>", lambda event: self.generate_run_id())
        run_row = 8
        ttk.Label(tab, text="run_id *", style="Panel.TLabel").grid(row=run_row, column=0, sticky="w", pady=4)
        run_frame = ttk.Frame(tab, style="Panel.TFrame")
        run_frame.grid(row=run_row, column=1, sticky="ew")
        run_entry = ttk.Entry(run_frame, textvariable=self.vars["run_id"])
        run_entry.pack(side="left", fill="x", expand=True)
        self.metadata_widgets.append(run_entry)
        self.generate_button = ttk.Button(run_frame, text="生成", command=self.generate_run_id)
        self.generate_button.pack(side="left", padx=(5, 0))
        self._field(tab, 9, "plan_cell_id", "首个 plan_cell_id", True)
        self._field(tab, 10, "parameter_card_version", "参数卡版本", True)
        self._field(tab, 11, "load_id", "载况 load_id", True)
        self._field(tab, 12, "environment_id", "环境 environment_id", True)
        self._field(tab, 13, "operator", "记录人", True)
        self._field(tab, 14, "reviewer", "复核人（可后补）")
        self._field(tab, 15, "control_mode", "控制方式",
                    values=("UNKNOWN", "MANUAL", "AUTO", "JOY_STICK", "REMOTE", "LINKED", "INDEPENDENT"))
        self._field(tab, 16, "initial_speed_reference", "初态速度参考",
                    values=("UNKNOWN", "GROUND", "WATER", "BOTH"))
        self._field(tab, 17, "output_root", "数据根目录", True, width=24)
        ttk.Label(tab, text="带 * 为开始采集前必填。未知环境数值请留空，不要填 0。",
                  style="Muted.Panel.TLabel", wraplength=480).grid(
                      row=18, column=0, columnspan=2, sticky="w", pady=(8, 0))

    def _build_environment_tab(self):
        tab = self.environment_tab
        tab.columnconfigure(1, weight=1)
        ttk.Label(tab, text="环境与载况随每个 run 保存；此处仅登记，不替代原始传感器话题",
                  style="Muted.Panel.TLabel", wraplength=490).grid(
                      row=0, column=0, columnspan=2, sticky="w", pady=(0, 8))
        rows = [
            ("displacement_kg", "实际排水质量 kg"), ("cargo_ballast", "载货 / 压载情况"),
            ("draft_forward_m", "艏吃水 m"), ("draft_aft_m", "艉吃水 m"),
            ("water_depth_m", "水深 m"), ("wind_speed_mps", "风速 m/s"),
            ("wind_direction_deg", "风向 deg"), ("current_speed_mps", "流速 m/s"),
            ("current_direction_deg", "流向 deg"), ("wave_condition", "浪况"),
            ("location", "试验水域 / 位置"), ("clock_sync_evidence", "时钟同步依据 / 偏差"),
        ]
        for index, (key, label) in enumerate(rows, 1):
            self._field(tab, index, key, label)
        ttk.Label(tab, text="试验边界、干预与其他说明", style="Panel.TLabel").grid(
            row=len(rows) + 1, column=0, sticky="nw", pady=5)
        self.notes_text = tk.Text(tab, height=6, wrap="word", width=34)
        self.notes_text.grid(row=len(rows) + 1, column=1, sticky="ew", pady=5)
        self.metadata_widgets.append(self.notes_text)
        ttk.Label(tab, text="对水速度、风浪流等连续量请在“ROS 话题”页选择实际话题；本工具不估计水流。",
                  style="Muted.Panel.TLabel", wraplength=490).grid(
                      row=len(rows) + 2, column=0, columnspan=2, sticky="w", pady=8)

    def _build_topics_tab(self):
        tab = self.topics_tab
        tab.columnconfigure(0, weight=1)
        tab.rowconfigure(2, weight=1)
        ttk.Label(tab, text="双击可切换可选话题；两条核心话题强制记录，control_cmd 可取消。未发布的可选项会在审计中提示。",
                  style="Muted.Panel.TLabel", wraplength=500).grid(row=0, column=0, sticky="w")
        self.refresh_button = ttk.Button(tab, text="连接 ROS / 刷新话题", command=self.connect_ros)
        self.refresh_button.grid(row=1, column=0, sticky="ew", pady=7)
        columns = ("record", "type", "hz", "count", "age")
        self.topic_tree = ttk.Treeview(tab, columns=columns, show="tree headings", selectmode="browse")
        self.topic_tree.heading("#0", text="话题")
        self.topic_tree.column("#0", width=255, stretch=True)
        for column, text, width in (("record", "记录", 46), ("type", "消息类型", 160),
                                    ("hz", "Hz", 52), ("count", "帧数", 62), ("age", "距今s", 62)):
            self.topic_tree.heading(column, text=text)
            self.topic_tree.column(column, width=width, anchor="center", stretch=False)
        self.topic_tree.grid(row=2, column=0, sticky="nsew")
        self.topic_tree.bind("<Double-1>", self._toggle_topic)
        for topic in CORE_TOPICS:
            self.topic_enabled[topic] = True
            self.topic_tree.insert("", "end", iid=topic, text=topic,
                                   values=("必需", "待刷新", "—", "0", "—"))
        for topic, description in RECOMMENDED_TOPICS:
            self.topic_enabled[topic] = True
            self.topic_tree.insert("", "end", iid=topic, text=topic,
                                   values=("是", "待刷新", "—", "0", "—"))
        add_frame = ttk.Frame(tab, style="Panel.TFrame")
        add_frame.grid(row=3, column=0, sticky="ew", pady=(7, 0))
        entry = ttk.Entry(add_frame, textvariable=self.new_topic)
        entry.pack(side="left", fill="x", expand=True)
        self.metadata_widgets.append(entry)
        self.add_topic_button = ttk.Button(add_frame, text="添加", command=self.add_topic)
        self.add_topic_button.pack(side="left", padx=4)
        self.remove_topic_button = ttk.Button(add_frame, text="移除可选", command=self.remove_topic)
        self.remove_topic_button.pack(side="left")
        receiver = ttk.Frame(tab, padding=8)
        receiver.grid(row=4, column=0, sticky="ew", pady=(8, 0))
        receiver.columnconfigure(1, weight=1)
        ttk.Label(receiver, text="控制接收节点").grid(row=0, column=0, sticky="w")
        self.receiver_entry = ttk.Entry(receiver, textvariable=self.control_receiver)
        self.receiver_entry.grid(row=0, column=1, sticky="ew", padx=8)
        self.diagnose_button = ttk.Button(receiver, text="检查控制连接", command=self.check_control)
        self.diagnose_button.grid(row=0, column=2)
        ttk.Label(receiver, text="填写已核实的船端完整节点名。留空时，录后启动会等待所有候选接收节点。\n"
                  "检查只读取 ROS 状态，不发令。录后启动还会单独检查本次 rosbag。").grid(
                      row=1, column=0, columnspan=3, sticky="w", pady=(4, 0))

    def _receiver_changed(self, *_):
        self.backend.control_receiver = self.control_receiver.get().strip()

    def _receiver_note(self):
        return "\n控制接收节点  " + (self.backend.control_receiver or "未指定，请核实实际接收端")

    def check_control(self):
        if not self.connected:
            messagebox.showinfo("控制连接", "请先点击“连接 ROS / 刷新话题”。", parent=self.root)
            return
        try:
            report = self.backend.control_diagnostics()
        except RecorderError as exc:
            messagebox.showerror("检查控制连接失败", str(exc), parent=self.root)
            return
        self.log(report)
        messagebox.showinfo("控制连接 · 只读检查", report, parent=self.root)

    def _build_flow_tab(self):
        tab = self.flow_tab
        tab.columnconfigure(0, weight=1)
        tab.rowconfigure(4, weight=1)
        ttk.Label(tab, textvariable=self.flow_title, style="Panel.TLabel",
                  font=("TkDefaultFont", 12, "bold")).grid(row=0, column=0, sticky="w")
        self.flow_description = tk.Text(tab, height=3, wrap="word", relief="flat",
                                       bg="#e8f2f4", fg=COLORS["navy"], padx=8, pady=6)
        self.flow_description.grid(row=1, column=0, sticky="ew", pady=(5, 7))
        profile = ttk.LabelFrame(tab, text=" P00 数值映射（可选，仅用于预览） ", padding=6)
        profile.grid(row=2, column=0, sticky="ew", pady=(0, 6))
        for index, (key, label, _minimum, _maximum) in enumerate(PROFILE_FIELDS):
            row, column = divmod(index, 4)
            ttk.Label(profile, text=label, style="Panel.TLabel").grid(
                row=row, column=column * 2, sticky="w", padx=(0, 3), pady=3)
            entry = ttk.Entry(profile, textvariable=self.flow_profile_vars[key], width=7)
            entry.grid(row=row, column=column * 2 + 1, sticky="ew", padx=(0, 7), pady=3)
            entry.bind("<Return>", self._flow_profile_changed)
            entry.bind("<FocusOut>", self._flow_profile_changed)
        ttk.Label(tab, textvariable=self.flow_status, style="Muted.Panel.TLabel",
                  wraplength=510).grid(row=3, column=0, sticky="w", pady=3)
        flow_table = ttk.Frame(tab, style="Panel.TFrame")
        flow_table.grid(row=4, column=0, sticky="nsew", pady=4)
        flow_table.columnconfigure(0, weight=1)
        flow_table.rowconfigure(0, weight=1)
        columns = ("step", "throttle", "angle", "stage")
        self.flow_tree = ttk.Treeview(flow_table, columns=columns, show="headings", selectmode="browse")
        for column, text, width in (("step", "步", 36), ("throttle", "油门 / 推进变化", 220),
                                    ("angle", "舵角 / 方位变化", 220), ("stage", "原动作阶段", 220)):
            self.flow_tree.heading(column, text=text)
            self.flow_tree.column(column, width=width, anchor="w", stretch=False)
        scroll = ttk.Scrollbar(flow_table, orient="horizontal", command=self.flow_tree.xview)
        self.flow_tree.configure(xscrollcommand=scroll.set)
        self.flow_tree.grid(row=0, column=0, sticky="nsew")
        scroll.grid(row=1, column=0, sticky="ew")
        ttk.Label(tab, text="流程来自动作目录；复合动作、保持时间、变化率和左右符号以冻结的 P00/试验方案为准。"
                            "预览不会写入控制页或发布命令。",
                  style="Muted.Panel.TLabel", wraplength=510, justify="left").grid(
                      row=5, column=0, sticky="w", pady=(5, 3))
        ttk.Button(tab, text="返回试验信息",
                   command=lambda: self.notebook.select(self.trial_tab)).grid(
                       row=6, column=0, sticky="ew", pady=(5, 0))

    def _build_command_tab(self):
        tab = self.command_tab
        tab.columnconfigure(0, weight=1)
        warning = ("危险：本页可直接发布 /control/control_cmd（默认禁用）。\n"
                   "仅在安全水域、已接管控制权、完成 P00 标定且有独立应急停车时使用。")
        tk.Label(tab, text=warning, bg="#fff0f0", fg=COLORS["red"], wraplength=500,
                 justify="left", padx=6, pady=4).grid(row=0, column=0, sticky="ew", pady=(0, 4))
        command_header = ttk.Frame(tab, style="Panel.TFrame")
        command_header.grid(row=1, column=0, sticky="ew")
        ttk.Button(command_header, textvariable=self.trim.status,
                   command=lambda: self.notebook.select(self.trim)).pack(side="right")
        self.command_link_checkbox = ttk.Checkbutton(
            command_header, text="同步控制（右机跟随左机名义指令）", variable=self.command_linked,
            command=self._command_link_changed)
        self.command_link_checkbox.pack(side="left")
        limits = ttk.Frame(tab, style="Panel.TFrame")
        limits.grid(row=3, column=0, sticky="ew", pady=2)
        ttk.Label(limits, text="软件限幅", style="Panel.TLabel").pack(side="left", padx=(0, 12))
        ttk.Label(limits, text="油门 ≤ %", style="Panel.TLabel").pack(side="left")
        throttle_limit = ttk.Spinbox(limits, from_=0, to=100, width=5,
                                     textvariable=self.command_limits["throttle"],
                                     command=self._command_limits_changed)
        throttle_limit.pack(side="left", padx=(2, 14))
        ttk.Label(limits, text="方位角 ≤ °", style="Panel.TLabel").pack(side="left")
        angle_limit = ttk.Spinbox(limits, from_=0, to=180, width=5,
                                  textvariable=self.command_limits["angle"],
                                  command=self._command_limits_changed)
        angle_limit.pack(side="left", padx=2)
        for widget in (throttle_limit, angle_limit):
            widget.bind("<Return>", self._command_limits_changed)
            widget.bind("<FocusOut>", self._command_limits_changed)
        self.command_limit_widgets = (throttle_limit, angle_limit)
        self.command_scales = {"throttle": [], "angle": []}
        self._command_group(tab, 4, "port", "左推进器（同步时为主控）")
        self._command_group(tab, 5, "starboard", "右推进器（同步时跟随）")
        ttk.Label(tab, textvariable=self.command_summary, style="Panel.TLabel",
                  font=("TkDefaultFont", 11, "bold")).grid(row=6, column=0, sticky="w", pady=(2, 0))
        ttk.Label(tab, textvariable=self.command_status, style="Panel.TLabel").grid(
            row=7, column=0, sticky="w", pady=(0, 2))
        self.command_record_checkbox = ttk.Checkbutton(
            tab, text="开始采集后自动输出当前命令（10 Hz，强制记录 control_cmd）",
            variable=self.command_on_record, command=self._command_on_record_changed)
        self.command_record_checkbox.grid(row=8, column=0, sticky="w")
        self.metadata_widgets.append(self.command_record_checkbox)
        self.sequence_actuator_time_checkbox = ttk.Checkbutton(
            tab, text="航次换段使用执行器+时间（不使用定位运动反馈，恢复段不确认船已静止）",
            variable=self.sequence_actuator_time, command=self._sequence_actuator_time_changed)
        self.sequence_actuator_time_checkbox.grid(row=9, column=0, sticky="w")
        self.metadata_widgets.append(self.sequence_actuator_time_checkbox)
        self.sequence_record_checkbox = ttk.Checkbutton(
            tab, text="开始采集后执行所选航次序列（66 个动作，完成后自动保存）",
            variable=self.sequence_on_record, command=self._sequence_on_record_changed)
        self.sequence_record_checkbox.grid(row=10, column=0, sticky="w")
        self.metadata_widgets.append(self.sequence_record_checkbox)
        buttons = ttk.Frame(tab, style="Panel.TFrame")
        buttons.grid(row=11, column=0, sticky="ew", pady=(4, 0))
        buttons.columnconfigure(0, weight=1, uniform="actions")
        buttons.columnconfigure(1, weight=1, uniform="actions")
        self.command_toggle_button = ttk.Button(buttons, text="启用手动输出", style="Accent.TButton",
                                                command=self.toggle_command_output)
        self.command_toggle_button.grid(row=0, column=0, sticky="ew", padx=(0, 3))
        self.command_single_button = ttk.Button(buttons, text="发送一次控制命令（不自动归零）",
                                                command=self.send_command_once)
        self.command_single_button.grid(row=0, column=1, sticky="ew", padx=(3, 0))
        self.command_zero_button = ttk.Button(buttons, text="停止并发送零指令", style="Stop.TButton",
                                              command=self.stop_command_output, state="disabled")
        self.command_zero_button.grid(row=1, column=0, sticky="ew", padx=(0, 3), pady=(5, 0))
        self.emergency_button = ttk.Button(buttons, text="主动急停  0% → +180° → 70%",
                                           style="Stop.TButton", command=self.start_emergency_stop)
        self.emergency_button.grid(row=1, column=1, sticky="ew", padx=(3, 0), pady=(5, 0))
        ttk.Label(tab, text="侧推与传统舵角固定为 0。请按本船标定核对角度方向和配平后的目标角。",
                  style="Muted.Panel.TLabel", wraplength=500).grid(
                      row=12, column=0, sticky="w", pady=(3, 0))
        self._command_link_changed()

    def _command_on_record_changed(self):
        if not self.command_on_record.get():
            return
        self.sequence_on_record.set(False)
        self.topic_enabled[CONTROL_TOPIC] = True
        self.topic_tree.set(CONTROL_TOPIC, "record", "是")
        if self.connected:
            self.backend.subscribe(self._selected_topics())
        self.log("已预约录后自动输出；开始采集时将要求核对当前控制命令。", warning=True)

    def _sequence_on_record_changed(self):
        if not self.sequence_on_record.get():
            return
        action = self.vars["action_id"].get()
        try:
            if self.sequence_config is None:
                raise ValueError(self.sequence_config_error)
            if action not in SUPPORTED_SEQUENCE_ACTIONS:
                raise ValueError("该动作没有可用的自动序列，请先完成标定和执行验证")
            if self.vars["parameter_card_version"].get() \
                    != self.sequence_config["parameter_card_version"]:
                raise ValueError("试验信息参数卡版本与 sequence_params.json 不一致")
            sequence = self._checked_sequence(action)
        except ValueError as exc:
            self.sequence_on_record.set(False)
            messagebox.showerror("航次序列不可用", str(exc), parent=self.root)
            return
        self.command_on_record.set(False)
        self.topic_enabled[CONTROL_TOPIC] = True
        self.topic_tree.set(CONTROL_TOPIC, "record", "是")
        if self.connected:
            self.backend.subscribe(self._selected_topics())
        self.log("已预约航次序列：" + sequence_summary(sequence), warning=True)

    def _sequence_actuator_time_changed(self):
        if not self.sequence_actuator_time.get():
            return
        self.log("航次将按执行器反馈和时间换段；定位话题继续记录，但不判定船速、转艏率或静止。",
                 warning=True)
        if self.sequence_on_record.get():
            self._sequence_on_record_changed()

    def _command_group(self, parent, row, prefix, title):
        group = ttk.LabelFrame(parent, text=" " + title + " ", padding=4)
        group.grid(row=row, column=0, sticky="ew", pady=2)
        for index, (suffix, name, unit) in enumerate((("throttle", "油门", "%"),
                                                     ("angle", "方位角", "°"))):
            key = prefix + "_" + suffix
            limit = int(self.command_limits[suffix].get())
            minimum = 0 if suffix == "throttle" else -limit
            ttk.Label(group, text=name, style="Panel.TLabel", width=7).grid(
                row=index, column=0, sticky="w")
            scale = ttk.Scale(group, from_=minimum, to=limit, variable=self.command_vars[key],
                              command=lambda _value: self._command_changed())
            scale.grid(row=index, column=1, sticky="ew", padx=5)
            group.columnconfigure(1, weight=1)
            spin = ttk.Spinbox(group, from_=minimum, to=limit, increment=1, width=7,
                               textvariable=self.command_vars[key], command=self._command_changed)
            spin.grid(row=index, column=2, padx=(3, 2))
            spin.bind("<Return>", lambda _event: self._command_changed())
            spin.bind("<FocusOut>", lambda _event: self._command_changed())
            ttk.Label(group, text=unit, style="Panel.TLabel").grid(row=index, column=3)
            self.command_scales[suffix].append((scale, spin))
            self.command_widgets.extend((scale, spin))
            if prefix == "starboard":
                self.starboard_command_widgets.extend((scale, spin))

    def _command_link_changed(self):
        linked = self.command_linked.get()
        for widget in self.starboard_command_widgets:
            widget.state(["disabled"] if linked else ["!disabled"])
        self._command_changed()

    def _command_limits_changed(self, _event=None):
        try:
            throttle_limit = int(self.command_limits["throttle"].get())
            angle_limit = int(self.command_limits["angle"].get())
            normalize_command(ZERO_COMMAND, throttle_limit, angle_limit)
        except (ValueError, NameError) as exc:
            self.command_status.set("限幅无效")
            if self.backend.command_publisher and self.backend.command_publisher.active:
                self.stop_command_output()
            self.log("控制限幅无效：" + str(exc), warning=True)
            return
        for suffix, limit in (("throttle", throttle_limit), ("angle", angle_limit)):
            minimum = 0 if suffix == "throttle" else -limit
            for scale, spin in self.command_scales[suffix]:
                scale.configure(from_=minimum, to=limit)
                spin.configure(from_=minimum, to=limit)
        self._command_changed()

    def _notebook_changed(self, _event=None):
        self.trim.refresh()
        self.field.refresh()

    def _field_context(self):
        return tuple(self.vars[key].get().strip() for key in ("output_root", "vessel_id"))

    def _field_changed(self, values):
        filename = "sequence_params_small_field.json" if values["enabled"] else "sequence_params.json"
        try:
            config = load_sequence_config(Path(__file__).with_name(filename))
        except ValueError as exc:
            self.sequence_config = None
            self.sequence_config_error = str(exc)
            raise
        self.sequence_config = config
        self.sequence_config_error = ""
        self.vars["parameter_card_version"].set(config["parameter_card_version"])
        self.sequence_actuator_time.set(config["transition_mode"] == "actuator_time")
        self.trim.refresh()
        self._action_changed()

    def _trim_context(self):
        return tuple(self.vars[key].get().strip() for key in
                     ("output_root", "vessel_id", "parameter_card_version"))

    def _trim_locked(self):
        publisher = self.backend.command_publisher
        return bool(self.busy or self.recorder or self.emergency_active or
                    (publisher and publisher.active))

    def _checked_sequence(self, action):
        self.trim.refresh()
        config = dict(self.sequence_config)
        config["transition_mode"] = ("actuator_time" if self.sequence_actuator_time.get()
                                     else "motion_feedback")
        sequence = build_trial_sequence(action, config, self.trim.degrees)
        limits = (self.command_limits["throttle"].get(), self.command_limits["angle"].get())
        for stage in sequence.stages:
            if "nominal_command" in stage:
                normalize_command(stage["nominal_command"], *limits)
            normalize_command(stage["command"], *limits)
        return sequence

    def _nominal_command(self):
        values = {key: variable.get() for key, variable in self.command_vars.items()}
        linked_values = apply_link(values, self.command_linked.get())
        return normalize_command(linked_values, self.command_limits["throttle"].get(),
                                 self.command_limits["angle"].get())

    def _show_target(self, nominal, command, source):
        note = ""
        if command != nominal:
            left = command["port_angle"] - nominal["port_angle"]
            right = command["starboard_angle"] - nominal["starboard_angle"]
            note = " · 配平 " + ("%+d°" % left if left == right
                               else "左 %+d° / 右 %+d°" % (left, right))
        elif self.trim.degrees:
            note = " · 未应用配平"
        self.trim.show_targets(nominal, command, source + note)
        self.command_summary.set("左：%d%% / %d°    右：%d%% / %d°%s" % (
            command["port_throttle"], command["port_angle"],
            command["starboard_throttle"], command["starboard_angle"], note))

    def _trim_note(self, command):
        if not self.trim.degrees:
            return ""
        nominal = self._nominal_command()
        if command == nominal:
            return "\n本次命令不应用直航配平。"
        return "\n双机名义角 %d°，配平左机 %+d° / 右机 %+d°，下发左 %d° / 右 %d°。" % (
            nominal["port_angle"], self.trim.angle, self.trim.starboard_angle,
            command["port_angle"], command["starboard_angle"])

    def _current_command(self):
        try:
            nominal = self._nominal_command()
            offset = self.trim.degrees if self.command_linked.get() else 0
            command = apply_straight_trim(nominal, offset)
            normalize_command(command, self.command_limits["throttle"].get(),
                              self.command_limits["angle"].get())
        except ValueError:
            self.trim.show_targets(None, None, "控制输入无效或配平后超出限幅")
            self.command_summary.set("控制输入无效或配平后超出限幅")
            raise
        self._show_target(nominal, command, "控制页设定")
        return command

    def _manual_trim_state(self, command):
        if not self.trim.degrees or not (command["port_throttle"] or command["starboard_throttle"]):
            return None
        return command != self._nominal_command()

    def _refresh_manual_preview(self):
        try:
            self._current_command()
        except ValueError:
            pass  # The preview shows the error. Sending always checks again.

    def _command_changed(self):
        if self._command_update_guard or self.emergency_active or self._sequence_active():
            return
        self._command_update_guard = True
        try:
            if self.command_linked.get():
                self.command_vars["starboard_throttle"].set(self.command_vars["port_throttle"].get())
                self.command_vars["starboard_angle"].set(self.command_vars["port_angle"].get())
            command = self._current_command()
            if self.backend.command_publisher and self.backend.command_publisher.active:
                # Crossing the trim boundary at power could reverse the direction
                # of a small manual angle change. Use the normal invalid-input stop.
                applied = self._manual_trim_state(command)
                if (self._manual_trim_applied is not None and applied is not None
                        and self._manual_trim_applied != applied):
                    raise ValueError("带推力时不可切换配平适用范围，请核对目标角后重新启用")
                self.backend.update_command(command)
                self._manual_trim_applied = applied
                self.command_status.set(
                    "录后自动输出中 · 10 Hz" if self.command_output_automatic else "手动输出中 · 10 Hz")
        except (ValueError, RecorderError) as exc:
            self.command_status.set("输入无效 · 已停止")
            if self.backend.command_publisher and self.backend.command_publisher.active:
                self.stop_command_output()
            self.log("控制值未接受：" + str(exc), warning=True)
        finally:
            self._command_update_guard = False

    def _set_command_input_state(self, disabled):
        if disabled:
            if getattr(self, "_command_widget_states", {}):
                return
            self._command_widget_states = {}
            widgets = list(self.command_widgets) + list(self.command_limit_widgets) + [
                self.command_link_checkbox]
            for widget in widgets:
                self._command_widget_states[widget] = str(widget.cget("state"))
                widget.configure(state="disabled")
        else:
            for widget, state in getattr(self, "_command_widget_states", {}).items():
                widget.configure(state=state)
            self._command_widget_states = {}
            if self.command_linked.get():
                for widget in self.starboard_command_widgets:
                    widget.state(["disabled"])

    def _command_output_started(self, automatic=False):
        self.last_single_command = None
        self.trim.refresh()
        if not self._sequence_active():
            self._manual_trim_applied = self._manual_trim_state(self.backend.command_publisher.command)
        self.command_output_automatic = automatic
        self.command_status.set("录后自动输出中 · 10 Hz" if automatic else "手动输出中 · 10 Hz")
        self.command_toggle_button.configure(text="停用手动输出并归零")
        self.command_single_button.configure(state="disabled")
        self.command_zero_button.configure(state="normal")

    def _sequence_active(self):
        controller = self.backend.sequence_controller
        return controller is not None and controller.active

    def _set_command_display(self, command, nominal=None, source="系统指令"):
        nominal = nominal or command
        for key, value in nominal.items():
            self.command_vars[key].set(str(value))
        self._show_target(nominal, command, source)

    def _show_sequence_stage(self, controller):
        sequence = controller.sequence
        stage = sequence.stage
        source = "航次目标 · " + stage["name"]
        if sequence.transition_mode == "actuator_time":
            source += " · 执行器+时间"
            if stage["kind"] == "rest":
                source += " · 未确认船舶静止"
        self._set_command_display(stage["command"], stage.get("nominal_command"), source)

    def start_emergency_stop(self):
        if self.emergency_active or self.busy:
            return
        if not self.connected:
            self.connect_ros()
            if not self.connected:
                return
        try:
            # Hold the last target actually sent, not the nominal angle or a
            # future stage endpoint. Emergency commands never go through trim.
            publisher = self.backend.command_publisher
            current = (publisher.command if publisher and publisher.active
                       else self.last_single_command or self._nominal_command())
            limits = (self.command_limits["throttle"].get(), self.command_limits["angle"].get())
            initial = normalize_command(
                emergency_command(0, current["port_angle"], current["starboard_angle"]), *limits)
            normalize_command(emergency_command(70, 180), *limits)
        except ValueError as exc:
            messagebox.showerror("主动急停参数无效", str(exc), parent=self.root)
            return
        text = ("确认已取得唯一控制权，现场具备独立应急停车，且本船批准以下主动制动序列？\n\n"
                "1. 双机油门 0%，保持原方位，连续 5 帧；\n"
                "2. 双机方位指令 +180°，油门保持 0%；\n"
                "3. 左右实际 |方位角| 均 >150° 后，双机油门持续输出 70%。\n\n"
                "等待到位最多 10 秒；反馈异常时保持 0% / +180°。"
                "70% 不会自动停止，停止按钮将发送 5 帧全零指令。")
        if not messagebox.askokcancel("确认主动急停与 70% 制动推力", text, parent=self.root):
            return
        try:
            initial = self.backend.start_emergency(
                initial,
                on_error=lambda message: self.ui_queue.put(("command_error", message)),
                on_event=lambda kind, note: self.ui_queue.put((kind, note)))
        except RecorderError as exc:
            self.log(str(exc), warning=True)
            messagebox.showerror("主动急停启动失败", str(exc), parent=self.root)
            return
        self.emergency_active = True
        self.last_single_command = None
        self.trim.refresh()
        self.command_output_automatic = False
        self._set_command_input_state(True)
        self._set_command_display(initial)
        self.command_record_checkbox.configure(state="disabled")
        self.sequence_record_checkbox.configure(state="disabled")
        self.emergency_button.configure(state="disabled")
        self.command_toggle_button.configure(state="disabled")
        self.command_single_button.configure(state="disabled")
        self.command_zero_button.configure(state="normal")
        self.command_status.set("主动急停 · 双机 0% 保持原方位 · 等待 5 帧")
        self.log("主动急停已启动：0% → +180° → 双机 |角度| >150° → 70%。", warning=True)
        self._mark_control_event("emergency_stop_start", "双机0%五帧→双机+180°→双机实际|角度|>150°→70%")

    def _handle_emergency_event(self, kind, note):
        if not self.emergency_active:
            return
        if kind == "rotate":
            self._set_command_display(emergency_command(0, 180))
            self.command_status.set("主动急停 · 双机 0% / +180° · 等待实际角度到位")
        elif kind == "thrust":
            self._set_command_display(emergency_command(70, 180))
            self.command_status.set("主动急停 · 双机 70% / +180° · 持续制动")
        else:
            self._set_command_display(emergency_command(0, 180))
            self.emergency_active = False
            self._set_command_input_state(False)
            self.emergency_button.configure(state="normal")
            self.command_record_checkbox.configure(state="disabled" if self.recorder else "normal")
            self.sequence_record_checkbox.configure(state="disabled" if self.recorder else "normal")
            active = bool(self.backend.command_publisher and self.backend.command_publisher.active)
            self.command_toggle_button.configure(
                text="停用手动输出并归零" if active else "启用手动输出", state="normal")
            self.command_single_button.configure(state="disabled" if active else "normal")
            self.command_zero_button.configure(state="normal")
            self.command_status.set("主动急停中止 · 双机 0% / +180°")
        self.log(note, warning=True)
        self._mark_control_event("emergency_stop_" + kind, note)

    def toggle_command_output(self):
        if self.busy:
            self.log("采集正在启动或收尾，请等待当前操作完成。", warning=True)
            return
        if self.emergency_active:
            self.log("主动急停进行中，请使用停止并发送零指令。", warning=True)
            return
        if self.backend.command_publisher and self.backend.command_publisher.active:
            self.stop_command_output()
            return
        if not self.connected:
            self.connect_ros()
            if not self.connected:
                return
        try:
            self.trim.refresh()
            command = self._current_command()
        except ValueError as exc:
            messagebox.showerror("控制值无效", str(exc), parent=self.root)
            return
        text = ("确认已接管控制权且现场具备应急停车条件？\n\n"
                "左机油门 %d%%，方位 %d°\n右机油门 %d%%，方位 %d°\n\n"
                "将以 10 Hz 持续发布 /control/control_cmd。其他发布节点存在时会拒绝启动。") % (
                    command["port_throttle"], command["port_angle"],
                    command["starboard_throttle"], command["starboard_angle"])
        if not messagebox.askokcancel("确认启用手动推进控制", text + self._trim_note(command) + self._receiver_note(),
                                     parent=self.root):
            return
        decision = self.field_safety.evaluate(self.backend.snapshot())
        if decision["stop"]:
            messagebox.showerror("小场地启动检查", decision["reason"], parent=self.root)
            return
        try:
            self.backend.start_command(
                command, on_error=lambda message: self.ui_queue.put(("command_error", message)))
        except RecorderError as exc:
            self.log(str(exc), warning=True)
            messagebox.showerror("手动输出启动失败", str(exc), parent=self.root)
            return
        self._command_output_started()
        self.log("手动输出已启用：" + self.command_summary.get(), warning=True)
        self._mark_control_event("manual_control_enable")

    def send_command_once(self):
        if self.busy:
            self.log("采集正在启动或收尾，请等待当前操作完成。", warning=True)
            return
        if self.emergency_active:
            self.log("主动急停进行中，不能发送单帧命令。", warning=True)
            return
        if self.backend.command_publisher and self.backend.command_publisher.active:
            self.log("连续输出中不能发送单帧命令。", warning=True)
            return
        if not self.connected:
            self.connect_ros()
            if not self.connected:
                return
        try:
            self.trim.refresh()
            command = self._current_command()
        except ValueError as exc:
            messagebox.showerror("控制值无效", str(exc), parent=self.root)
            return
        text = ("确认只发送一帧控制命令？\n\n左机油门 %d%%，方位 %d°\n"
                "右机油门 %d%%，方位 %d°\n\n不启动连续输出，也不会自动归零。") % (
                    command["port_throttle"], command["port_angle"],
                    command["starboard_throttle"], command["starboard_angle"])
        if not messagebox.askokcancel("确认单帧控制命令", text + self._trim_note(command) + self._receiver_note(),
                                     parent=self.root):
            return
        try:
            self.backend.send_command_once(command)
        except RecorderError as exc:
            self.log(str(exc), warning=True)
            messagebox.showerror("单帧命令发送失败", str(exc), parent=self.root)
            return
        self.last_single_command = command
        self.command_status.set("单帧命令已发送 · 未启动连续输出 · 不自动归零")
        self.command_zero_button.configure(state="normal")
        self.log("单帧控制命令已发送：" + self.command_summary.get(), warning=True)
        self._mark_control_event("manual_control_single")

    def stop_command_output(self):
        was_active = bool(self.backend.command_publisher and self.backend.command_publisher.active)
        was_emergency = self.emergency_active
        had_publisher = self.backend.command_publisher is not None
        try:
            self.backend.stop_command()
        except RecorderError as exc:
            self.log(str(exc), warning=True)
            self.command_status.set("停止异常 · 请使用现场应急停车")
            return False
        self.emergency_active = False
        self.last_single_command = None
        self._manual_trim_applied = None
        self.trim.refresh()
        self.command_output_automatic = False
        self._set_command_input_state(False)
        self.emergency_button.configure(state="normal")
        self.command_record_checkbox.configure(state="disabled" if self.recorder else "normal")
        self.sequence_record_checkbox.configure(state="disabled" if self.recorder else "normal")
        self.command_status.set("连续输出禁用 · 已发送 5 帧零指令"
                                if self.backend.command_publisher else "连续输出禁用")
        self.command_toggle_button.configure(text="启用手动输出", state="normal")
        self.command_single_button.configure(state="normal")
        if self.backend.command_publisher:
            self.command_zero_button.configure(state="normal")
        self.log("连续输出已停止，零指令已发送。" if had_publisher else "连续输出尚未启用。")
        if was_emergency:
            self._mark_control_event("emergency_stop_cancel", "人工停止主动急停并发送5帧全零指令")
        if was_active:
            self._mark_control_event("manual_control_stop")
        return True

    def _mark_control_event(self, event_type, note=None):
        if self.recorder and not self.busy:
            try:
                self.recorder.mark(event_type, note or self.command_summary.get())
            except RecorderError as exc:
                self.log("控制事件记录失败：" + str(exc), warning=True)

    def _card(self, parent, row, column, label, key):
        card = ttk.Frame(parent, style="Card.TFrame", padding=(8, 4))
        card.grid(row=row, column=column, sticky="nsew", padx=3, pady=3)
        ttk.Label(card, text=label, style="CardName.TLabel").pack(anchor="w")
        ttk.Label(card, textvariable=self.telemetry[key], style="CardValue.TLabel").pack(anchor="w")

    def _build_right(self, parent):
        status = ttk.Frame(parent, style="Panel.TFrame", padding=7)
        status.pack(fill="x")
        for column in range(7):
            status.columnconfigure(column, weight=1)
        cards = [
            ("x (m)", "x_m"), ("y (m)", "y_m"), ("艏向 (deg)", "yaw_deg"),
            ("u (m/s)", "u_mps"), ("v (m/s)", "v_mps"), ("r (deg/s)", "r_degps"),
            ("驾驶模式", "driving_mode"),
            ("左油门实际 %", "port_thruster_throttle"), ("右油门实际 %", "starboard_thruster_throttle"),
            ("左方位 deg", "port_thruster_angle"), ("右方位 deg", "starboard_thruster_angle"),
            ("左转速 rpm", "port_thruster_rpm"), ("右转速 rpm", "starboard_thruster_rpm"),
            ("bag 文件", "bag_size"),
        ]
        for index, (label, key) in enumerate(cards):
            self._card(status, index // 7, index % 7, label, key)
        self.motion_chart = StripChart(parent, "船体运动（u/v: m/s，r: deg/s）", (
            ("u_mps", "u 纵荡", "#2474b5"), ("v_mps", "v 横荡", "#087f8c"),
            ("r_degps", "r 艏摇", "#c56b17")))
        self.motion_chart.pack(fill="both", expand=True, pady=(7, 0))
        self.angle_chart = StripChart(parent, "推进器实际方位角（deg）", (
            ("port_thruster_angle", "左机", "#2474b5"),
            ("starboard_thruster_angle", "右机", "#bd3f4b")))
        self.angle_chart.pack(fill="both", expand=True, pady=(7, 0))
        self.throttle_chart = StripChart(parent, "左右机油门：实际 vs 指令（%）", (
            ("port_thruster_throttle", "左实际", "#2474b5"),
            ("cmd_port_thruster_throttle", "左指令", "#8fb9d8"),
            ("starboard_thruster_throttle", "右实际", "#bd3f4b"),
            ("cmd_starboard_thruster_throttle", "右指令", "#e5a0a7")))
        self.throttle_chart.pack(fill="both", expand=True, pady=7)
        event_panel = ttk.LabelFrame(parent, text=" 关键事件（写入 bag 与 events.jsonl） ", padding=5)
        event_panel.pack(fill="x")
        self.event_buttons = []
        for index, (label, event_type) in enumerate(EVENTS):
            button = ttk.Button(event_panel, text=label,
                                command=lambda value=event_type: self.mark_event(value))
            button.grid(row=index // 5, column=index % 5, sticky="ew", padx=3, pady=3)
            event_panel.columnconfigure(index % 5, weight=1)
            self.event_buttons.append(button)
        ttk.Entry(event_panel, textvariable=self.event_note).grid(
            row=2, column=0, columnspan=4, sticky="ew", padx=3, pady=4)
        ttk.Label(event_panel, text="← 事件备注", style="Panel.TLabel").grid(row=2, column=4, sticky="w")
        self.log_text = tk.Text(parent, height=5, wrap="word", state="disabled",
                                bg="#102636", fg="#d7e8ef", relief="flat", padx=8, pady=6)
        self.log_text.pack(fill="x", pady=(7, 0))

    def _build_footer(self):
        footer = ttk.Frame(self.root, style="Panel.TFrame", padding=9)
        footer.pack(fill="x", padx=10, pady=(0, 9), side="bottom")
        self.start_button = ttk.Button(footer, text="● 开始采集", style="Accent.TButton",
                                       command=self.start_recording)
        self.start_button.pack(side="left", padx=(0, 5))
        self.stop_button = ttk.Button(footer, text="■ 结束并保存", style="Stop.TButton",
                                      command=self.stop_recording, state="disabled")
        self.stop_button.pack(side="left", padx=5)
        self.segment_button = ttk.Button(footer, text="＋ 新建子段", command=self.new_segment,
                                         state="disabled")
        self.segment_button.pack(side="left", padx=5)
        ttk.Label(footer, text="完成状态", style="Panel.TLabel").pack(side="left", padx=(12, 3))
        self.coverage_box = ttk.Combobox(footer, textvariable=self.coverage_label,
                                        values=list(COVERAGE.keys()), state="disabled", width=15)
        self.coverage_box.pack(side="left")
        ttk.Label(footer, textvariable=self.current_run, style="Panel.TLabel",
                  font=("TkDefaultFont", 10, "bold")).pack(side="left", padx=16)
        ttk.Label(footer, textvariable=self.current_segment, style="Panel.TLabel").pack(side="right")

    def _flow_profile_changed(self, _event=None):
        self._update_flow_preview()

    def _update_flow_preview(self):
        action = self.vars["action_id"].get()
        info = ACTIONS[action]
        profile = {key: variable.get() for key, variable in self.flow_profile_vars.items()}
        try:
            rows = build_action_flow(action, profile)
        except ValueError as exc:
            rows = build_action_flow(action)
            self.flow_status.set("P00 数值未应用：" + str(exc))
        else:
            self.flow_status.set("低档 0—20%、中档 20—50%、较高档 50—70%；其他留空项保留 P00，预览不会发令。")
        self.flow_title.set("%s · %s · 油门与舵角变化流程" % (action, info["split"]))
        self.flow_description.configure(state="normal")
        self.flow_description.delete("1.0", "end")
        self.flow_description.insert("1.0", info["description"])
        self.flow_description.configure(state="disabled")
        self.flow_tree.delete(*self.flow_tree.get_children())
        for step, throttle, angle, stage in rows:
            self.flow_tree.insert("", "end", values=(step, throttle, angle, stage))

    def _action_changed(self, show_preview=False):
        action = self.vars["action_id"].get()
        info = ACTIONS[action]
        if self.sequence_on_record.get() and action not in SUPPORTED_SEQUENCE_ACTIONS:
            self.sequence_on_record.set(False)
            self.log("该动作尚未开放自动序列，已取消录后航次执行。", warning=True)
        self.vars["split"].set(info["split"])
        self.vars["plan_cell_id"].set(default_plan_cell(action))
        self.action_description.configure(state="normal")
        self.action_description.delete("1.0", "end")
        self.action_description.insert("1.0", info["description"])
        self.action_description.configure(state="disabled")
        self._update_flow_preview()
        if show_preview:
            self.notebook.select(self.flow_tab)
        self.generate_run_id()

    def generate_run_id(self):
        try:
            self.vars["run_id"].set(make_run_id(
                self.vars["day_id"].get(), self.vars["session_id"].get(),
                self.vars["action_id"].get(), self.vars["repeat"].get()))
        except (ValueError, TypeError) as exc:
            self.log(str(exc), warning=True)

    def log(self, message, warning=False):
        stamp = datetime.now().strftime("%H:%M:%S")
        line = "%s  %s%s" % (stamp, "[注意] " if warning else "", message)
        self.log_text.configure(state="normal")
        self.log_text.insert("end", line + "\n")
        self.log_text.see("end")
        self.log_text.configure(state="disabled")
        self.log_lines.append(line)

    def _selected_topics(self):
        return normalize_topics([topic for topic, enabled in self.topic_enabled.items() if enabled])

    def connect_ros(self):
        if self.recorder or self.busy:
            return
        try:
            published = self.backend.connect()
            self.connected = True
            self.topic_types = published
            self.backend.subscribe(self._selected_topics())
            self.ros_status.set("ROS 已连接 · %d 个已发布话题" % len(published))
            for topic in self.topic_tree.get_children():
                self.topic_tree.set(topic, "type", published.get(topic, "未发布"))
            self.log("ROS 采集订阅已连接；手动控制输出仍保持禁用。")
        except (RecorderError, ValueError) as exc:
            self.connected = False
            self.ros_status.set("ROS 连接失败")
            self.log(str(exc), warning=True)
            messagebox.showerror("ROS 连接失败", str(exc), parent=self.root)

    def _toggle_topic(self, event=None):
        if self.recorder or self.busy:
            return
        selected = self.topic_tree.focus()
        if not selected:
            return
        if selected in CORE_TOPICS:
            self.log("核心话题不可取消。", warning=True)
            return
        if selected == CONTROL_TOPIC and (self.command_on_record.get() or self.sequence_on_record.get()):
            self.log("录后控制已预约，控制指令话题必须保持记录。", warning=True)
            return
        self.topic_enabled[selected] = not self.topic_enabled.get(selected, False)
        self.topic_tree.set(selected, "record", "是" if self.topic_enabled[selected] else "否")
        if self.connected:
            self.backend.subscribe(self._selected_topics())

    def add_topic(self):
        topic = self.new_topic.get().strip()
        try:
            normalize_topics([topic])
            if topic in CORE_TOPICS:
                raise ValueError("核心话题已固定记录")
            if topic not in self.topic_enabled:
                self.topic_enabled[topic] = True
                self.topic_tree.insert("", "end", iid=topic, text=topic,
                                       values=("是", self.topic_types.get(topic, "未发布"), "—", "0", "—"))
            else:
                self.topic_enabled[topic] = True
                self.topic_tree.set(topic, "record", "是")
            self.new_topic.set("")
            if self.connected:
                self.backend.subscribe(self._selected_topics())
        except ValueError as exc:
            messagebox.showerror("话题无效", str(exc), parent=self.root)

    def remove_topic(self):
        if self.recorder:
            return
        topic = self.topic_tree.focus()
        if not topic or topic in CORE_TOPICS:
            self.log("只能移除用户添加的可选话题。", warning=True)
            return
        if topic == CONTROL_TOPIC and (self.command_on_record.get() or self.sequence_on_record.get()):
            self.log("录后控制已预约，控制指令话题必须保持记录。", warning=True)
            return
        self.topic_enabled[topic] = False
        self.topic_tree.set(topic, "record", "否")
        if self.connected:
            self.backend.subscribe(self._selected_topics())

    def _collect_config(self):
        self.trim.refresh()
        if self.trim.degrees and self.trim.profile != self._trim_context():
            raise ValueError("当前输出的配平与船舶或参数卡不一致，请停止输出并重新核对标定")
        values = {key: variable.get() for key, variable in self.vars.items()}
        values["notes"] = self.notes_text.get("1.0", "end").strip()
        values["straight_trim"] = self.trim.metadata()
        values["control_receiver"] = self.backend.control_receiver
        values["small_field"] = self.field_safety.metadata()
        return normalize_trial(values)

    def _set_metadata_state(self, recording):
        if recording:
            self._widget_states = {}
            for widget in self.metadata_widgets + [self.generate_button, self.add_topic_button,
                                                   self.remove_topic_button]:
                self._widget_states[widget] = str(widget.cget("state"))
                widget.configure(state="disabled")
        else:
            for widget, state in getattr(self, "_widget_states", {}).items():
                widget.configure(state=state)
            self._widget_states = {}

    def start_recording(self):
        if self.recorder or self.busy:
            return
        auto_command = None
        auto_summary = ""
        sequence = None
        sequence_note = ""
        try:
            config = self._collect_config()
            topics = self._selected_topics()
            if not config["output_root"]:
                raise ValueError("数据根目录不能为空")
            if config["split"] == "test":
                if not messagebox.askokcancel("测试集冻结确认",
                        "该动作属于 test。确认模型、参数、输入序列和指标均已冻结，且不会用本 run 回调参数？",
                        parent=self.root):
                    return
            if not self.connected:
                self.backend.connect()
                self.connected = True
            if self.command_on_record.get() and self.sequence_on_record.get():
                raise RecorderError("录后固定命令与航次序列不能同时启用")
            if self.command_on_record.get():
                if self.backend.command_publisher and self.backend.command_publisher.active:
                    raise RecorderError("连续输出已启用；请先停止输出，或取消录后自动输出选项")
                auto_command = self._current_command()
                self.topic_enabled[CONTROL_TOPIC] = True
                self.topic_tree.set(CONTROL_TOPIC, "record", "是")
                topics = normalize_topics(topics + [CONTROL_TOPIC])
                others = self.backend.other_control_publishers()
                if others:
                    raise RecorderError(
                        "检测到其他节点正在发布 /control/control_cmd：%s。为避免多源争抢，已拒绝启动；"
                        "请先按现场规程停止其他控制源并确认接管。" % "、".join(others))
                auto_summary = self.command_summary.get() + self._trim_note(auto_command)
                text = ("确认已接管控制权且现场具备应急停车条件？\n\n%s\n\n"
                        "rosbag 和控制接收节点就绪后将以 10 Hz 持续发布 /control/control_cmd，"
                        "并将该话题记入同一 run。若控制启动失败，本次 run 将按中断收尾。") % auto_summary
                if not messagebox.askokcancel("确认录后自动推进控制", text + self._receiver_note(), parent=self.root):
                    return
            if self.sequence_on_record.get():
                if self.backend.command_publisher and self.backend.command_publisher.active:
                    raise RecorderError("连续输出已启用；请先停止输出，或取消航次序列选项")
                if self.sequence_config is None:
                    raise ValueError(self.sequence_config_error)
                if config["parameter_card_version"] != self.sequence_config["parameter_card_version"]:
                    raise ValueError("试验信息参数卡版本与 sequence_params.json 不一致")
                sequence = self._checked_sequence(config["action_id"])
                adjusted = config["straight_trim"]["adjusted_stages"] = []
                for index, stage in enumerate(sequence.stages):
                    if "nominal_command" in stage:
                        target = stage["command"]
                        record = {"index": index, "name": stage["name"],
                                  "nominal_deg": stage["nominal_command"]["port_angle"],
                                  "port_target_deg": target["port_angle"],
                                  "starboard_target_deg": target["starboard_angle"]}
                        if target["port_angle"] == target["starboard_angle"]:
                            record["target_deg"] = target["port_angle"]
                        adjusted.append(record)
                self.topic_enabled[CONTROL_TOPIC] = True
                self.topic_tree.set(CONTROL_TOPIC, "record", "是")
                topics = normalize_topics(topics + [CONTROL_TOPIC])
                others = self.backend.other_control_publishers()
                if others:
                    raise RecorderError(
                        "检测到其他节点正在发布 /control/control_cmd：%s。为避免多源争抢，已拒绝启动；"
                        "请先按现场规程停止其他控制源并确认接管。" % "、".join(others))
                sequence_note = sequence_summary(sequence)
                stage_lines = [
                    "%s：%s，最短 %.0f s，超时 %.0f s" % (
                        stage["name"], command_summary(stage["command"]), stage["min_duration_s"],
                        stage["timeout_s"]) for stage in sequence.stages]
                if len(stage_lines) > 10:
                    stage_lines = stage_lines[:6] + [
                        "…… 中间 %d 段略，完整序列见流程预览与参数文件 ……" % (
                            len(sequence.stages) - 10)] + stage_lines[-4:]
                details = "\n".join(stage_lines)
                text = ("确认已接管控制权、现场具备应急停车条件，且参数卡已完成 P00 审批？\n\n"
                        "%s\n\n%s\n\nrosbag 就绪后按实际反馈和稳定窗口逐段执行；"
                        "完成、中止或人工停止时发送 5 帧全零。正常完成自动保存为未评估，"
                        "异常自动保存为中断；保存结束后由人工选择下一动作。") % (
                            sequence_note, details)
                if not messagebox.askokcancel("确认执行航次控制序列", text + self._receiver_note(), parent=self.root):
                    return
            self.backend.subscribe(topics)
            decision = self.field_safety.evaluate(self.backend.snapshot())
            if decision["stop"]:
                raise RecorderError(decision["reason"] + "；已拒绝开始采集")
        except (RecorderError, ValueError) as exc:
            messagebox.showerror("无法开始采集", str(exc), parent=self.root)
            return
        self.busy = True
        self.receiver_entry.state(["disabled"])
        self.trim.refresh()
        if auto_command is not None or sequence is not None:
            self._set_command_input_state(True)
        self.start_button.configure(state="disabled")
        self.record_status.set("正在启动")
        self.ros_status.set("正在启动 rosbag…")
        self.log("准备创建 %s；不会覆盖已有目录。" % config["run_id"])
        def worker():
            try:
                recorder = self.backend.start_recording(config["output_root"], config, topics)
            except Exception as exc:
                self.ui_queue.put(("start_error", str(exc)))
                return
            if sequence is not None:
                try:
                    note = recorder.start_trial_sequence(
                        sequence,
                        on_error=lambda message: self.ui_queue.put(("command_error", message)),
                        on_event=lambda kind, event_note: self.ui_queue.put(
                            ("sequence_event", (kind, event_note))),
                        on_stopped=lambda manifest: self.ui_queue.put(("stopped", manifest)),
                        on_stop_error=lambda message: self.ui_queue.put(("stop_error", message)))
                except Exception as exc:
                    self.ui_queue.put(("auto_command_error", (recorder, str(exc))))
                    return
                self.ui_queue.put(("started", recorder))
                self.ui_queue.put(("sequence_started", note))
            elif auto_command is not None:
                try:
                    note = recorder.start_linked_command(
                        auto_command,
                        on_error=lambda message: self.ui_queue.put(("command_error", message)),
                        summary=auto_summary)
                except Exception as exc:
                    self.ui_queue.put(("auto_command_error", (recorder, str(exc))))
                    return
                self.ui_queue.put(("started", recorder))
                self.ui_queue.put(("auto_command_started", note))
            else:
                self.ui_queue.put(("started", recorder))
        threading.Thread(target=worker, daemon=True).start()

    def stop_recording(self):
        if not self.recorder or self.busy:
            return
        if not messagebox.askokcancel("结束本次采集", "将写入 run_end、正常关闭 rosbag 并计算校验值。确认结束？",
                                      parent=self.root):
            return
        if not self.stop_command_output():
            return
        recorder = self.recorder
        coverage = COVERAGE[self.coverage_label.get()]
        note = self.final_note.get() or self.event_note.get()
        self.busy = True
        self.stop_button.configure(state="disabled")
        self.segment_button.configure(state="disabled")
        for button in self.event_buttons:
            button.configure(state="disabled")
        self.ros_status.set("正在收尾并校验 bag，请勿断电…")
        def worker():
            try:
                manifest = recorder.stop(coverage, note)
                self.ui_queue.put(("stopped", manifest))
            except Exception as exc:
                self.ui_queue.put(("stop_error", str(exc)))
        threading.Thread(target=worker, daemon=True).start()

    def mark_event(self, event_type, note=None):
        if not self.recorder or self.busy:
            self.log("请先开始采集，再标记事件。", warning=True)
            return
        if note is None:
            note = self.event_note.get().strip()
        if event_type in ("manual_intervention", "abnormal_stop") and not note:
            messagebox.showwarning("需要备注", "人工干预或异常终止必须先在事件备注中说明原因。", parent=self.root)
            return
        if event_type == "custom" and not note:
            note = simpledialog.askstring("自定义事件", "事件名称与说明：", parent=self.root)
            if not note:
                return
        try:
            self.recorder.mark(event_type, note)
            self.log("事件已标记：%s%s" % (event_type, " / " + note if note else ""))
            self.event_note.set("")
        except RecorderError as exc:
            self.log(str(exc), warning=True)

    def new_segment(self):
        if not self.recorder or self.busy:
            return
        current = self.recorder.archive.manifest["run"]["plan_cell_id"]
        plan_cell = simpledialog.askstring("新建连续子段", "新子段 plan_cell_id：",
                                           initialvalue=current, parent=self.root)
        if not plan_cell:
            return
        try:
            segment = self.recorder.new_segment(plan_cell)
            self.current_segment.set(segment + " / " + plan_cell)
            self.log("已进入 %s / %s；run_id 与 split 保持不变。" % (segment, plan_cell))
        except (RecorderError, ValueError) as exc:
            messagebox.showerror("无法新建子段", str(exc), parent=self.root)

    def _poll(self):
        try:
            while True:
                kind, payload = self.ui_queue.get_nowait()
                if kind == "started":
                    self.busy = False
                    self.recorder = payload
                    self.current_run.set(payload.archive.manifest["run"]["run_id"])
                    run = payload.archive.manifest["run"]
                    self.current_segment.set(run["segment_id"] + " / " + run["plan_cell_id"])
                    self._set_metadata_state(True)
                    self.stop_button.configure(state="normal")
                    self.segment_button.configure(state="normal")
                    self.coverage_box.configure(state="readonly")
                    self.refresh_button.configure(state="disabled")
                    self.ros_status.set("● 正在采集 · " + str(payload.folder))
                    self.log("采集开始：" + str(payload.folder))
                elif kind == "sequence_started":
                    self._command_output_started(automatic=True)
                    controller = self.backend.sequence_controller
                    mode = ("执行器+时间" if controller
                            and controller.sequence.transition_mode == "actuator_time"
                            else "定位运动反馈")
                    self.command_status.set("航次序列执行中 · " + mode + " · 等待首段稳定")
                    if controller:
                        self._show_sequence_stage(controller)
                    self.log("航次序列已启动：" + payload, warning=True)
                elif kind == "sequence_event":
                    event_kind, note = payload
                    if event_kind == "cancel" and self.emergency_active:
                        self.log(note, warning=True)
                        continue
                    controller = self.backend.sequence_controller
                    if event_kind == "stage_start":
                        if controller:
                            self._show_sequence_stage(controller)
                        self.command_status.set(note)
                    else:
                        self.command_output_automatic = False
                        self._set_command_display(ZERO_COMMAND)
                        self._set_command_input_state(False)
                        self.command_toggle_button.configure(text="启用手动输出", state="normal")
                        self.command_single_button.configure(state="normal")
                        self.command_zero_button.configure(state="normal")
                        self.command_status.set(note)
                        if event_kind == "abort":
                            self.coverage_label.set("中断")
                            messagebox.showerror("航次序列已中止", note, parent=self.root)
                    self.log(note, warning=event_kind in ("abort", "cancel"))
                    if event_kind in ("complete", "abort"):
                        self.busy = True
                        self.stop_button.configure(state="disabled")
                        self.ros_status.set("航次序列已结束 · 正在自动保存，请等待…")
                elif kind == "auto_command_started":
                    self._set_command_input_state(False)
                    self._command_output_started(automatic=True)
                    try:
                        self.backend.subscribe(self._selected_topics())
                    except RecorderError as exc:
                        self.log("控制话题界面订阅刷新失败：" + str(exc), warning=True)
                    self.log("录后自动输出已启用：" + payload, warning=True)
                elif kind == "auto_command_error":
                    recorder, message = payload
                    self.busy = False
                    self._set_command_input_state(False)
                    self.command_output_automatic = False
                    active = bool(self.backend.command_publisher
                                  and self.backend.command_publisher.active)
                    self.command_status.set(
                        "自动输出停止异常 · 请使用现场应急停车" if active else "录后自动输出启动失败 · 已停止")
                    if active:
                        self.command_toggle_button.configure(text="停用手动输出并归零")
                        self.command_single_button.configure(state="disabled")
                    else:
                        self.command_toggle_button.configure(text="启用手动输出")
                        self.command_single_button.configure(state="normal")
                    if self.backend.command_publisher:
                        self.command_zero_button.configure(state="normal")
                    finalized = recorder.archive.manifest.get("status") in ("closed", "recorder_error")
                    if finalized:
                        self.recorder = None
                        self.current_run.set(recorder.archive.manifest["run"]["run_id"])
                        self._set_metadata_state(False)
                        self.start_button.configure(state="normal")
                        self.stop_button.configure(state="disabled")
                        self.segment_button.configure(state="disabled")
                        self.coverage_box.configure(state="disabled")
                        self.refresh_button.configure(state="normal")
                        self.ros_status.set("录后控制启动失败 · run 已中断保存")
                        self.vars["repeat"].set(str(int(self.vars["repeat"].get()) + 1))
                        self.generate_run_id()
                    else:
                        self.recorder = recorder
                        run = recorder.archive.manifest["run"]
                        self.current_run.set(run["run_id"])
                        self.current_segment.set(run["segment_id"] + " / " + run["plan_cell_id"])
                        self._set_metadata_state(True)
                        self.stop_button.configure(state="normal")
                        self.segment_button.configure(state="normal")
                        self.coverage_label.set("中断")
                        self.coverage_box.configure(state="disabled")
                        self.refresh_button.configure(state="disabled")
                        self.ros_status.set("录后控制启动失败 · 请结束并保存异常 run")
                    self.log(message, warning=True)
                    messagebox.showerror("录后自动输出失败", message, parent=self.root)
                elif kind == "start_error":
                    self.busy = False
                    self._set_command_input_state(False)
                    self._set_metadata_state(False)
                    self.start_button.configure(state="normal")
                    self.ros_status.set("启动失败")
                    self.log(payload, warning=True)
                    messagebox.showerror("采集启动失败", payload, parent=self.root)
                elif kind == "stopped":
                    self.busy = False
                    self.recorder = None
                    self._set_metadata_state(False)
                    self.start_button.configure(state="normal")
                    self.stop_button.configure(state="disabled")
                    self.segment_button.configure(state="disabled")
                    self.coverage_box.configure(state="disabled")
                    self.refresh_button.configure(state="normal")
                    self.ros_status.set("采集已关闭 · " + payload["status"])
                    self.log("已保存 %s 个 bag；覆盖状态=%s。请运行 audit.py 复核。" %
                             (len(payload["bag_files"]), payload["coverage_status"]))
                    self.vars["repeat"].set(str(int(self.vars["repeat"].get()) + 1))
                    self.generate_run_id()
                elif kind == "stop_error":
                    self.busy = False
                    self.stop_button.configure(state="normal")
                    self.segment_button.configure(state="normal")
                    for button in self.event_buttons:
                        button.configure(state="normal")
                    self.ros_status.set("收尾失败 · 请检查日志")
                    self.log(payload, warning=True)
                    messagebox.showerror("收尾失败", payload, parent=self.root)
                elif kind in ("rotate", "thrust", "aborted", "error"):
                    self._handle_emergency_event(kind, payload)
                elif kind == "command_error":
                    self.stop_command_output()
                    self._mark_control_event("manual_control_error", payload)
                    self.command_status.set("发布异常 · 请使用现场应急停车")
                    self.log(payload, warning=True)
                    messagebox.showerror("控制发布异常", payload, parent=self.root)
        except queue.Empty:
            pass
        if self.recorder and not self.busy and self.recorder.process.poll() is not None:
            if not getattr(self, "recorder_exit_notified", False):
                self.recorder_exit_notified = True
                self.coverage_label.set("中断")
                self.ros_status.set("rosbag 意外退出 · 请结束并保留异常记录")
                self.log("rosbag 已意外退出；请检查 rosbag_record.log，并点击“结束并保存”完成异常收尾。", warning=True)
        elif self.recorder and self.recorder.process.poll() is None:
            self.recorder_exit_notified = False
        self.trim.refresh()
        self.receiver_entry.state(["disabled"] if self._trim_locked() else ["!disabled"])
        if self.connected:
            snapshot = self.backend.snapshot()
            self._update_telemetry(snapshot)
            decision = self.field.update_telemetry(snapshot)
            publisher = self.backend.command_publisher
            if decision["stop"] and (self._sequence_active() or (publisher and publisher.active)):
                if not getattr(self, "_field_stop_notified", False):
                    self._field_stop_notified = True
                    self.stop_command_output()
                    self._mark_control_event("field_stop", decision["reason"])
                    self.command_status.set(decision["reason"])
                    self.log(decision["reason"], warning=True)
            elif not decision["stop"]:
                self._field_stop_notified = False
        self.root.after(250, self._poll)

    def _update_telemetry(self, snapshot):
        self.trim.update_telemetry(snapshot, float((self.sequence_config or {}).get(
            "feedback_max_age_s", 0.5)))
        latest = dict(snapshot["latest"])
        if "yaw_rad" in latest:
            latest["yaw_deg"] = latest["yaw_rad"] * 180.0 / 3.141592653589793
        if "r_radps" in latest:
            latest["r_degps"] = latest["r_radps"] * 180.0 / 3.141592653589793
        history = []
        for stamp, values in snapshot["history"]:
            item = dict(values)
            if "r_radps" in item:
                item["r_degps"] = item["r_radps"] * 180.0 / 3.141592653589793
            history.append((stamp, item))
        for key, variable in self.telemetry.items():
            if key == "bag_size":
                if self.recorder:
                    files = list(self.recorder.folder.glob("raw_*.bag*"))
                    sizes = []
                    for path in files:
                        try:
                            sizes.append(path.stat().st_size)
                        except FileNotFoundError:
                            continue
                    variable.set("%d / %.1f MiB" % (len(files), sum(sizes) / (1024 * 1024)))
                continue
            if key == "driving_mode" and key in latest:
                variable.set(DRIVING_MODES.get(int(latest[key]), str(int(latest[key]))))
            elif key in latest:
                variable.set("%.3f" % latest[key] if isinstance(latest[key], float) else str(latest[key]))
        stats = snapshot["topics"]
        for topic in self.topic_tree.get_children():
            if topic not in stats:
                continue
            stat = stats[topic]
            self.topic_tree.set(topic, "type", stat["type"])
            self.topic_tree.set(topic, "hz", "%.1f" % stat["hz"] if stat["count"] else "0.0")
            self.topic_tree.set(topic, "count", str(stat["count"]))
            self.topic_tree.set(topic, "age", "%.1f" % stat["age_s"] if stat["age_s"] is not None else "—")
        self.motion_chart.redraw(history)
        self.angle_chart.redraw(history)
        self.throttle_chart.redraw(history)

    def on_close(self):
        if self.backend.command_publisher and not self.stop_command_output():
            messagebox.showwarning("控制停止异常", "控制发布线程未能正常停止，请使用现场应急停车并检查 ROS 连接。",
                                   parent=self.root)
            return
        if self.recorder or self.busy:
            messagebox.showwarning("采集尚未结束", "请先点击“结束并保存”，等待 rosbag 正常收尾后再退出。",
                                   parent=self.root)
            return
        self.backend.close()
        self.root.destroy()


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", help="default run output root")
    parser.add_argument("--ros-master", help="set ROS_MASTER_URI, e.g. http://127.0.0.1:11311")
    parser.add_argument("--sequence-config", help="trial sequence JSON; defaults to sequence_params.json")
    args = parser.parse_args(argv)
    if args.ros_master:
        os.environ["ROS_MASTER_URI"] = args.ros_master
    root = tk.Tk()
    app = TrialApp(root, output_root=args.output, sequence_config_path=args.sequence_config)
    root.mainloop()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
