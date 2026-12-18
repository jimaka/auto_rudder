"""Straight-ahead calibration. This tab never publishes a control command."""
import math
import time
import tkinter as tk
from tkinter import messagebox, ttk

from command_control import CONTROL_TOPIC
from straight_trim import (FORWARD_ANGLE_DEG, MAX_TRIM_DEG, load_trim_profile, parse_trim,
                           save_trim_profile)
from trial_plan import CORE_TOPICS
from trim_statistics import TrimStatistics


class TrimPanel(ttk.Frame):
    def __init__(self, parent, context, locked, on_change):
        super().__init__(parent, style="Panel.TFrame", padding=9)
        self.context = context
        self.locked = locked
        self.on_change = on_change
        self.profile = None
        self.angle = self.starboard_angle = 0
        self.linked = True
        self.enabled = False
        self._editing_locked = None
        self.draft_angle = tk.StringVar(value="0")
        self.draft_starboard = tk.StringVar(value="0")
        self.draft_linked = tk.BooleanVar(value=True)
        self.draft_enabled = tk.BooleanVar(value=False)
        self.status = tk.StringVar(value="直航配平关闭")
        self.scope = tk.StringVar()
        self.hint = tk.StringVar()
        self.preview = tk.StringVar()
        self.source = tk.StringVar()
        self.motion = tk.StringVar(value="纵向速度  — m/s")
        self.cells = {}
        self.statistics = TrimStatistics()
        self.instant_rate = tk.StringVar(value="—")
        self.mean_30 = tk.StringVar()
        self.mean_60 = tk.StringVar()
        self.heading_delta = tk.StringVar()
        self.elapsed = tk.StringVar()
        self.stats_status = tk.StringVar()
        self._build()
        for variable in (self.draft_angle, self.draft_starboard, self.draft_linked,
                         self.draft_enabled):
            variable.trace_add("write", self._preview)
        self._preview()
        self._show_statistics()

    def _build(self):
        heading = ttk.Frame(self, style="Panel.TFrame")
        heading.pack(fill="x")
        ttk.Label(heading, text="直航平衡角", font=("TkDefaultFont", 15, "bold"),
                  style="Panel.TLabel").pack(side="left")
        ttk.Label(heading, textvariable=self.status, style="CardValue.TLabel",
                  padding=(9, 4)).pack(side="right")
        ttk.Label(self, textvariable=self.scope, style="Muted.Panel.TLabel",
                  wraplength=640).pack(anchor="w", pady=(2, 5))

        config = ttk.Frame(self, padding=8)
        config.pack(fill="x")
        entry = ttk.Frame(config)
        entry.pack(fill="x")
        ttk.Label(entry, text="左机 (°)").pack(side="left")
        self.spin = ttk.Spinbox(entry, from_=-MAX_TRIM_DEG, to=MAX_TRIM_DEG, width=5,
                                textvariable=self.draft_angle, increment=1)
        self.spin.pack(side="left", padx=(5, 12))
        ttk.Label(entry, text="右机 (°)").pack(side="left")
        self.starboard_spin = ttk.Spinbox(entry, from_=-MAX_TRIM_DEG, to=MAX_TRIM_DEG, width=5,
                                          textvariable=self.draft_starboard, increment=1)
        self.starboard_spin.pack(side="left", padx=(5, 6))
        ttk.Label(entry, text="±%d° 整数" % MAX_TRIM_DEG).pack(side="left")
        self.check = ttk.Checkbutton(entry, text="本次启用配平", variable=self.draft_enabled)
        self.check.pack(side="right")
        self.link_check = ttk.Checkbutton(entry, text="左右配平同步", variable=self.draft_linked)
        self.link_check.pack(side="right", padx=8)
        actions = ttk.Frame(config)
        actions.pack(fill="x", pady=(7, 0))
        self.save_button = ttk.Button(actions, text="保存并应用", style="Accent.TButton",
                                      command=self.save)
        self.save_button.pack(side="left")
        self.reset_button = ttk.Button(actions, text="恢复默认", command=self.reset)
        self.reset_button.pack(side="left", padx=8)
        ttk.Label(actions, textvariable=self.preview).pack(side="right")
        self.editors = (self.spin, self.starboard_spin, self.link_check, self.check,
                        self.save_button, self.reset_button)
        ttk.Label(self, textvariable=self.hint, style="Muted.Panel.TLabel",
                  wraplength=650).pack(anchor="w", pady=(3, 6))

        self._section("方位角对照 (°)", self.source, self.motion)
        table = ttk.Frame(self, style="Card.TFrame", padding=(6, 5))
        table.pack(fill="x")
        for col, title in enumerate(("推进器", "名义角", "目标角", "指令回读", "实际反馈")):
            table.columnconfigure(col, weight=1, uniform="cell")
            ttk.Label(table, text=title, style="CardName.TLabel").grid(row=0, column=col)
        for row, (side, label) in enumerate((("port", "左机"), ("starboard", "右机")), 1):
            ttk.Label(table, text=label, style="CardName.TLabel").grid(row=row, column=0)
            for col, field in enumerate(("nominal", "target", "command", "actual"), 1):
                var = self.cells[side, field] = tk.StringVar(value="—")
                ttk.Label(table, textvariable=var, style="CardValue.TLabel").grid(
                    row=row, column=col, pady=(3, 0))

        self._section("直航统计", self.stats_status, self.elapsed)
        rates = ttk.Frame(self, style="Card.TFrame", padding=(6, 7))
        rates.pack(fill="x")
        for col, (title, var) in enumerate((("瞬时转艏率 (°/s)", self.instant_rate),
                                            ("30 秒均值 (°/s)", self.mean_30),
                                            ("60 秒均值 (°/s)", self.mean_60),
                                            ("累计艏向变化 (°)", self.heading_delta))):
            rates.columnconfigure(col, weight=1, uniform="rate")
            ttk.Label(rates, text=title, style="CardName.TLabel").grid(row=0, column=col)
            ttk.Label(rates, textvariable=var, style="CardValue.TLabel").grid(
                row=1, column=col, pady=(3, 0))
        controls = ttk.Frame(self, style="Panel.TFrame")
        controls.pack(fill="x", pady=6)
        self.start_button = ttk.Button(controls, text="开始标定", command=self.start_statistics,
                                       style="Accent.TButton")
        self.start_button.pack(side="left")
        self.stop_button = ttk.Button(controls, text="结束标定", command=self.stop_statistics)
        self.stop_button.pack(side="left", padx=8)
        self.reset_stats_button = ttk.Button(controls, text="重置统计", command=self.reset_statistics)
        self.reset_stats_button.pack(side="left")
        ttk.Label(controls, text="标定只做统计，不发令", style="Muted.Panel.TLabel").pack(side="right")
        ttk.Separator(self).pack(fill="x", pady=(2, 5))
        ttk.Label(self, style="Panel.TLabel", justify="left", wraplength=655,
                  text="控制页保持名义角同步。仅双机同步前进、油门大于 0、名义角在 ±%d° 内时应用。\n"
                       "手动、录后同步和 A、B、C、G01–G04 前进段适用。独立控制与急停保持原值。"
                       % FORWARD_ANGLE_DEG).pack(anchor="w")

    def _section(self, title, note, value):
        row = ttk.Frame(self, style="Panel.TFrame")
        row.pack(fill="x", pady=(6, 4))
        ttk.Label(row, text=title, style="Panel.TLabel",
                  font=("TkDefaultFont", 11, "bold")).pack(side="left")
        ttk.Label(row, textvariable=value, style="Panel.TLabel").pack(side="right")
        ttk.Label(row, textvariable=note, style="Muted.Panel.TLabel",
                  wraplength=365).pack(side="left", padx=10)

    @property
    def degrees(self):
        if not self.enabled or not (self.angle or self.starboard_angle):
            return 0
        return self.angle if self.linked else (self.angle, self.starboard_angle)

    def metadata(self):
        result = {"enabled": self.enabled, "linked": self.linked, "port_deg": self.angle,
                  "starboard_deg": self.starboard_angle}
        if self.linked:
            result["angle_deg"] = self.angle
        return result

    def _draft(self):
        linked = self.draft_linked.get()
        port = parse_trim(self.draft_angle.get())
        starboard = port if linked else parse_trim(self.draft_starboard.get())
        return port, starboard, linked, self.draft_enabled.get()

    def _preview(self, *_):
        linked = self.draft_linked.get()
        self.starboard_spin.state(["disabled"] if self._editing_locked or linked else ["!disabled"])
        if linked and self.draft_starboard.get() != self.draft_angle.get():
            self.draft_starboard.set(self.draft_angle.get())
        try:
            draft = self._draft()
        except ValueError as exc:
            self.preview.set(str(exc))
            return
        port, starboard, _, enabled = draft
        dirty = draft != (self.angle, self.starboard_angle, self.linked, self.enabled)
        self.preview.set("%s  ·  直航 0° → 左 %+d°   右 %+d°" % (
            "待保存" if dirty else "示例", port if enabled else 0, starboard if enabled else 0))

    def refresh(self):
        locked = self.locked()
        context = self.context()
        if locked == self._editing_locked and (locked or context == self.profile):
            return
        self._editing_locked = locked
        for widget in self.editors:
            widget.state(["disabled"] if locked else ["!disabled"])
        if locked:
            self.hint.set("采集或输出期间锁定配平设置，仍可开始、结束或重置统计。")
            return
        if context != self.profile:
            try:
                port, starboard, linked = load_trim_profile(*context)
                self.message = "配平按船舶和参数卡保存。重启后默认关闭，修改并应用配平会重置统计。"
            except (ValueError, OSError, RuntimeError) as exc:
                port, starboard, linked = 0, 0, True
                self.message = "读取标定失败，配平已关闭。%s" % exc
            self._commit(context, port, starboard, linked, False)
        self._preview()
        self.hint.set(self.message)

    def _commit(self, context, port, starboard, linked, enabled):
        if context != self.profile or (port, starboard, linked, enabled) != (
                self.angle, self.starboard_angle, self.linked, self.enabled):
            self.reset_statistics()
        self.profile = context
        self.angle, self.starboard_angle = port, starboard
        self.linked, self.enabled = linked, enabled
        self.scope.set("船舶  %s     ·     参数卡  %s" % (context[1] or "—", context[2] or "—"))
        offsets = "%+d°" % port if linked else "左 %+d°   右 %+d°" % (port, starboard)
        self.status.set("直航配平  " + offsets if enabled else "直航配平关闭")
        self.draft_linked.set(linked)
        self.draft_angle.set(str(port))
        self.draft_starboard.set(str(starboard))
        self.draft_enabled.set(enabled)
        self.on_change()

    def save(self):
        if self.locked() or self.context() != self.profile:
            self.refresh()
            return
        try:
            port, starboard, linked, enabled = self._draft()
            save_trim_profile(*self.profile, port, starboard, linked)
        except (ValueError, OSError, RuntimeError) as exc:
            messagebox.showerror("标定未保存", str(exc), parent=self)
            return
        self.message = "已保存至数据根目录下的 straight_trim.json。重启后配平默认关闭。"
        self._commit(self.profile, port, starboard, linked, enabled)
        self.hint.set(self.message)

    def reset(self):
        if not self.locked():
            self.draft_enabled.set(False)
            self.draft_linked.set(True)
            self.draft_angle.set("0")

    def start_statistics(self):
        self.statistics.start(time.monotonic())
        self._show_statistics()

    def stop_statistics(self):
        self.statistics.stop()
        self._show_statistics()

    def reset_statistics(self):
        self.statistics.reset()
        self._show_statistics()

    def _show_statistics(self):
        stats = self.statistics
        self.start_button.state(["disabled"] if stats.active else ["!disabled"])
        self.stop_button.state(["!disabled"] if stats.active else ["disabled"])
        self.stats_status.set(stats.status or "统计中")
        self.elapsed.set("已统计 %.1f 秒" % stats.elapsed_s)
        for var, number in ((self.mean_30, stats.mean_30_degps),
                            (self.mean_60, stats.mean_60_degps),
                            (self.heading_delta, stats.heading_delta_deg)):
            var.set("—" if number is None else "%+.3f" % number)

    def show_targets(self, nominal, target, source):
        self.source.set(source)
        for side in ("port", "starboard"):
            for field, command in (("nominal", nominal), ("target", target)):
                self.cells[side, field].set(str(command[side + "_angle"]) if command else "—")

    def update_telemetry(self, snapshot, max_age):
        def value(topic, key, scale=1, fmt="%.2f"):
            age = snapshot["topics"].get(topic, {}).get("age_s")
            raw = snapshot["latest"].get(key)
            if age is None or not 0 <= age <= max_age or raw is None or not math.isfinite(raw):
                return "—"
            return fmt % (raw * scale)

        pose, feedback = CORE_TOPICS
        for side in ("port", "starboard"):
            key = side + "_thruster_angle"
            self.cells[side, "actual"].set(value(feedback, key))
            self.cells[side, "command"].set(value(CONTROL_TOPIC, "cmd_" + key))
        self.motion.set("纵向速度  %s m/s" % value(pose, "u_mps"))
        self.instant_rate.set(value(pose, "r_radps", 180.0 / math.pi, "%+.3f"))
        if self.statistics.active:
            self.statistics.update(snapshot, max_age)
            self._show_statistics()
