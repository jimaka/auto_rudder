import json
import math
import tkinter as tk
from pathlib import Path
from tkinter import messagebox, ttk

from field_safety import (DEFAULT_FIELD_CONFIG, load_field_profile, normalize_field_config,
                          save_field_profile)


class FieldMap:
    def __init__(self, data):
        if data.get("schema_version") != 1 or not data.get("map_version"):
            raise ValueError("小场地地图格式或版本错误")
        self.data = data

    @classmethod
    def load_default(cls):
        path = Path(__file__).with_name("maps") / "meihuxian_1.1.3.json"
        return cls(json.loads(path.read_text(encoding="utf-8")))

    @property
    def version(self):
        return self.data["map_version"]


class FieldPanel(ttk.Frame):
    def __init__(self, parent, field_map, safety, context, locked, on_change):
        super().__init__(parent, style="Panel.TFrame", padding=7)
        self.field_map = field_map
        self.safety = safety
        self.context = context
        self.locked = locked
        self.on_change = on_change
        self.profile = None
        self.snapshot = None
        self.trail = []
        self.draft_enabled = tk.BooleanVar(value=False)
        self.status = tk.StringVar(value="小场地保护关闭")
        self.map_status = tk.StringVar(value=field_map.version + " · 地图仅供场地参考")
        self.draft = {key: tk.StringVar(value=str(DEFAULT_FIELD_CONFIG[key])) for key in (
            "center_x", "center_y", "width_m", "height_m", "warning_margin_m",
            "stop_distance_m", "max_speed_mps", "position_offset_x", "position_offset_y")}
        self.widgets = []
        self._build()
        self.refresh()

    def _entry(self, parent, row, key, label):
        ttk.Label(parent, text=label, style="Panel.TLabel").grid(
            row=row, column=0, sticky="w", pady=2)
        widget = ttk.Entry(parent, textvariable=self.draft[key], width=14)
        widget.grid(row=row, column=1, sticky="ew", pady=2)
        self.widgets.append(widget)

    def _build(self):
        config = ttk.LabelFrame(self, text=" 小场地范围与安全参数 ", padding=6)
        config.pack(fill="x")
        config.columnconfigure(1, weight=1)
        labels = (
            ("center_x", "中心 X / m"), ("center_y", "中心 Y / m"),
            ("width_m", "东西宽度 / m"), ("height_m", "南北高度 / m"),
            ("warning_margin_m", "预警余量 / m"), ("stop_distance_m", "停止距离 / m"),
            ("max_speed_mps", "最大船速 / m/s"), ("position_offset_x", "船位偏移 X / m"),
            ("position_offset_y", "船位偏移 Y / m"),
        )
        for row, (key, label) in enumerate(labels):
            self._entry(config, row, key, label)
        self.center_button = ttk.Button(config, text="以当前船位为中心", command=self.center_current)
        self.center_button.grid(row=len(labels), column=0, sticky="ew", pady=(5, 2))
        self.save_button = ttk.Button(config, text="保存并应用", command=self.save)
        self.save_button.grid(row=len(labels), column=1, sticky="ew", pady=(5, 2))
        self.enable_check = ttk.Checkbutton(
            config, text="本次启用小场地保护", variable=self.draft_enabled)
        self.enable_check.grid(row=len(labels) + 1, column=0, columnspan=2,
                               sticky="w", pady=(3, 2))
        self.widgets.extend([self.center_button, self.save_button, self.enable_check])
        ttk.Label(self, textvariable=self.map_status, style="Muted.Panel.TLabel",
                  wraplength=500).pack(anchor="w", pady=(5, 2))
        ttk.Label(self, textvariable=self.status, style="Panel.TLabel",
                  wraplength=500).pack(anchor="w", pady=2)
        self.canvas = tk.Canvas(self, bg="#eaf5f8", highlightthickness=1,
                                highlightbackground="#9fbac2", height=350)
        self.canvas.pack(fill="both", expand=True, pady=(5, 0))
        self.canvas.bind("<Configure>", lambda _event: self.redraw())

    def _values(self):
        values = dict(DEFAULT_FIELD_CONFIG)
        values.update({key: variable.get().strip() for key, variable in self.draft.items()})
        values["enabled"] = self.draft_enabled.get()
        values["vessel_id"] = self.context()[1]
        return values

    def _set_draft(self, values):
        for key, variable in self.draft.items():
            variable.set("%g" % values[key])

    def refresh(self):
        context = self.context()
        if context == self.profile:
            self._refresh_lock()
            return
        self.profile = context
        try:
            values = load_field_profile(*context)
        except (ValueError, OSError, RuntimeError) as exc:
            self.status.set(str(exc))
            values = dict(DEFAULT_FIELD_CONFIG)
        self._set_draft(values)
        self.draft_enabled.set(False)
        self.safety.configure(values)
        self.trail.clear()
        self._refresh_lock()
        self.redraw()

    def _refresh_lock(self):
        state = "disabled" if self.locked() else "normal"
        for widget in self.widgets:
            widget.configure(state=state)

    def save(self):
        if self.locked():
            return
        try:
            values = self._values()
            self.on_change(values)
            self.safety.configure(values)
            save_field_profile(*self.profile, values)
        except (ValueError, OSError, RuntimeError) as exc:
            messagebox.showerror("小场地配置未保存", str(exc), parent=self)
            return
        self.status.set("配置已保存；保护" + ("已启用" if values["enabled"] else "关闭"))
        self.redraw()

    def center_current(self):
        if self.locked() or not self.snapshot:
            self.status.set("等待有效船位")
            return
        decision = self.safety.evaluate(self.snapshot)
        if "x" not in decision:
            self.status.set(decision["reason"])
            return
        self.draft["center_x"].set("%.2f" % decision["x"])
        self.draft["center_y"].set("%.2f" % decision["y"])
        self.redraw()

    def _view(self):
        values = normalize_field_config(self._values())
        span_x = max(values["width_m"] / 2 + values["stop_distance_m"], 100.0)
        span_y = max(values["height_m"] / 2 + values["stop_distance_m"], 100.0)
        return values, span_x, span_y

    def _transform(self, x, y, values, span_x, span_y):
        width = max(self.canvas.winfo_width(), 100)
        height = max(self.canvas.winfo_height(), 100)
        scale = min(width / (2 * span_x), height / (2 * span_y))
        px = width / 2 + (x - values["center_x"]) * scale
        py = height / 2 - (y - values["center_y"]) * scale
        return px, py

    def _line(self, points, values, span_x, span_y, **kwargs):
        coordinates = []
        for x, y in points:
            coordinates.extend(self._transform(x, y, values, span_x, span_y))
        if len(coordinates) >= 4:
            self.canvas.create_line(*coordinates, **kwargs)

    def redraw(self):
        if not hasattr(self, "canvas"):
            return
        try:
            values, span_x, span_y = self._view()
        except ValueError:
            return
        self.canvas.delete("all")
        for group in self.field_map.data.get("zones", []):
            self._line(group["points"] + group["points"][:1], values, span_x, span_y,
                       fill="#83b98a", dash=(3, 3), width=1)
        for group in self.field_map.data.get("boundaries", []):
            self._line(group["points"][::2], values, span_x, span_y,
                       fill="#4d8296", width=1)
        for group in self.field_map.data.get("obstacles", []):
            self._line(group["points"], values, span_x, span_y,
                       fill="#9b6b43", width=2)
        half_w, half_h = values["width_m"] / 2, values["height_m"] / 2
        cx, cy = values["center_x"], values["center_y"]
        rectangle = [(cx - half_w, cy - half_h), (cx + half_w, cy - half_h),
                     (cx + half_w, cy + half_h), (cx - half_w, cy + half_h),
                     (cx - half_w, cy - half_h)]
        self._line(rectangle, values, span_x, span_y, fill="#c62828", width=3)
        if len(self.trail) > 1:
            self._line(self.trail, values, span_x, span_y, fill="#5c6bc0", width=2)
        decision = self.safety.evaluate(self.snapshot or {})
        if "x" in decision:
            x, y = self._transform(decision["x"], decision["y"], values, span_x, span_y)
            self.canvas.create_oval(x - 6, y - 6, x + 6, y + 6,
                                    fill="#00695c", outline="white", width=2)
            sx, sy = self._transform(decision["predicted_stop_x"], decision["predicted_stop_y"],
                                     values, span_x, span_y)
            self.canvas.create_line(x, y, sx, sy, fill="#ef6c00", dash=(4, 3), width=2)
            self.canvas.create_oval(sx - 4, sy - 4, sx + 4, sy + 4,
                                    fill="#ef6c00", outline="")
        self.canvas.create_text(8, 8, anchor="nw", fill="#34515c",
                                text="红框=采集区 · 绿点=船位 · 橙点=预计停止点")

    def update_telemetry(self, snapshot):
        self.snapshot = snapshot
        decision = self.safety.evaluate(snapshot)
        if "x" in decision:
            point = (decision["x"], decision["y"])
            if not self.trail or math.dist(point, self.trail[-1]) >= 1.0:
                self.trail.append(point)
                del self.trail[:-120]
        detail = decision["reason"]
        if "distance_to_boundary_m" in decision:
            detail += " · 边界 %.1f m · 船速 %.2f m/s" % (
                decision["distance_to_boundary_m"], decision["speed_mps"])
        self.status.set(detail)
        self._refresh_lock()
        self.redraw()
        return decision
