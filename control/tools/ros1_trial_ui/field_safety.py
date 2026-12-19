import math
from pathlib import Path

from archive import atomic_json
from trial_plan import CORE_TOPICS


DEFAULT_FIELD_CONFIG = {
    "enabled": False,
    "map_version": "MeiHuXian_1.1.3",
    "center_x": 0.0,
    "center_y": 0.0,
    "width_m": 400.0,
    "height_m": 400.0,
    "warning_margin_m": 30.0,
    "stop_distance_m": 200.0,
    "max_speed_mps": 2.0,
    "position_offset_x": 0.0,
    "position_offset_y": 0.0,
    "feedback_max_age_s": 0.5,
}


def field_profile_path(output_root):
    if not str(output_root).strip():
        raise ValueError("请先设置数据根目录")
    return Path(output_root).expanduser() / "small_field.json"


def normalize_field_config(values):
    config = dict(DEFAULT_FIELD_CONFIG)
    config.update(values or {})
    config["enabled"] = bool(config["enabled"])
    for key in ("center_x", "center_y", "width_m", "height_m", "warning_margin_m",
                "stop_distance_m", "max_speed_mps", "position_offset_x",
                "position_offset_y", "feedback_max_age_s"):
        try:
            config[key] = float(config[key])
        except (TypeError, ValueError):
            raise ValueError("小场地参数必须为数值：" + key)
        if not math.isfinite(config[key]):
            raise ValueError("小场地参数必须为有限数值：" + key)
    for key in ("width_m", "height_m", "stop_distance_m", "max_speed_mps",
                "feedback_max_age_s"):
        if config[key] <= 0:
            raise ValueError("小场地参数必须大于 0：" + key)
    if config["warning_margin_m"] < 0:
        raise ValueError("预警余量不能小于 0")
    if config["warning_margin_m"] >= min(config["width_m"], config["height_m"]) / 2:
        raise ValueError("预警余量必须小于场地半宽和半高")
    if config["map_version"] != DEFAULT_FIELD_CONFIG["map_version"]:
        raise ValueError("不支持的小场地地图版本：" + str(config["map_version"]))
    return config


def load_field_profile(output_root, vessel_id):
    path = field_profile_path(output_root)
    try:
        import json
        data = json.loads(path.read_text(encoding="utf-8"))
    except FileNotFoundError:
        return dict(DEFAULT_FIELD_CONFIG, vessel_id=vessel_id)
    if data.get("schema_version") != 1 or not isinstance(data.get("profiles"), dict):
        raise ValueError("small_field.json 格式或版本错误")
    values = data["profiles"].get(vessel_id, {})
    return normalize_field_config(dict(values, enabled=False, vessel_id=vessel_id))


def save_field_profile(output_root, vessel_id, values):
    if not vessel_id:
        raise ValueError("请先填写船舶标识")
    import json
    path = field_profile_path(output_root)
    try:
        data = json.loads(path.read_text(encoding="utf-8"))
    except FileNotFoundError:
        data = {"schema_version": 1, "profiles": {}}
    config = normalize_field_config(values)
    config.pop("enabled", None)
    config["vessel_id"] = vessel_id
    data["profiles"][vessel_id] = config
    path.parent.mkdir(parents=True, exist_ok=True)
    atomic_json(path, data)


def rectangle_distance(config, x, y):
    dx = config["width_m"] / 2 - abs(x - config["center_x"])
    dy = config["height_m"] / 2 - abs(y - config["center_y"])
    if dx >= 0 and dy >= 0:
        return min(dx, dy)
    return -math.hypot(min(dx, 0), min(dy, 0))


class FieldSafety:
    def __init__(self, values=None):
        self.configure(values or DEFAULT_FIELD_CONFIG)

    @property
    def enabled(self):
        return self.config["enabled"]

    def configure(self, values):
        self.config = normalize_field_config(values)

    def metadata(self):
        return dict(self.config)

    def evaluate(self, snapshot):
        if not self.enabled:
            return {"level": "disabled", "stop": False, "reason": "小场地保护关闭"}
        latest = snapshot.get("latest", {})
        age = snapshot.get("topics", {}).get(CORE_TOPICS[0], {}).get("age_s")
        if age is None or not math.isfinite(age) or not 0 <= age <= self.config["feedback_max_age_s"]:
            return {"level": "stop", "stop": True, "reason": "小场地保护：定位缺失或超龄"}
        try:
            x = float(latest["x_m"]) + self.config["position_offset_x"]
            y = float(latest["y_m"]) + self.config["position_offset_y"]
            yaw = float(latest["yaw_rad"])
            u = float(latest["u_mps"])
            v = float(latest["v_mps"])
        except (KeyError, TypeError, ValueError):
            return {"level": "stop", "stop": True, "reason": "小场地保护：位置、艏向或速度字段无效"}
        if not all(math.isfinite(value) for value in (x, y, yaw, u, v)):
            return {"level": "stop", "stop": True, "reason": "小场地保护：位置、艏向或速度字段无效"}
        speed = math.hypot(u, v)
        distance = rectangle_distance(self.config, x, y)
        stop_x = x + math.cos(yaw) * self.config["stop_distance_m"]
        stop_y = y + math.sin(yaw) * self.config["stop_distance_m"]
        stop_distance = rectangle_distance(self.config, stop_x, stop_y)
        result = {
            "level": "ok", "stop": False, "reason": "场地内",
            "x": x, "y": y, "speed_mps": speed,
            "distance_to_boundary_m": distance,
            "predicted_stop_x": stop_x, "predicted_stop_y": stop_y,
            "predicted_stop_distance_m": stop_distance,
        }
        if distance < 0:
            result.update(level="stop", stop=True, reason="小场地保护：船位已越界")
        elif speed > self.config["max_speed_mps"]:
            result.update(level="stop", stop=True,
                          reason="小场地保护：船速 %.2f m/s 超过限值 %.2f m/s" % (
                              speed, self.config["max_speed_mps"]))
        elif speed > 0.1 and stop_distance < 0:
            result.update(level="stop", stop=True,
                          reason="小场地保护：按当前艏向和停止距离将越界")
        elif distance <= self.config["warning_margin_m"] or stop_distance <= self.config["warning_margin_m"]:
            result.update(level="warning", reason="接近场地边界或停止余量不足")
        return result
