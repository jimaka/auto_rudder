"""Per-thruster forward trim in ControlCmd degrees. Never change measured angles."""
import json
from pathlib import Path
import re

from archive import atomic_json
from command_control import normalize_command


# The G01/G02 calibration scan covers ±10°. The largest ordinary A/B/C
# forward manoeuvre in the trial catalog is ±50°.
MAX_TRIM_DEG = 10
FORWARD_ANGLE_DEG = 50


def parse_trim(value):
    text = str(value).strip()
    if not re.fullmatch(r"[+-]?[0-9]+", text) or abs(int(text)) > MAX_TRIM_DEG:
        raise ValueError("每台推进器的配平角须为 ±%d° 内的整数" % MAX_TRIM_DEG)
    return int(text)


def parse_trim_pair(value):
    """Expand a common offset or validate a (port, starboard) pair."""
    if isinstance(value, tuple):
        if len(value) != 2:
            raise ValueError("双机配平须分别提供左机和右机的角度")
        return parse_trim(value[0]), parse_trim(value[1])
    common = parse_trim(value)
    return common, common


def apply_straight_trim(command, trim_deg):
    """Take an absolute nominal command, return a new, once-adjusted target."""
    port, starboard = parse_trim_pair(trim_deg)
    target = normalize_command(command)
    if (target["port_throttle"] == target["starboard_throttle"] > 0
            and target["port_angle"] == target["starboard_angle"]
            and abs(target["port_angle"]) <= FORWARD_ANGLE_DEG):
        target["port_angle"] += port
        target["starboard_angle"] += starboard
    return target


def trim_file(output_root):
    if not str(output_root).strip():
        raise ValueError("请先设置数据根目录")
    return Path(output_root).expanduser() / "straight_trim.json"


def _profile(port_deg, starboard_deg, linked):
    port, starboard = parse_trim_pair((port_deg, starboard_deg))
    if not isinstance(linked, bool):
        raise ValueError("配平同步标志须为布尔值")
    if linked and port != starboard:
        raise ValueError("同步配平时左右机角度须一致")
    return {"port_deg": port, "starboard_deg": starboard, "linked": linked}


def _read_profiles(path):
    try:
        data = json.loads(path.read_text(encoding="utf-8"))
    except FileNotFoundError:
        return {}
    if not isinstance(data, dict) or type(data.get("schema_version")) is not int \
            or data["schema_version"] not in (1, 2) \
            or not isinstance(data.get("profiles"), dict) \
            or not all(isinstance(cards, dict) for cards in data["profiles"].values()):
        raise ValueError("straight_trim.json 格式或版本错误")
    # Upgrade old common angles in memory. Reading calibration must never write
    # a file or restore a previous session's enabled state.
    for cards in data["profiles"].values():
        for card, item in cards.items():
            if data["schema_version"] == 1:
                cards[card] = _profile(item, item, True)
            elif isinstance(item, dict):
                cards[card] = _profile(item.get("port_deg"), item.get("starboard_deg"),
                                       item.get("linked"))
            else:
                raise ValueError("straight_trim.json 双机配平记录格式错误")
    return data["profiles"]


def load_trim_profile(output_root, vessel_id, card):
    profiles = _read_profiles(trim_file(output_root))
    entry = profiles.get(vessel_id, {}).get(card)
    if entry is None:
        return 0, 0, True
    return entry["port_deg"], entry["starboard_deg"], entry["linked"]


def save_trim_profile(output_root, vessel_id, card, port_deg, starboard_deg, linked):
    """Persist angles and linkage per vessel and P00 card, never arm a future session."""
    if not vessel_id or not card:
        raise ValueError("请先填写船舶标识和参数卡版本")
    path = trim_file(output_root)
    profiles = _read_profiles(path)
    profiles.setdefault(vessel_id, {})[card] = _profile(port_deg, starboard_deg, linked)
    path.parent.mkdir(parents=True, exist_ok=True)
    atomic_json(path, {"schema_version": 2, "profiles": profiles})


def load_trim(output_root, vessel_id, card):
    """Legacy scalar reader. An asymmetric calibration has no scalar equivalent."""
    port, starboard, _ = load_trim_profile(output_root, vessel_id, card)
    if port != starboard:
        raise ValueError("左右机配平角不同，请分别读取双机配平角")
    return port


def save_trim(output_root, vessel_id, card, angle):
    save_trim_profile(output_root, vessel_id, card, angle, angle, True)
