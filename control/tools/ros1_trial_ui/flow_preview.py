"""Action-specific command flow previews with optional P00 numeric mappings."""
import re

from trial_plan import ACTIONS


PROFILE_FIELDS = (
    ("throttle_low", "前进低档 %", 0, 20),
    ("throttle_mid", "前进中档 %", 20, 70),
    ("throttle_high", "前进较高档 %", 70, 100),
    ("throttle_reverse", "倒航档 %", 0, 100),
    ("angle_small", "小幅角 °", 0, 180),
    ("angle_medium", "中幅角 °", 0, 180),
    ("angle_large", "较大幅角 °", 0, 180),
)


def normalize_profile(values):
    result = {}
    for key, label, minimum, maximum in PROFILE_FIELDS:
        value = values.get(key, "")
        if value in (None, ""):
            result[key] = None
            continue
        try:
            number = float(value)
        except (TypeError, ValueError):
            raise ValueError(label + "必须为数值")
        if not number.is_integer() or not minimum <= number <= maximum:
            raise ValueError("%s须为 %d—%d 的整数" % (label, minimum, maximum))
        result[key] = int(number)
    return result


def _setting(profile, key, label, unit):
    value = profile.get(key)
    return "%s=P00" % label if value is None else "%s=%d%s" % (label, value, unit)


def _throttle_setting(profile, key, label, minimum, maximum):
    value = profile.get(key)
    if value is None:
        return "%s=%d—%d%%" % (label, minimum, maximum)
    return "%s=%d%%" % (label, value)


def _throttle(text, profile):
    low = _throttle_setting(profile, "throttle_low", "低档", 0, 20)
    mid = _throttle_setting(profile, "throttle_mid", "中档", 20, 70)
    high = _throttle_setting(profile, "throttle_high", "较高档", 70, 100)
    reverse = _setting(profile, "throttle_reverse", "倒航档", "%")
    if "右机保持" in text or "左机保持" in text:
        return text + "（数值按P00）"
    if "左强右弱" in text or "右强左弱" in text or "差速" in text:
        return text + "（数值按P00）"
    if "撤主动推进" in text or "撤推力" in text or "滑行" in text:
        return "撤主动推进/滑行（实际推进器状态按P00）"
    if "反推制动" in text or "主动制动" in text or "制动" in text:
        return text + "（制动方式和档位按P00）"
    if "低升中" in text:
        return low + " → " + mid
    if "中降低" in text:
        return mid + " → " + low
    if "低/中/较高" in text or "低、中及" in text or "低、中、较高" in text:
        return "分别：" + " / ".join((low, mid, high))
    if "低/中档" in text or "低、中档" in text:
        return "分别：" + low + " / " + mid
    if "较高档" in text or "较高速度" in text:
        return high
    if "中档" in text:
        return mid
    if "低档" in text:
        return low
    if "倒航" in text:
        return reverse
    if "近静止" in text:
        return "近静止初态（推进配置按P00）"
    if "前进推力" in text:
        return "建立前进推力（档位按P00）"
    if "停船" in text:
        return "停船状态（推进配置按P00）"
    if "分级" in text or "推力比例" in text or "推力分配" in text:
        return text + "（数值按P00）"
    if "冻结" in text or "组合" in text or "序列" in text:
        return "按冻结序列/参数卡"
    return "保持上一步；未给定时按P00"


def _amplitude(text, profile):
    if "较大幅" in text or "大侧漂" in text:
        return _setting(profile, "angle_large", "较大幅", "°")
    if "中幅" in text:
        return _setting(profile, "angle_medium", "中幅", "°")
    if "小幅" in text or "小角" in text:
        return _setting(profile, "angle_small", "小幅", "°")
    return "幅值=P00"


def _angle(text, profile):
    if "回中" in text or "恢复倒航直线配置" in text:
        return "直航/倒航方位配置（P00，不固定为0°）"
    if "方位固定" in text:
        return "保持当前方位"
    if "左机方位" in text or "右机方位" in text or "同向偏转" in text \
            or "差角" in text or "交叉/反向" in text:
        return text + "（数值按P00）"
    if "小方位角阶梯" in text or "小角阶梯" in text:
        return _setting(profile, "angle_small", "小角阶梯", "°") + "（符号按P00）"
    amplitude = _amplitude(text, profile)
    if "先左后右" in text:
        return "先左后右，" + amplitude + "（符号按P00）"
    if "先右后左" in text:
        return "先右后左，" + amplitude + "（符号按P00）"
    if "左转与右转" in text or "左右转" in text or "左、右转向" in text \
            or "左起及右起" in text or "左右起" in text or "左右交替" in text:
        return "左右分别/交替，" + amplitude + "（顺序与符号按P00）"
    if "左转" in text or "左起" in text:
        return "左转，" + amplitude + "（符号按P00）"
    if "右转" in text or "右起" in text:
        return "右转，" + amplitude + "（符号按P00）"
    if "左移" in text:
        return "左移推力分配（方位组合按P00）"
    if "右移" in text:
        return "右移推力分配（方位组合按P00）"
    if "顺时针回转" in text:
        return "顺时针回转推力分配（方位组合按P00）"
    if "逆时针回转" in text:
        return "逆时针回转推力分配（方位组合按P00）"
    if "斜航" in text or "侧漂" in text or "横荡" in text or "艏摇" in text:
        return text + "（方位组合按P00）"
    if "反向" in text or "交替" in text:
        return text + "（幅值与符号按P00）"
    if "冻结" in text or "组合" in text or "序列" in text:
        return "按冻结序列/参数卡"
    return "保持上一步；未给定时按P00"


def build_action_flow(action_id, profile_values=None):
    if action_id not in ACTIONS:
        raise ValueError("未知动作编号：" + action_id)
    profile = normalize_profile(profile_values or {})
    if action_id == "P00":
        return [(1, "按P00标定", "按P00标定", ACTIONS[action_id]["description"])]
    description = ACTIONS[action_id]["description"]
    stages = [part.strip(" 。") for part in re.split(r"→|；", description) if part.strip(" 。")]
    return [(index, _throttle(stage, profile), _angle(stage, profile), stage)
            for index, stage in enumerate(stages, 1)]
