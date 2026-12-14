"""V2.1 trial catalog and validation; no ROS or GUI dependencies."""
from datetime import datetime
import math
import re


SOURCE_DOCUMENT = "1800吨散货船_航行数据采集动作表_建模补全版_V2.1"
CORE_TOPICS = (
    "/localization/fusion_pose",
    "/system/chassis_feedback",
)
RECOMMENDED_TOPICS = (
    ("/control/control_cmd", "左右推进器指令；默认勾选，可取消"),
    ("/control/debug_msg", "控制器参考、输出与跟踪误差"),
    ("/state/controller_state", "执行状态与控制方式追溯"),
    ("/system/joy_stick_control", "手柄指令与人工干预"),
    ("/planning/trajectory", "规划轨迹与速度参考"),
    ("/localization/fusion_pose_wgs84", "WGS84 船位"),
    ("/assist_nav/localization", "原始 SOG/STW、航向与定位质量"),
    ("/draught_observation_results_topic", "吃水观测与载况证据"),
)
EVENT_TOPIC = "/sea_trial/event"
METADATA_TOPIC = "/sea_trial/run_metadata"

ACTION_ROWS = (
    ("P00", "calibration", "短试航、执行器标定与参数卡；先冻结参数再开展正式试验"),
    ("A01", "train", "近静止→低档前进→稳定直航；保留推力建立与起航过程"),
    ("A02", "train", "中档直航；记录建立中档过程及稳定段"),
    ("A03", "train", "低档→中档→低档；各档保持至约定稳定条件"),
    ("A04", "train", "中档→较高档→中档；覆盖加减速过程"),
    ("A05", "val", "低档→中档→较高档→中档→低档"),
    ("A06", "test", "中档→低档→中档→较高档→中档"),
    ("A07", "train", "低/中/较高档直航→撤主动推进→滑行；逐段重建初态"),
    ("A08", "train", "不同初速→预设反推制动→约定停船条件；保留过零附近数据"),
    ("A09", "val", "独立执行起航、滑行及制动类型；采用训练范围内组合"),
    ("A10", "test", "另次独立执行起航、滑行与制动；冻结组合和结束判据"),
    ("B01", "train", "低档、中幅左转→回中恢复；保留瞬态与稳态"),
    ("B02", "train", "低档、中幅右转→回中恢复；与 B01 对应"),
    ("B03", "train", "中档、中幅左转→稳定回转→回中恢复"),
    ("B04", "train", "中档、中幅右转→稳定回转→回中恢复"),
    ("B05", "train", "中档、小幅左转→保持→回中恢复"),
    ("B06", "train", "中档、小幅右转→保持→回中恢复"),
    ("B07", "val", "三种速度×幅值工况，每工况先左后右并回中，共 6 次转向"),
    ("B08", "test", "同 B07 三工况，每工况先右后左，共 6 次转向"),
    ("B09", "train", "低档、小幅左转与右转；分别保持和恢复"),
    ("B10", "train", "较高档、小幅左转与右转；分别建立初态、保持及恢复"),
    ("B11", "train", "较高档、允许的中幅左右转；记录航速下降及恢复"),
    ("B12", "train", "低/中档较大幅左右转并保持；覆盖较大侧漂和 r"),
    ("B13", "val", "独立覆盖 B09—B12 启用的速度×幅值组合，左右均有"),
    ("B14", "test", "另一独立试验覆盖上述组合；冻结动作与评估指标"),
    ("C01", "train", "中档左起 S 弯：左转→仍有横摆时反向右转→回中"),
    ("C02", "train", "中档右起 S 弯：右转→仍有横摆时反向左转→回中"),
    ("C03", "train", "低升中同时左转；重建初态后低升中同时右转"),
    ("C04", "train", "中降低同时左转；重建初态后中降低同时右转"),
    ("C05", "val", "中档左起 S 弯及四种加减速左右联合动作"),
    ("C06", "test", "中档右起 S 弯及四种加减速左右联合动作"),
    ("C07", "train", "固定低/中/允许的较高档，左右起连续交替；记录反向规则"),
    ("C08", "train", "先变速后转向、先转向后变速及分段多级组合"),
    ("C09", "val", "独立覆盖 C07 启用组合，另做错时变速转向"),
    ("C10", "test", "冻结的连续交替与复合输入，包含启用的较高速度反向"),
    ("D01", "train", "近静止→低速直线倒航→保持→减速；注明撤推力或主动制动"),
    ("D02", "train", "前进→制动→正过零至负→倒航；另设带横荡/横摆过零"),
    ("D03", "val", "独立执行 D01/D02，含直线及带横荡/横摆过零"),
    ("D04", "test", "另次独立执行 D01/D02 启用子段，保留耦合换向"),
    ("D05", "train", "倒航→建立前进推力→负过零至正；另设耦合过零"),
    ("D06", "train", "稳定低速倒航→左转→保持→恢复倒航直线配置"),
    ("D07", "train", "稳定低速倒航→右转→保持→恢复倒航直线配置"),
    ("D08", "train", "倒航左右起 S 弯/交替、撤推力滑行及档位变化"),
    ("D09", "val", "独立覆盖 D05—D08：过零、倒航转向、反向和滑行"),
    ("D10", "test", "另次独立覆盖上述子段，保留完整耦合近零过程"),
    ("E01", "train", "右机保持，左机推进指令分级增减，方位固定"),
    ("E02", "train", "左机保持，右机推进指令分级增减；与 E01 配对"),
    ("E03", "train", "右机保持，左机方位小/中幅左右变化，推进设定保持"),
    ("E04", "train", "左机保持，右机方位对应变化；与 E03 配对"),
    ("E05", "train", "左强右弱、右强左弱差速组合及差速方向切换"),
    ("E06", "train", "同向偏转、差角及交叉/反向组合；转速与方位错时"),
    ("E07", "val", "独立覆盖 E01—E06 启用基线和输入模式，含倒航"),
    ("E08", "test", "另一独立试验覆盖基线×输入模式及冻结混合序列"),
    ("F01", "train", "近静止/小进速→左移→保持→恢复；区分制动与撤推力"),
    ("F02", "train", "近静止/小进速→右移→保持→恢复；保留完整 u/v/r"),
    ("F03", "train", "近静止/小进速→顺时针回转→保持→恢复"),
    ("F04", "train", "近静止/小进速→逆时针回转→保持→恢复"),
    ("F05", "train", "建立左右斜航/大侧漂；改变横纵向推力比例"),
    ("F06", "train", "横荡/艏摇主导→撤主动推进→衰减；另做切换与制动"),
    ("F07", "val", "独立覆盖 F01—F06，包括撤主动推进后的衰减"),
    ("F08", "test", "另次覆盖启用动作与衰减子段，检验近零和恢复预测"),
    ("G01", "train", "低档围绕直航配置作小方位角阶梯双向扫描"),
    ("G02", "train", "中档重复小角阶梯扫描；记录方向与残余转艏率"),
    ("G03", "val", "独立低/中档小角扫描，比较不同进入方向"),
    ("G04", "test", "另一独立冻结小角扫描；保留未稳态与残余转动"),
    ("G05", "val", "连续组合已训练动作；按联合覆盖表冻结序列"),
    ("G06", "test", "另一完整连续航段；分别评估实测反馈与全模型滚动"),
)
ACTIONS = {row[0]: {"split": row[1], "description": row[2]} for row in ACTION_ROWS}
RUN_ID_RE = re.compile(r"^[A-Za-z0-9][A-Za-z0-9_.-]{0,127}$")
TOPIC_RE = re.compile(r"^/[A-Za-z0-9_][A-Za-z0-9_/]*$")
REQUIRED_FIELDS = (
    "vessel_id", "session_id", "day_id", "load_id", "environment_id",
    "parameter_card_version", "plan_cell_id", "operator",
)
OPTIONAL_NUMBERS = {
    "displacement_kg": (0.0, None),
    "draft_forward_m": (0.0, None),
    "draft_aft_m": (0.0, None),
    "water_depth_m": (0.0, None),
    "wind_speed_mps": (0.0, None),
    "wind_direction_deg": (None, None),
    "current_speed_mps": (0.0, None),
    "current_direction_deg": (None, None),
}


def slug(value):
    result = re.sub(r"[^A-Za-z0-9_.-]+", "_", str(value).strip()).strip("_.-")
    if not result:
        raise ValueError("会话编号至少需要包含一个英文字母或数字")
    return result.upper()


def make_run_id(day_id, session_id, action_id, repeat):
    day = re.sub(r"[^0-9]", "", day_id)
    if len(day) != 8:
        raise ValueError("日期应使用 YYYYMMDD 或 YYYY-MM-DD")
    if action_id not in ACTIONS:
        raise ValueError("未知动作编号")
    repeat = int(repeat)
    if not 1 <= repeat <= 9999:
        raise ValueError("重复序号须在 1—9999 之间")
    return "%s_%s_%s_r%03d" % (day, slug(session_id), action_id, repeat)


def default_plan_cell(action_id):
    if action_id == "P00":
        return "P00.01"
    group = action_id[0]
    number = int(action_id[1:])
    if action_id in ("D02", "D03", "D04", "D05", "D09", "D10"):
        return "M10.01"
    if action_id in ("C07", "C09", "C10"):
        return "M08.01"
    if action_id in ("F06", "F07", "F08"):
        return "M11.01"
    if action_id in ("G05", "G06"):
        return "M12.01"
    return {"A": "M01.01", "B": "M02.01", "C": "M03.01", "D": "M04.01",
            "E": "M05.01", "F": "M06.01", "G": "M07.01"}[group]


def normalize_topics(topics):
    normalized = []
    for topic in list(CORE_TOPICS) + list(topics):
        topic = topic.strip()
        if not TOPIC_RE.fullmatch(topic) or "//" in topic:
            raise ValueError("无效 ROS 话题名：" + topic)
        if topic not in normalized:
            normalized.append(topic)
    return normalized


def normalize_trial(values):
    result = {}
    for key, value in values.items():
        result[key] = value.strip() if isinstance(value, str) else value
    for key in REQUIRED_FIELDS:
        if not result.get(key):
            raise ValueError("必填字段不能为空：" + key)
    action_id = result.get("action_id", "")
    if action_id not in ACTIONS:
        raise ValueError("请选择有效动作编号")
    result["split"] = ACTIONS[action_id]["split"]
    result["action_description"] = ACTIONS[action_id]["description"]
    if not RUN_ID_RE.fullmatch(result.get("run_id", "")):
        raise ValueError("run_id 只能含字母、数字、点、下划线、连字符，最长 128 字符")
    try:
        datetime.strptime(result["day_id"], "%Y%m%d")
    except ValueError:
        raise ValueError("day_id 必须为有效的 YYYYMMDD 日期")
    for key, (minimum, maximum) in OPTIONAL_NUMBERS.items():
        value = result.get(key, "")
        if value in (None, ""):
            result[key] = None
            continue
        try:
            number = float(value)
        except (TypeError, ValueError):
            raise ValueError("数值字段格式错误：" + key)
        if not math.isfinite(number) or (minimum is not None and number < minimum) \
                or (maximum is not None and number > maximum):
            raise ValueError("数值字段超出范围：" + key)
        result[key] = number
    result["segment_id"] = "seg001"
    return result
