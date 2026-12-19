"""Extended A04—G06 trial-sequence catalog; all values remain P00 proposals."""
from command_control import normalize_command


def command(port_throttle, port_angle, starboard_throttle=None, starboard_angle=None):
    if starboard_throttle is None:
        starboard_throttle = port_throttle
    if starboard_angle is None:
        starboard_angle = port_angle
    return normalize_command({
        "port_throttle": port_throttle, "port_angle": port_angle,
        "starboard_throttle": starboard_throttle, "starboard_angle": starboard_angle,
    })


class ExtendedCatalog:
    def __init__(self, config):
        self.config = config
        self.scale = config.get("duration_scale", 1.0)
        self.low = config["low_throttle"]
        self.mid = config["mid_throttle"]
        self.high = config["high_throttle"]
        self.small = config["small_angle"]
        self.medium = config["medium_angle"]
        self.large = config["large_angle"]
        self.reverse = config["reverse_throttle"]
        self.brake = config["reverse_brake_throttle"]

    def stage(self, name, cmd, kind="input", minimum=60, timeout=None,
              window=None, direction=0):
        override = self.config.get("stage_overrides", {}).get(name, {})
        minimum = override.get("min_duration_s", minimum)
        window = override.get("stable_window_s", window)
        if window is None:
            window = self.config["steady_window_s"]
        if timeout is None:
            timeout = max(minimum * 2, minimum + window)
        timeout = override.get("timeout_s", timeout)
        return {
            "name": name, "command": cmd, "kind": kind,
            "min_duration_s": float(minimum * self.scale),
            "stable_window_s": float(window * self.scale),
            "timeout_s": float(max(timeout * self.scale,
                                 self.config.get("timeout_floor_s", 0.0))),
            "direction": direction,
        }

    def rest(self, angle=0, timeout=None):
        return self.stage("recover", command(0, angle), "rest", 0,
                          timeout or self.config["recovery_timeout_s"],
                          self.config["recover_window_s"])

    def append_turn(self, stages, throttle, angle, direction, minimum=120, prefix="turn"):
        stages.append(self.stage(prefix + "_initial", command(throttle, 0), "straight", 30, 120))
        stages.append(self.stage(prefix, command(throttle, angle), "turn", minimum,
                                 max(180, minimum * 2), direction=direction))
        stages.append(self.stage(prefix + "_recover", command(throttle, 0), "straight", 60, 180))

    def build(self, action_id):
        if action_id.startswith("A"):
            return self.a(action_id)
        if action_id.startswith("B"):
            return self.b(action_id)
        if action_id.startswith("C"):
            return self.c(action_id)
        if action_id.startswith("D"):
            return self.d(action_id)
        if action_id.startswith("E"):
            return self.e(action_id)
        if action_id.startswith("F"):
            return self.f(action_id)
        if action_id.startswith("G"):
            return self.g(action_id)
        raise ValueError("未知动作编号：" + action_id)

    def a(self, action_id):
        s = []
        if action_id == "A04":
            for name, throttle, minimum in (("mid", self.mid, 120), ("high", self.high, 180),
                                            ("mid_return", self.mid, 120)):
                s.append(self.stage(name, command(throttle, 0), "straight", minimum, minimum * 2))
        elif action_id == "A05":
            for name, throttle in (("low", self.low), ("mid", self.mid), ("high", self.high),
                                   ("mid_return", self.mid), ("low_return", self.low)):
                s.append(self.stage(name, command(throttle, 0), "straight", 120 if throttle != self.high else 180, 300))
        elif action_id == "A06":
            for name, throttle in (("mid", self.mid), ("low", self.low), ("mid_up", self.mid),
                                   ("high", self.high), ("mid_return", self.mid)):
                s.append(self.stage(name, command(throttle, 0), "straight", 120 if throttle != self.high else 180, 300))
        elif action_id == "A07":
            for name, throttle, timeout in (("low", self.low, 300), ("mid", self.mid, 600),
                                            ("high", self.high, 900)):
                s.append(self.stage(name, command(throttle, 0), "straight", 120, timeout))
                s.append(self.stage(name + "_coast", command(0, 0), "rest", 0, timeout,
                                    self.config["recover_window_s"]))
        elif action_id == "A08":
            for name, throttle, brake, timeout in (("low", self.low, 10, 120),
                                                   ("mid", self.mid, 20, 240),
                                                   ("high", self.high, 30, 360)):
                s.append(self.stage(name, command(throttle, 0), "straight", 120,
                                    max(240, timeout)))
                s.append(self.stage(name + "_brake", command(brake, 180), "rest", 0, timeout,
                                    self.config["recover_window_s"]))
        elif action_id in ("A09", "A10"):
            coast = self.mid if action_id == "A09" else self.high
            brake_entry = self.high if action_id == "A09" else self.mid
            brake = 30 if action_id == "A09" else 20
            s.append(self.stage("start", command(self.low, 0), "straight", 120, 240))
            s.append(self.rest())
            s.append(self.stage("coast_entry", command(coast, 0), "straight", 120, 300))
            s.append(self.stage("coast", command(0, 0), "rest", 0, 600,
                                self.config["recover_window_s"]))
            s.append(self.stage("brake_entry", command(brake_entry, 0), "straight", 120, 300))
            s.append(self.stage("brake", command(brake, 180), "rest", 0, 360,
                                self.config["recover_window_s"]))
        else:
            raise ValueError("A01—A03 由基础序列生成")
        if not s or s[-1]["kind"] != "rest" or s[-1]["command"]["port_throttle"] != 0:
            s.append(self.rest())
        return s

    def b(self, action_id):
        s = []
        if action_id in ("B01", "B02"):
            self.append_turn(s, self.low, 30 if action_id == "B01" else -30,
                             1 if action_id == "B01" else -1, 120)
        elif action_id in ("B03", "B04", "B05", "B06"):
            angle = 30 if action_id in ("B03", "B04") else 10
            direction = 1 if action_id in ("B03", "B05") else -1
            self.append_turn(s, self.mid, direction * angle, direction, 120)
        elif action_id in ("B07", "B08"):
            first = 1 if action_id == "B07" else -1
            for throttle, angle in ((self.low, 30), (self.mid, 10), (self.mid, 30)):
                for direction in (first, -first):
                    self.append_turn(s, throttle, direction * angle, direction, 90)
        elif action_id in ("B09", "B10", "B11"):
            throttle = self.low if action_id == "B09" else self.high
            angle = 10 if action_id in ("B09", "B10") else 30
            for direction in (1, -1):
                self.append_turn(s, throttle, direction * angle, direction, 90)
        elif action_id == "B12":
            for throttle in (self.low, self.mid):
                for direction in (1, -1):
                    self.append_turn(s, throttle, direction * 50, direction, 120)
        elif action_id in ("B13", "B14"):
            combinations = ((self.low, 10), (self.low, 50), (self.mid, 50),
                            (self.high, 10), (self.high, 30))
            if action_id == "B14":
                combinations = tuple(reversed(combinations))
            for throttle, angle in combinations:
                for direction in (1, -1):
                    self.append_turn(s, throttle, direction * angle, direction, 90)
        else:
            raise ValueError("未知 B 动作：" + action_id)
        s.append(self.rest())
        return s

    def append_s_turn(self, stages, throttle, first, minimum=45):
        stages.append(self.stage("s_initial", command(throttle, 0), "straight", 30, 120))
        stages.append(self.stage("s_first", command(throttle, first * 10), "input", minimum, 120))
        stages.append(self.stage("s_reverse", command(throttle, -first * 10), "input", minimum + 15, 150))
        stages.append(self.stage("s_recover", command(throttle, 0), "straight", 60, 180))

    def append_variable_turn(self, stages, start, end, angle, direction, minimum=120):
        stages.append(self.stage("variable_initial", command(start, 0), "straight", 30, 120))
        stages.append(self.stage("variable_turn", command(end, direction * angle),
                                 "turn", minimum, max(240, minimum * 2), direction=direction))
        stages.append(self.stage("variable_recover", command(end, 0), "straight", 60, 180))

    def c(self, action_id):
        s = []
        if action_id in ("C01", "C02"):
            self.append_s_turn(s, self.mid, 1 if action_id == "C01" else -1)
        elif action_id in ("C03", "C04"):
            start, end = (self.low, self.mid) if action_id == "C03" else (self.mid, self.low)
            for direction in (1, -1):
                self.append_variable_turn(s, start, end, 10, direction)
                s.append(self.rest())
        elif action_id in ("C05", "C06"):
            self.append_s_turn(s, self.mid, 1 if action_id == "C05" else -1)
            combinations = ((self.low, self.mid, 1), (self.mid, self.low, -1),
                            (self.low, self.mid, -1), (self.mid, self.low, 1))
            if action_id == "C06":
                combinations = ((self.mid, self.low, 1), (self.low, self.mid, -1),
                                (self.mid, self.low, -1), (self.low, self.mid, 1))
            for start, end, direction in combinations:
                self.append_variable_turn(s, start, end, 10, direction)
                s.append(self.rest())
        elif action_id in ("C07", "C09"):
            for throttle in (self.low, self.mid, self.high):
                for first in (1, -1):
                    for hold in ((30, 90) if action_id == "C07" else (45,)):
                        s.append(self.stage("alternate_initial", command(throttle, 0), "straight", 30, 120))
                        angle = first * 10
                        for index in range(4):
                            s.append(self.stage("alternate_%d" % index,
                                                command(throttle, angle), "input", hold, hold + 90))
                            angle = -angle
                        s.append(self.stage("alternate_recover", command(throttle, 0), "straight", 60, 180))
            if action_id == "C09":
                for start, end, first, second in ((self.mid, self.low, 30, -10),
                                                  (self.mid, self.high, 10, -30)):
                    s.append(self.stage("stagger_down", command(end, first), "turn", 120, 300,
                                        direction=1 if first > 0 else -1))
                    s.append(self.stage("stagger_up", command(start, second), "turn", 120, 300,
                                        direction=-1 if second < 0 else 1))
        elif action_id == "C08":
            for start, end in ((self.low, self.mid), (self.mid, self.high)):
                for direction in (1, -1):
                    s.append(self.stage("speed_first", command(end, 0), "straight", 120, 240))
                    s.append(self.stage("turn_after_speed", command(end, direction * 10),
                                        "turn", 90, 240, direction=direction))
                    s.append(self.rest())
                    s.append(self.stage("turn_first", command(start, 0), "straight", 30, 120))
                    s.append(self.stage("speed_during_turn", command(end, direction * 10),
                                        "turn", 120, 300, direction=direction))
                    s.append(self.rest())
            for direction in (1, -1):
                for throttle, angle in ((self.low, 0), (self.mid, 10), (self.high, 30),
                                        (self.mid, 30), (self.low, 10)):
                    s.append(self.stage("multi", command(throttle, direction * angle),
                                        "turn" if angle else "straight", 90, 240,
                                        direction=direction if angle else 0))
                s.append(self.rest())
        elif action_id == "C10":
            for throttle, angle in ((self.low, 0), (self.mid, 10), (self.high, 10),
                                    (self.high, -10), (self.high, 10), (self.mid, -10), (self.low, 10)):
                s.append(self.stage("frozen_composite", command(throttle, angle),
                                    "turn" if angle else "straight", 90, 240,
                                    direction=1 if angle > 0 else (-1 if angle < 0 else 0)))
        else:
            raise ValueError("未知 C 动作：" + action_id)
        s.append(self.rest())
        return s

    def append_direction_change(self, stages, forward, coupled=0):
        if forward:
            stages.append(self.stage("reverse_initial", command(self.reverse, 180), "straight", 60, 180))
            stages.append(self.stage("forward_brake", command(self.brake, coupled * 10), "speed", 180, 360,
                                     direction=1))
            stages.append(self.stage("forward_hold", command(self.low, coupled * 10),
                                     "turn" if coupled else "straight", 90, 240,
                                     direction=coupled))
        else:
            stages.append(self.stage("forward_initial", command(self.low, coupled * 10),
                                     "input" if coupled else "straight", 60, 180))
            angle = 180 - coupled * 10 if coupled >= 0 else -180 - coupled * 10
            stages.append(self.stage("reverse_brake", command(self.brake, angle), "speed", 180, 360,
                                     direction=-1))
            stages.append(self.stage("reverse_hold", command(self.reverse, angle), "speed", 60, 180,
                                     direction=-1))

    def d(self, action_id):
        s = []
        if action_id in ("D01", "D03", "D04"):
            s.append(self.stage("reverse_prepare", command(0, 180), "rest", 0, 60,
                                self.config["init_window_s"]))
            s.append(self.stage("reverse_low", command(self.reverse, 180), "straight", 120, 300))
            s.append(self.stage("reverse_coast", command(0, 180), "rest", 0, 300,
                                self.config["recover_window_s"]))
            if action_id != "D01":
                self.append_direction_change(s, False, 0)
                self.append_direction_change(s, False, 1)
                self.append_direction_change(s, False, -1)
        elif action_id == "D02":
            for coupled in (0, 1, -1):
                self.append_direction_change(s, False, coupled)
                s.append(self.rest())
        elif action_id in ("D05", "D09", "D10"):
            for coupled in ((0, 1, -1) if action_id == "D05" else (1, -1)):
                self.append_direction_change(s, True, coupled)
                s.append(self.rest())
            if action_id in ("D09", "D10"):
                for direction in (1, -1):
                    for angle in (10, 30):
                        reverse_angle = direction * (180 - angle)
                        s.append(self.stage("reverse_turn", command(self.reverse, reverse_angle),
                                            "turn", 90, 240, direction=direction))
                        s.append(self.stage("reverse_straight", command(self.reverse, 180),
                                            "straight", 60, 180))
                s.append(self.stage("reverse_coast", command(0, 180), "rest", 0, 300,
                                    self.config["recover_window_s"]))
                for throttle in (5, self.reverse, 15, self.reverse, 5):
                    s.append(self.stage("reverse_steps", command(throttle, 180), "straight", 90, 240))
        elif action_id in ("D06", "D07"):
            direction = 1 if action_id == "D06" else -1
            for angle in (10, 30):
                s.append(self.stage("reverse_initial", command(self.reverse, 180), "straight", 60, 180))
                s.append(self.stage("reverse_turn", command(self.reverse, direction * (180 - angle)),
                                    "turn", 90, 240, direction=direction))
                s.append(self.stage("reverse_recover", command(self.reverse, 180), "straight", 60, 180))
        elif action_id == "D08":
            for first in (1, -1):
                s.append(self.stage("reverse_s_first", command(self.reverse, first * 150), "input", 45, 150))
                s.append(self.stage("reverse_s_second", command(self.reverse, -first * 150), "input", 45, 150))
                s.append(self.stage("reverse_s_recover", command(self.reverse, 180), "straight", 60, 180))
            s.append(self.stage("reverse_coast", command(0, 180), "rest", 0, 300,
                                self.config["recover_window_s"]))
            for throttle in (5, self.reverse, 15, self.reverse, 5):
                s.append(self.stage("reverse_steps", command(throttle, 180), "straight", 90, 240))
        else:
            raise ValueError("未知 D 动作：" + action_id)
        s.append(self.rest())
        return s

    def independent_steps(self, stages, side):
        baselines = ((self.low, 0, (5, 10, 15, 20, 10, 5)),
                     (self.mid, 0, (25, 35, 45, 35, 25)),
                     (self.high, 0, (50, 60, 70, 60, 50)),
                     (self.reverse, 180, (5, 10, 15, 10, 5)))
        for baseline, angle, steps in baselines:
            stages.append(self.stage("independent_baseline", command(baseline, angle), "input", 30, 120))
            for value in steps:
                if side == "port":
                    cmd = command(value, angle, baseline, angle)
                else:
                    cmd = command(baseline, angle, value, angle)
                stages.append(self.stage(side + "_throttle_step", cmd, "input", 45, 150))
            stages.append(self.stage("independent_recover", command(baseline, angle), "input", 30, 120))
            stages.append(self.rest())

    def angle_scan(self, stages, side):
        for throttle in (self.low, self.mid, self.high):
            for angle in (0, 10, 30, 0, -10, -30, 0):
                if side == "port":
                    cmd = command(throttle, angle, throttle, 0)
                else:
                    cmd = command(throttle, 0, throttle, angle)
                stages.append(self.stage(side + "_angle_scan", cmd, "input", 45, 150))
            stages.append(self.rest())
        for angle in (180, -170, -150, 180, 170, 150, 180):
            if side == "port":
                cmd = command(self.reverse, angle, self.reverse, 180)
            else:
                cmd = command(self.reverse, 180, self.reverse, angle)
            stages.append(self.stage(side + "_reverse_angle_scan", cmd, "input", 45, 150))

    def differential(self, stages):
        for port, starboard, angle in ((15, 5, 0), (5, 15, 0), (45, 25, 0), (25, 45, 0),
                                       (70, 50, 0), (50, 70, 0),
                                       (15, 5, 180), (5, 15, 180)):
            stages.append(self.stage("differential", command(port, angle, starboard, angle),
                                     "input", 60, 180))
            stages.append(self.stage("differential_switch", command(starboard, angle, port, angle),
                                     "input", 60, 180))
            stages.append(self.rest())

    def coupling(self, stages):
        for throttle in (self.low, self.mid, self.high):
            combinations = ((throttle, 10, throttle, 10), (throttle, -10, throttle, -10),
                            (throttle, 30, throttle, 30), (throttle, -30, throttle, -30),
                            (throttle, 10, throttle, 0), (throttle, 0, throttle, 10),
                            (throttle, 10, throttle, -10), (throttle, -10, throttle, 10),
                            (throttle, 0, throttle, 180), (throttle, 180, throttle, 0))
            for port_t, port_a, starboard_t, starboard_a in combinations:
                stages.append(self.stage("angle_coupling", command(port_t, port_a, starboard_t, starboard_a),
                                         "input", 45, 150))
                stages.append(self.stage("coupling_recover", command(throttle, 0), "input", 30, 120))
            stages.append(self.rest())

    def e(self, action_id):
        s = []
        if action_id in ("E01", "E02"):
            self.independent_steps(s, "port" if action_id == "E01" else "starboard")
        elif action_id in ("E03", "E04"):
            self.angle_scan(s, "port" if action_id == "E03" else "starboard")
        elif action_id == "E05":
            self.differential(s)
        elif action_id == "E06":
            self.coupling(s)
        elif action_id in ("E07", "E08"):
            identifiers = ("E01", "E02", "E03", "E04", "E05", "E06")
            if action_id == "E08":
                identifiers = tuple(reversed(identifiers))
            for identifier in identifiers:
                s.extend(self.e(identifier)[:-1])
        else:
            raise ValueError("未知 E 动作：" + action_id)
        s.append(self.rest())
        return s

    def f(self, action_id):
        s = []
        if action_id in ("F01", "F02"):
            direction = 1 if action_id == "F01" else -1
            angle = -direction * 90
            s.append(self.stage("lateral_prepare", command(0, angle), "rest", 0, 60,
                                self.config["init_window_s"]))
            s.append(self.stage("lateral", command(self.low, angle), "lateral", 60, 240,
                                direction=direction))
            s.append(self.stage("lateral_coast", command(0, angle), "rest", 0, 240,
                                self.config["recover_window_s"]))
        elif action_id in ("F03", "F04"):
            direction = -1 if action_id == "F03" else 1
            if action_id == "F03":
                cmd = command(self.low, 0, self.reverse, 180)
            else:
                cmd = command(self.low, 180, self.reverse, 0)
            s.append(self.stage("yaw", cmd, "turn", 90, 300, direction=direction))
            s.append(self.stage("yaw_coast", command(0, 0, 0, 180) if action_id == "F03"
                                else command(0, 180, 0, 0), "rest", 0, 300,
                                self.config["recover_window_s"]))
        elif action_id == "F05":
            for direction in (1, -1):
                for throttle, angle in ((self.low, 30), (15, 45), (20, 60), (15, 45), (self.low, 30)):
                    s.append(self.stage("oblique", command(throttle, -direction * angle),
                                        "lateral", 60, 180, direction=direction))
                s.append(self.rest())
        elif action_id in ("F06", "F07", "F08"):
            if action_id in ("F07", "F08"):
                s.extend(self.f("F05")[:-1])
            for direction in (1, -1):
                angle = -direction * 90
                s.append(self.stage("sway_decay", command(self.low, angle), "lateral", 60, 180,
                                    direction=direction))
                s.append(self.stage("sway_coast", command(0, angle), "rest", 0, 300,
                                    self.config["recover_window_s"]))
                s.append(self.stage("sway_brake", command(self.brake, -angle), "rest", 0, 240,
                                    self.config["recover_window_s"]))
            for direction in (-1, 1):
                cmd = command(self.low, 0, self.reverse, 180) if direction == -1 \
                    else command(self.low, 180, self.reverse, 0)
                s.append(self.stage("yaw_decay", cmd, "turn", 60, 240, direction=direction))
                s.append(self.rest())
            if action_id == "F06":
                s.append(self.stage("lateral_switch_left", command(self.low, -90),
                                    "lateral", 60, 180, direction=1))
                s.append(self.stage("lateral_switch_right", command(self.low, 90),
                                    "lateral", 60, 180, direction=-1))
        else:
            raise ValueError("未知 F 动作：" + action_id)
        s.append(self.rest())
        return s

    def scan(self, stages, throttle, near_zero=False):
        forward = [0, 2, 4, 6, 8, 10, 8, 6, 4, 2, 0, -2, -4, -6, -8, -10]
        backward = [-8, -6, -4, -2, 0, 2, 4, 6, 8, 10, 0]
        for angle in forward + backward:
            if near_zero and angle == 0:
                for extra in (-1, 0, 1, 0):
                    stages.append(self.stage("scan_near_zero", command(throttle, extra), "input", 45, 150))
            stages.append(self.stage("small_angle_scan", command(throttle, angle), "input", 45, 150))
        stages.append(self.rest())

    def g(self, action_id):
        s = []
        if action_id == "G01":
            self.scan(s, self.low)
        elif action_id == "G02":
            self.scan(s, self.mid, near_zero=True)
        elif action_id in ("G03", "G04"):
            self.scan(s, self.low)
            self.scan(s, self.mid, near_zero=True)
        elif action_id in ("G05", "G06"):
            for throttle, angle in ((0, 0), (self.low, 0), (self.mid, 10), (self.mid, -10),
                                    (self.high, 10), (self.high, -10), (self.mid, 10), (self.low, -10)):
                s.append(self.stage("composite_speed", command(throttle, angle),
                                    "turn" if angle else "straight", 90, 240,
                                    direction=1 if angle > 0 else (-1 if angle < 0 else 0)))
            self.append_direction_change(s, False, 1)
            s.append(self.rest())
            for side in ("port", "starboard"):
                for value in (5, self.reverse, 15, self.reverse, 5, self.reverse):
                    if side == "port":
                        cmd = command(value, 180, self.reverse, 180)
                    else:
                        cmd = command(self.reverse, 180, value, 180)
                    s.append(self.stage("composite_reverse_independent", cmd, "input", 45, 150))
            self.append_direction_change(s, True, -1)
            for throttle in (self.low, self.mid, self.low):
                s.append(self.stage("composite_finish", command(throttle, 0), "straight", 90, 240))
        else:
            raise ValueError("未知 G 动作：" + action_id)
        s.append(self.rest())
        return s


def build_extended_stages(action_id, config):
    return ExtendedCatalog(config).build(action_id)
