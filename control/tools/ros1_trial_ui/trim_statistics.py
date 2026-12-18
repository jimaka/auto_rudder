"""Continuous heading change and time-weighted turn rates for straight trim."""
from collections import deque
import math

from trial_plan import CORE_TOPICS


def _finite(value):
    return isinstance(value, (int, float)) and math.isfinite(value)


def _valid_pose(fields):
    return _finite(fields.get("r_radps")) and _finite(fields.get("yaw_rad"))


def _window_mean(window, point, seconds):
    """Keep the two points bracketing the cutoff and integrate the partial edge."""
    window.append(point)
    end, _, area = point
    cutoff = end - seconds
    while len(window) > 1 and window[1][0] <= cutoff:
        window.popleft()
    t0, r0, area0 = window[0]
    if end - t0 < seconds:
        return None
    t1, r1, _ = window[1]
    dt = max(0.0, cutoff - t0)
    rate_at_cutoff = r0 + (r1 - r0) * dt / (t1 - t0)
    return (area - area0 - (r0 + rate_at_cutoff) * dt / 2) / seconds


class TrimStatistics:
    """Consume overlapping RosBackend histories in monotonic receipt time."""

    def __init__(self):
        self.reset()

    def _clear(self, status):
        self._short = deque()
        self._long = deque()
        self.elapsed_s = 0.0
        self.heading_delta_deg = None
        self.mean_30_degps = None
        self.mean_60_degps = None
        self.status = status

    def reset(self):
        self.active = False
        self._seen = -math.inf
        self._clear("已暂停")

    def start(self, now):
        self.active = True
        self._start = now
        self._seen = -math.inf
        self._clear("等待定位数据")

    def stop(self):
        """Freeze the last measured interval until the next start or reset."""
        if self.active:
            self.active = False
            self.status = "已结束，结果已冻结" if self.heading_delta_deg is not None else "已结束，暂无数据"

    def update(self, snapshot, max_age):
        if not self.active:
            return
        history = snapshot.get("history", ())
        age = snapshot.get("topics", {}).get(CORE_TOPICS[0], {}).get("age_s")
        # The newest message may be newer than the decimated history.
        if (not history or not _finite(age) or not 0 <= age <= max_age
                or ("latest" in snapshot and not _valid_pose(snapshot["latest"]))):
            if history:
                self._seen = max(self._seen, history[-1][0])
            self._clear("定位中断，等待重新计时" if self._seen > -math.inf else "等待定位数据")
            return

        pending = []
        for stamp, fields in reversed(history):
            if stamp < self._start or stamp <= self._seen:
                break
            pending.append((stamp, fields))
        for stamp, fields in reversed(pending):
            if stamp <= self._seen:
                continue
            if not _valid_pose(fields):
                self._clear("艏向或转艏率缺测，等待重新计时")
            else:
                if self._long and stamp - self._seen > max_age:
                    self._clear("定位中断")
                self._append(stamp, fields["yaw_rad"], math.degrees(fields["r_radps"]))
            self._seen = stamp

    def _append(self, stamp, yaw, rate):
        if not self._long:
            self._origin = stamp
            self.heading_delta_deg = 0.0
            self.status = "数据中断，已重新计时" if self._seen > -math.inf else ""
            area = 0.0
        else:
            previous, previous_rate, area = self._long[-1]
            area += (stamp - previous) * (previous_rate + rate) / 2
            self.heading_delta_deg += math.degrees(math.remainder(yaw - self._yaw, math.tau))
        self._yaw = yaw
        self.elapsed_s = stamp - self._origin
        point = (stamp, rate, area)
        self.mean_30_degps = _window_mean(self._short, point, 30.0)
        self.mean_60_degps = _window_mean(self._long, point, 60.0)
        if self.mean_30_degps is not None:
            self.status = ""
