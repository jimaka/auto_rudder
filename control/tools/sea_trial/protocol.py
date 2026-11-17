"""Versioned read-only telemetry contract. All numeric values use SI units."""
import json
import math
import re

VERSION = 1
IDENTIFIER = re.compile(r"^[A-Za-z0-9_.:-]{1,96}$")
FIELDS = {
    "latitude_deg": "deg", "longitude_deg": "deg", "altitude_m": "m",
    "vel_n_mps": "m/s", "vel_e_mps": "m/s", "vel_d_mps": "m/s",
    "sog_mps": "m/s", "cog_rad": "rad", "heading_true_rad": "rad",
    "roll_rad": "rad", "pitch_rad": "rad",
    "p_radps": "rad/s", "q_radps": "rad/s", "r_radps": "rad/s",
    "specific_force_x_mps2": "m/s^2", "specific_force_y_mps2": "m/s^2",
    "specific_force_z_mps2": "m/s^2",
    "u_water_mps": "m/s", "v_water_mps": "m/s",
    "current_n_mps": "m/s", "current_e_mps": "m/s",
    "rudder_actual_rad": "rad", "rudder_command_rad": "rad",
    "steer_port_actual_rad": "rad", "steer_stbd_actual_rad": "rad",
    "shaft_port_rps": "rev/s", "shaft_stbd_rps": "rev/s",
    "throttle_port_fraction": "1", "throttle_stbd_fraction": "1",
    "trim_port_rad": "rad", "trim_stbd_rad": "rad",
    "wind_relative_x_mps": "m/s", "wind_relative_y_mps": "m/s",
    "gnss_hacc_m": "m", "gnss_vacc_mps": "m/s",
    "gnss_fix_type": "device code", "gnss_satellites": "count",
}


def _pairs(pairs):
    result = {}
    for key, value in pairs:
        if key in result:
            raise ValueError("duplicate JSON key: " + key)
        result[key] = value
    return result


def strict_json(raw):
    def invalid(value):
        raise ValueError("nonfinite JSON constant: " + value)
    return json.loads(raw, object_pairs_hook=_pairs, parse_constant=invalid)


def decode(raw):
    """Reject ambiguous units/types; retain rejected raw bytes in the collector."""
    event = strict_json(raw.decode("utf-8"))
    if not isinstance(event, dict):
        raise ValueError("packet must be an object")
    expected = {"schema_version", "kind", "source_id", "clock_id", "seq",
                "source_time_ns", "quality"}
    if event.get("kind") == "observation":
        expected.add("values")
    elif event.get("kind") == "marker":
        expected.add("label")
    else:
        raise ValueError("kind must be observation or marker")
    if set(event) != expected:
        raise ValueError("incorrect keys; expected: " + ", ".join(sorted(expected)))
    if type(event["schema_version"]) is not int or event["schema_version"] != VERSION:
        raise ValueError("unsupported schema_version")
    for name in ("source_id", "clock_id"):
        if not isinstance(event[name], str) or not IDENTIFIER.fullmatch(event[name]):
            raise ValueError("invalid " + name)
    for name in ("seq", "source_time_ns"):
        value = event[name]
        if value is not None and (type(value) is not int or value < 0 or value > 2**63 - 1):
            raise ValueError(name + " must be null or nonnegative int64")
    quality = event["quality"]
    if not isinstance(quality, list) or len(quality) > 32 or any(
            not isinstance(q, str) or not IDENTIFIER.fullmatch(q) for q in quality):
        raise ValueError("invalid quality flags")
    if event["kind"] == "marker":
        if not isinstance(event["label"], str) or not 1 <= len(event["label"]) <= 512:
            raise ValueError("marker label must contain 1..512 characters")
    else:
        values = event["values"]
        if not isinstance(values, dict) or not values:
            raise ValueError("values must be a nonempty object")
        for name, value in values.items():
            if name not in FIELDS:
                raise ValueError("unknown field: " + name)
            if type(value) not in (int, float) or not math.isfinite(value):
                raise ValueError("nonfinite/non-numeric field: " + name)
        for name, bound in (("latitude_deg", 90), ("longitude_deg", 180)):
            if name in values and abs(values[name]) > bound:
                raise ValueError(name + " outside coordinate range")
    return event


class QualityTracker:
    """Track a source stream; sequence resets require a new source_id suffix."""
    def __init__(self, clocks):
        self.clocks = clocks
        self.previous = {}

    def check(self, event):
        flags = ["source_quality:" + q for q in event["quality"]]
        clock = event["clock_id"]
        info = self.clocks.get(clock, {})
        if not info:
            flags.append("clock_unregistered")
        if info.get("sync_status") != "verified":
            flags.append("clock_sync_unverified")
        key = (event["source_id"], clock)
        old_seq, old_time = self.previous.get(key, (None, None))
        seq, stamp = event["seq"], event["source_time_ns"]
        if seq is None:
            flags.append("sequence_missing")
        elif old_seq is not None:
            if seq == old_seq:
                flags.append("sequence_duplicate")
            elif seq < old_seq:
                flags.append("sequence_backward_or_reset")
            elif seq > old_seq + 1:
                flags.append("sequence_gap:" + str(seq - old_seq - 1))
        if stamp is None:
            flags.append("source_time_missing")
        elif old_time is not None and stamp <= old_time:
            flags.append("source_time_not_increasing")
        # Keep high water marks: reordered packets must not create false gaps.
        self.previous[key] = (
            max(x for x in (old_seq, seq) if x is not None)
            if old_seq is not None or seq is not None else None,
            max(x for x in (old_time, stamp) if x is not None)
            if old_time is not None or stamp is not None else None)
        return flags
