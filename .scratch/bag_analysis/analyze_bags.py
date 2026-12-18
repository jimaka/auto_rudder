import json
import math
import sys
from pathlib import Path

import numpy as np
import rosbag


POSE = "/localization/fusion_pose"
FEEDBACK = "/system/chassis_feedback"
COMMAND = "/control/control_cmd"


def finite(value):
    return float(value) if math.isfinite(float(value)) else np.nan


def angle_error(actual, target):
    return (actual - target + 180.0) % 360.0 - 180.0


def stats(values):
    values = np.asarray(values, dtype=float)
    values = values[np.isfinite(values)]
    if not len(values):
        return {}
    return {
        "min": float(np.min(values)),
        "p01": float(np.percentile(values, 1)),
        "p05": float(np.percentile(values, 5)),
        "median": float(np.median(values)),
        "mean": float(np.mean(values)),
        "p95": float(np.percentile(values, 95)),
        "p99": float(np.percentile(values, 99)),
        "max": float(np.max(values)),
        "std": float(np.std(values)),
    }


def topic_stats(times):
    if not times:
        return {"count": 0}
    times = np.asarray(times)
    gaps = np.diff(times)
    duration = float(times[-1] - times[0])
    return {
        "count": len(times),
        "duration_s": duration,
        "hz": float((len(times) - 1) / duration) if duration > 0 else 0.0,
        "max_gap_s": float(np.max(gaps)) if len(gaps) else 0.0,
        "p99_gap_s": float(np.percentile(gaps, 99)) if len(gaps) else 0.0,
    }


def masked_seconds(times, mask):
    if len(times) < 2:
        return 0.0
    dt = np.median(np.diff(times))
    return float(np.count_nonzero(mask) * dt)


def correlation(x, y):
    x = np.asarray(x, dtype=float)
    y = np.asarray(y, dtype=float)
    valid = np.isfinite(x) & np.isfinite(y)
    x = x[valid]
    y = y[valid]
    if len(x) < 10 or np.std(x) < 1e-12 or np.std(y) < 1e-12:
        return None
    return float(np.corrcoef(x, y)[0, 1])


def interp(times, values, targets):
    return np.interp(targets, times, values, left=np.nan, right=np.nan)


def analyze(folder):
    bag_path = next(folder.glob("raw_*.bag"))
    manifest = json.loads((folder / "manifest.json").read_text())
    data = {POSE: [], FEEDBACK: [], COMMAND: []}
    delays = {POSE: [], FEEDBACK: [], COMMAND: []}
    with rosbag.Bag(str(bag_path)) as bag:
        for topic, msg, stamp in bag.read_messages(topics=[POSE, FEEDBACK, COMMAND]):
            received = stamp.to_sec()
            header = msg.header.stamp.to_sec()
            if header:
                delays[topic].append(received - header)
            if topic == POSE:
                row = (
                    received, finite(msg.velocity.x), finite(msg.velocity.y),
                    finite(msg.angular_velocity.z) * 180.0 / math.pi,
                    finite(msg.rpy.yaw), finite(msg.linear_acceleration.x),
                    finite(msg.linear_acceleration.y),
                )
            elif topic == FEEDBACK:
                row = (
                    received, finite(msg.port_thruster_throttle),
                    finite(msg.port_thruster_angle), finite(msg.starboard_thruster_throttle),
                    finite(msg.starboard_thruster_angle), finite(msg.port_thruster_rpm),
                    finite(msg.starboard_thruster_rpm), finite(msg.driving_mode),
                )
            else:
                row = (
                    received, finite(msg.port_thruster_throttle), finite(msg.port_thruster_angle),
                    finite(msg.starboard_thruster_throttle), finite(msg.starboard_thruster_angle),
                )
            data[topic].append(row)

    arrays = {topic: np.asarray(rows, dtype=float) for topic, rows in data.items()}
    result = {
        "run_id": folder.name,
        "action_id": manifest["run"]["action_id"],
        "coverage_status": manifest.get("coverage_status"),
        "manifest_duration_s": manifest.get("duration_host_s"),
        "transition_mode": manifest.get("trial_sequence", {}).get("transition_mode"),
        "trim": manifest["run"].get("straight_trim"),
        "topics": {},
        "header_delay_s": {},
    }
    for topic, rows in data.items():
        times = [row[0] for row in rows]
        result["topics"][topic] = topic_stats(times)
        result["topics"][topic]["nonfinite_values"] = int(np.isnan(arrays[topic][:, 1:]).sum())
        result["header_delay_s"][topic] = stats(delays[topic])

    events = [json.loads(line) for line in (folder / "events.jsonl").read_text().splitlines() if line.strip()]
    result["events"] = [
        {"event": event["event"], "host_time_ns": event["host_time_ns"], "note": event["note"]}
        for event in events
    ]
    result["stage_count"] = sum(event["event"] == "trial_sequence_stage_start" for event in events)

    pose = arrays[POSE]
    feedback = arrays[FEEDBACK]
    command = arrays[COMMAND]
    if not len(pose) or not len(feedback):
        return result

    t = pose[:, 0]
    u, v, r = pose[:, 1], pose[:, 2], pose[:, 3]
    result["motion"] = {
        "u_mps": stats(u), "v_mps": stats(v), "r_degps": stats(r),
        "ax_mps2": stats(pose[:, 5]), "ay_mps2": stats(pose[:, 6]),
    }
    result["actual"] = {
        "port_throttle": stats(feedback[:, 1]), "port_angle": stats(feedback[:, 2]),
        "starboard_throttle": stats(feedback[:, 3]), "starboard_angle": stats(feedback[:, 4]),
        "port_rpm": stats(feedback[:, 5]), "starboard_rpm": stats(feedback[:, 6]),
    }

    if len(command):
        ct = command[:, 0]
        ft = feedback[:, 0]
        valid_command = (ct >= ft[0]) & (ct <= ft[-1])
        ct = ct[valid_command]
        command = command[valid_command]
        fi = np.searchsorted(ft, ct)
        fi = np.clip(fi, 1, len(ft) - 1)
        nearest = fi - (np.abs(ft[fi] - ct) > np.abs(ft[fi - 1] - ct))
        aligned = feedback[nearest]
        angle_errors = np.concatenate([
            angle_error(aligned[:, 2], command[:, 2]),
            angle_error(aligned[:, 4], command[:, 4]),
        ])
        throttle_errors = np.concatenate([
            aligned[:, 1] - command[:, 1], aligned[:, 3] - command[:, 3],
        ])
        result["tracking"] = {
            "abs_angle_error_deg": stats(np.abs(angle_errors)),
            "abs_throttle_error_pct": stats(np.abs(throttle_errors)),
            "command_port_throttle": stats(command[:, 1]),
            "command_port_angle": stats(command[:, 2]),
            "command_starboard_throttle": stats(command[:, 3]),
            "command_starboard_angle": stats(command[:, 4]),
            "unique_dual_commands": len(set(
                (row[1], row[2], row[3], row[4]) for row in command.tolist()
            )),
        }
        cmd_throttle = interp(ct, np.maximum(command[:, 1], command[:, 3]), t)
        cmd_angle = interp(ct, command[:, 2], t)
        valid_pose = (t >= ct[0]) & (t <= ct[-1])
        powered = valid_pose & (cmd_throttle > 1.0)
        zero = valid_pose & (cmd_throttle <= 0.0)
        result["excitation"] = {
            "powered_s": masked_seconds(t, powered),
            "surge_abs_ge_0p1_s": masked_seconds(t, powered & (np.abs(u) >= 0.1)),
            "yaw_abs_ge_0p2_s": masked_seconds(t, powered & (np.abs(r) >= 0.2)),
            "yaw_abs_ge_0p5_s": masked_seconds(t, powered & (np.abs(r) >= 0.5)),
            "sway_abs_ge_0p05_s": masked_seconds(t, powered & (np.abs(v) >= 0.05)),
            "zero_throttle_u_std": float(np.nanstd(u[zero])) if np.any(zero) else None,
            "zero_throttle_v_std": float(np.nanstd(v[zero])) if np.any(zero) else None,
            "zero_throttle_r_std": float(np.nanstd(r[zero])) if np.any(zero) else None,
            "cmd_throttle_abs_u_correlation": correlation(cmd_throttle[powered], np.abs(u[powered])),
            "cmd_angle_r_correlation": correlation(cmd_angle[powered], r[powered]),
        }
    return result


def main():
    root = Path(sys.argv[1])
    output = Path(sys.argv[2])
    results = []
    for folder in sorted(root.glob("20261218_*")):
        print("Analyzing", folder.name, file=sys.stderr, flush=True)
        results.append(analyze(folder))
    output.write_text(json.dumps(results, ensure_ascii=False, indent=2), encoding="utf-8")
    for r in results:
        pose = r["topics"].get(POSE, {})
        feedback = r["topics"].get(FEEDBACK, {})
        motion = r.get("motion", {})
        excitation = r.get("excitation", {})
        tracking = r.get("tracking", {})
        print("%s dur=%5.1f gap=%4.2f/%4.2f u=[%5.2f,%5.2f] r=[%6.2f,%6.2f] pow=%5.1f yaw=%5.1f ang95=%s stages=%d" % (
            r["run_id"], r["manifest_duration_s"], pose.get("max_gap_s", -1),
            feedback.get("max_gap_s", -1), motion.get("u_mps", {}).get("min", float("nan")),
            motion.get("u_mps", {}).get("max", float("nan")),
            motion.get("r_degps", {}).get("min", float("nan")),
            motion.get("r_degps", {}).get("max", float("nan")),
            excitation.get("powered_s", -1), excitation.get("yaw_abs_ge_0p2_s", -1),
            ("%.2f" % tracking.get("abs_angle_error_deg", {}).get("p95", float("nan"))),
            r["stage_count"],
        ))


if __name__ == "__main__":
    main()
