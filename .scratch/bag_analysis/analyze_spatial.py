import json
import math
import sys
from pathlib import Path

import numpy as np
import rosbag


POSE = "/localization/fusion_pose"
COMMAND = "/control/control_cmd"


def percentile(values, q):
    return float(np.percentile(values, q)) if len(values) else None


def analyze(folder):
    pose = []
    commands = []
    with rosbag.Bag(str(next(folder.glob("raw_*.bag")))) as bag:
        for topic, msg, stamp in bag.read_messages(topics=[POSE, COMMAND]):
            if topic == POSE:
                pose.append((msg.header.stamp.to_sec(), msg.position.x, msg.position.y,
                             msg.velocity.x, msg.velocity.y, msg.angular_velocity.z))
            else:
                commands.append((msg.header.stamp.to_sec(), msg.port_thruster_throttle,
                                 msg.starboard_thruster_throttle))
    pose = np.asarray(pose)
    commands = np.asarray(commands)
    t = pose[:, 0]
    xy = pose[:, 1:3]
    speed = np.linalg.norm(pose[:, 3:5], axis=1)
    rate = np.abs(pose[:, 5])
    steps = np.linalg.norm(np.diff(xy, axis=0), axis=1)
    dt = np.diff(t)
    plausible = (dt > 0) & (steps < 2.0)
    path_length = float(np.sum(steps[plausible]))
    displacement = np.linalg.norm(xy - xy[0], axis=1)
    bbox = np.ptp(xy, axis=0)
    turning = (rate > math.radians(0.2)) & (speed > 0.1)
    radii = speed[turning] / rate[turning]
    zero_distance = 0.0
    if len(commands):
        throttle = np.maximum(commands[:, 1], commands[:, 2])
        zero = throttle <= 0
        transitions = np.flatnonzero(zero[1:] & ~zero[:-1]) + 1
        if len(transitions):
            start = commands[transitions[-1], 0]
            mask = t >= start
            zero_distance = float(np.linalg.norm(xy[np.flatnonzero(mask)[-1]] - xy[np.flatnonzero(mask)[0]]))
    return {
        "run_id": folder.name,
        "path_length_m": path_length,
        "bbox_x_m": float(bbox[0]),
        "bbox_y_m": float(bbox[1]),
        "bbox_diagonal_m": float(np.linalg.norm(bbox)),
        "max_range_m": float(np.max(displacement)),
        "p99_range_m": percentile(displacement, 99),
        "final_range_m": float(displacement[-1]),
        "last_zero_command_displacement_m": zero_distance,
        "turn_radius_median_m": percentile(radii, 50),
        "turn_radius_p25_m": percentile(radii, 25),
        "turn_radius_p75_m": percentile(radii, 75),
        "turning_speed_median_mps": percentile(speed[turning], 50),
        "turning_rate_median_degps": percentile(np.degrees(rate[turning]), 50),
        "position_jump_count": int(np.count_nonzero((steps >= 2.0) & (dt > 0))),
    }


def main():
    root = Path(sys.argv[1])
    output = Path(sys.argv[2])
    results = [analyze(folder) for folder in sorted(root.glob("20261218_*"))]
    output.write_text(json.dumps(results, indent=2), encoding="utf-8")
    for r in results:
        print("%s path=%6.0f bbox=%5.0fx%-5.0f range=%5.0f final=%5.0f R=%6.0f V=%4.1f zero=%5.0f jumps=%d" % (
            r["run_id"], r["path_length_m"], r["bbox_x_m"], r["bbox_y_m"],
            r["max_range_m"], r["final_range_m"], r["turn_radius_median_m"] or -1,
            r["turning_speed_median_mps"] or -1, r["last_zero_command_displacement_m"],
            r["position_jump_count"]))


if __name__ == "__main__":
    main()
