import json
import sys
from pathlib import Path

import numpy as np
import rosbag


def convex_hull(points):
    points = sorted(set((round(float(x), 3), round(float(y), 3)) for x, y in points))
    if len(points) <= 2:
        return points

    def cross(origin, a, b):
        return ((a[0] - origin[0]) * (b[1] - origin[1])
                - (a[1] - origin[1]) * (b[0] - origin[0]))

    lower = []
    for point in points:
        while len(lower) >= 2 and cross(lower[-2], lower[-1], point) <= 0:
            lower.pop()
        lower.append(point)
    upper = []
    for point in reversed(points):
        while len(upper) >= 2 and cross(upper[-2], upper[-1], point) <= 0:
            upper.pop()
        upper.append(point)
    return lower[:-1] + upper[:-1]


def bounds(points):
    array = np.asarray(points)
    minimum = array.min(axis=0)
    maximum = array.max(axis=0)
    center = (minimum + maximum) / 2
    return {
        "min_x": float(minimum[0]), "min_y": float(minimum[1]),
        "max_x": float(maximum[0]), "max_y": float(maximum[1]),
        "center_x": float(center[0]), "center_y": float(center[1]),
        "width_m": float(maximum[0] - minimum[0]),
        "height_m": float(maximum[1] - minimum[1]),
    }


def main():
    root = Path(sys.argv[1])
    output = Path(sys.argv[2])
    tracks = []
    groups = {}
    all_points = []
    for folder in sorted(root.glob("20261218_*")):
        points = []
        with rosbag.Bag(str(next(folder.glob("raw_*.bag")))) as bag:
            for _, msg, _ in bag.read_messages(topics=["/localization/fusion_pose"]):
                points.append((msg.position.x, msg.position.y))
        action = folder.name.split("_")[2]
        group = groups.setdefault(action[0], [])
        group.extend(points)
        all_points.extend(points)
        tracks.append({
            "run_id": folder.name,
            "start": points[0],
            "end": points[-1],
            "bounds": bounds(points),
            "points": points[::100] + [points[-1]],
        })
    area = bounds(all_points)
    margin = 50.0
    rectangle = {
        "center_x": area["center_x"], "center_y": area["center_y"],
        "width_m": area["width_m"] + 2 * margin,
        "height_m": area["height_m"] + 2 * margin,
        "margin_m": margin,
    }
    payload = {
        "coordinate_frame": "fusion_pose_local_xy_m",
        "run_count": len(tracks),
        "bounds": area,
        "operational_rectangle": {
            "center_x": area["center_x"], "center_y": area["center_y"],
            "width_m": area["width_m"], "height_m": area["height_m"],
            "warning_margin_m": margin,
        },
        "outer_reference_rectangle": rectangle,
        "convex_hull": convex_hull(all_points[::100]),
        "groups": {name: bounds(points) for name, points in sorted(groups.items())},
        "tracks": tracks,
    }
    output.write_text(json.dumps(payload, ensure_ascii=False, indent=2), encoding="utf-8")
    print(json.dumps({"bounds": area, "recommended_rectangle": rectangle,
                      "groups": payload["groups"], "hull_points": len(payload["convex_hull"])},
                     ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
