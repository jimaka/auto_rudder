import json
import sys
from pathlib import Path

import numpy as np


def groups(data, prefix):
    names = data[prefix + "_names"]
    starts = data[prefix + "_starts"]
    lengths = data[prefix + "_lengths"]
    points = data[prefix + "_points"]
    return [
        {
            "name": str(name),
            "points": [[round(float(x), 6), round(float(y), 6)]
                       for x, y in points[start:start + length]],
        }
        for name, start, length in zip(names, starts, lengths)
    ]


def main():
    source = Path(sys.argv[1])
    output = Path(sys.argv[2])
    data = np.load(source)
    payload = {
        "schema_version": 1,
        "map_version": str(data["map_version"]),
        "projection": str(data["projection"]),
        "offset": [float(value) for value in data["offset"]],
        "coordinate_frame": "projected_local_xy_m",
        "source": "ship_rl/data/MeiHuXian/boundaries.npz",
        "boundaries": groups(data, "boundary"),
        "obstacles": groups(data, "bridge"),
        "zones": groups(data, "zone"),
    }
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(json.dumps(payload, ensure_ascii=False, separators=(",", ":")),
                      encoding="utf-8")


if __name__ == "__main__":
    main()
