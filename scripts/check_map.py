#!/usr/bin/env python3
"""Compare a saved occupancy map with the known layout. usage: check_map.py LAYOUT MAP.yaml"""
import hashlib
import json
import sys
from pathlib import Path

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[1]


def read_pgm(path):
    data = path.read_bytes()
    fields, pos = [], 0
    while len(fields) < 4:
        end = data.index(b"\n", pos)
        line = data[pos:end].split(b"#")[0]
        fields += line.split()
        pos = end + 1
    width, height = int(fields[1]), int(fields[2])
    return np.frombuffer(data, np.uint8, width * height, pos).reshape(height, width)


def main():
    layout_name, path = sys.argv[1], Path(sys.argv[2])
    config = yaml.safe_load((ROOT / "src/warehouse_description/config/layouts.yaml").read_text())
    layout = config["layouts"][layout_name]
    meta = yaml.safe_load(path.read_text())
    image = path.parent / meta["image"]
    grid = read_pgm(image)
    res, (ox, oy) = meta["resolution"], meta["origin"][:2]
    rows, cols = np.nonzero(grid < 50)
    x = ox + (cols + 0.5) * res
    y = oy + (grid.shape[0] - rows - 0.5) * res

    # Signed distance from each occupied cell to the nearest box surface.
    boxes = [(bx - sx / 2, by - sy / 2, bx + sx / 2, by + sy / 2)
             for _, bx, by, sx, sy in layout["common"] + layout["boxes"]]
    best = np.full(x.shape, np.inf)
    for x0, y0, x1, y1 in boxes:
        dx, dy = np.maximum(x0 - x, x - x1), np.maximum(y0 - y, y - y1)
        outside = np.hypot(np.maximum(dx, 0), np.maximum(dy, 0))
        best = np.minimum(best, np.abs(outside + np.minimum(np.maximum(dx, dy), 0)))
    # Observable perimeter: sample every face that borders open floor. A face looking into a slot
    # narrower than the robot (behind a shelf that stands near a wall) cannot be scanned.
    def covered(px, py, own, margin):
        return any(j != own and b[0] - margin <= px <= b[2] + margin
                   and b[1] - margin <= py <= b[3] + margin for j, b in enumerate(boxes))

    seen, missing, skipped = 0, [], 0
    width = config["robot"]["width"]
    for i, (x0, y0, x1, y1) in enumerate(boxes):
        for ax, ay, bx, by, nx, ny in ((x0, y0, x1, y0, 0, -1), (x1, y0, x1, y1, 1, 0),
                                       (x1, y1, x0, y1, 0, 1), (x0, y1, x0, y0, -1, 0)):
            for t in np.linspace(0, 1, max(2, int(np.hypot(bx - ax, by - ay) / 0.1))):
                px, py = ax + t * (bx - ax), ay + t * (by - ay)
                if abs(px) > 6.01 or abs(py) > 4.01 or covered(px, py, i, 0.05):
                    continue
                if any(covered(px + d * nx, py + d * ny, i, 0) for d in np.arange(0.05, width, 0.05)):
                    skipped += 1
                elif (np.hypot(x - px, y - py) < 0.15).any():
                    seen += 1
                else:
                    missing.append([round(px, 2), round(py, 2)])
    total = seen + len(missing)
    report = {
        "layout": layout_name, "resolution_m": res, "origin": meta["origin"],
        "size_cells": list(grid.shape[::-1]), "occupied_cells": int(len(x)),
        "median_error_m": round(float(np.median(best)), 4),
        "p95_error_m": round(float(np.percentile(best, 95)), 4),
        "stray_cells_over_0.15m": int((best > 0.15).sum()),
        "perimeter_seen": round(seen / total, 4), "unobservable_slot_samples": skipped,
        "missing_points": missing,
        "sha256_image": hashlib.sha256(image.read_bytes()).hexdigest(),
        "sha256_yaml": hashlib.sha256(path.read_bytes()).hexdigest()}
    report["passed"] = (report["p95_error_m"] <= 0.10 and report["perimeter_seen"] >= 0.97
                        and report["stray_cells_over_0.15m"] <= 0.02 * len(x))
    print(json.dumps(report))
    sys.exit(0 if report["passed"] else 1)


if __name__ == "__main__":
    main()
