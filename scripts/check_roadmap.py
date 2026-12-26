#!/usr/bin/env python3
"""Check roadmap clearance on the SAVED occupancy map. usage: check_roadmap.py LAYOUT

Every vertex must allow turning on the spot. Every edge must be free for the swept body. A robot
standing on any vertex must leave room for another one driving any edge that does not touch it.
"""
import math
import sys
from pathlib import Path

import numpy as np
import yaml

from check_map import read_pgm

ROOT = Path(__file__).resolve().parents[1]
TURN_MARGIN, SIDE_MARGIN, PASS_MARGIN = 0.05, 0.12, 0.10


def main():
    name = sys.argv[1]
    config = yaml.safe_load((ROOT / "src/warehouse_description/config/layouts.yaml").read_text())
    layout, robot = config["layouts"][name], config["robot"]
    radius = math.hypot(robot["length"], robot["width"]) / 2
    path = ROOT / f"src/warehouse_bringup/maps/{name}.yaml"
    meta = yaml.safe_load(path.read_text())
    grid = read_pgm(path.parent / meta["image"])
    rows, cols = np.nonzero(grid < 250)  # occupied or unknown
    x = meta["origin"][0] + (cols + 0.5) * meta["resolution"]
    y = meta["origin"][1] + (grid.shape[0] - rows - 0.5) * meta["resolution"]
    a = layout["aisle"]
    points = {n: tuple(p[:2]) for n, p in layout["stations"].items()}
    points["aisle"] = ((a["min_x"] + a["max_x"]) / 2, (a["min_y"] + a["max_y"]) / 2)

    def to_segment(px, py, p, q):
        dx, dy = q[0] - p[0], q[1] - p[1]
        t = np.clip(((px - p[0]) * dx + (py - p[1]) * dy) / max(dx * dx + dy * dy, 1e-9), 0, 1)
        return np.hypot(px - p[0] - t * dx, py - p[1] - t * dy)

    problems = []
    for n, p in points.items():
        c = float(np.hypot(x - p[0], y - p[1]).min())
        if c < radius + TURN_MARGIN:
            problems.append(f"{n}: {c:.2f} m to an obstacle, turning needs {radius + TURN_MARGIN:.2f}")
    worst = math.inf
    for p, q in layout["roadmap"]:
        c = float(to_segment(x, y, points[p], points[q]).min())
        worst = min(worst, c)
        if c < robot["width"] / 2 + SIDE_MARGIN:
            problems.append(f"{p}-{q}: {c:.2f} m side clearance")
        for n, v in points.items():
            if n in (p, q) or {n, p, q} & {"aisle"}:
                continue  # the aisle is exclusive, so nobody passes a robot there
            d = float(to_segment(np.array([v[0]]), np.array([v[1]]), points[p], points[q])[0])
            if d < 2 * radius + PASS_MARGIN:
                problems.append(f"{n} is {d:.2f} m from edge {p}-{q}, passing needs {2 * radius + PASS_MARGIN:.2f}")
    print(f"{name}: {len(points)} vertices, {len(layout['roadmap'])} edges, tightest edge {worst:.2f} m")
    print("\n".join(problems) or "roadmap clear")
    sys.exit(bool(problems))


if __name__ == "__main__":
    main()
