#!/usr/bin/env python3
"""Animate planner results side by side (discrete simulation, not Gazebo).

usage: render_mapf.py PLAN.json OUT.gif [--solvers independent,prioritized,cbs] [--fps 10]
"""
import argparse
import json
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.animation import FuncAnimation, PillowWriter  # noqa: E402
from matplotlib.patches import Rectangle  # noqa: E402

COLORS = ["#257de0", "#f47230", "#00b894", "#f2a600", "#ee7fac", "#008a17", "#6a4ce2", "#ec4647"]
NAMES = {"independent": "Everyone takes the shortest path", "prioritized": "Prioritized planning",
         "cbs": "Conflict-Based Search"}
STEPS = 5  # frames per move


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("plan", type=Path)
    p.add_argument("out", type=Path)
    p.add_argument("--solvers", default="independent,prioritized,cbs")
    p.add_argument("--fps", type=int, default=10)
    a = p.parse_args()
    if a.out.exists():
        raise SystemExit(f"refusing to overwrite {a.out}")
    data = json.loads(a.plan.read_text())
    at = [(v["x"], v["y"]) for v in data["graph"]["vertices"]]
    found = {r["solver"]: r for r in data["results"]}
    results = [found[s] for s in a.solvers.split(",")]
    if len(data["agents"]) > len(COLORS):
        raise SystemExit("too many agents to tell apart by colour")
    xs, ys = [x for x, _ in at], [y for _, y in at]
    width, height = max(xs) - min(xs) + 1, max(ys) - min(ys) + 1
    fig, axes = plt.subplots(1, len(results), figsize=(4.1 * len(results), 4.1 * height / width + 1.1), squeeze=False, dpi=80)
    free, panels = set(at), []
    for ax, r in zip(axes[0], results):
        ax.set(xlim=(min(xs) - .6, max(xs) + .6), ylim=(max(ys) + .6, min(ys) - .6), aspect="equal")
        ax.axis("off")
        for i in range(int(width)):
            for j in range(int(height)):
                cell = (min(xs) + i, min(ys) + j)
                ax.add_patch(Rectangle((cell[0] - .48, cell[1] - .48), .96, .96, lw=0,
                                       color="#f0f0f0" if cell in free else "#9a9a9a"))
        solved = r["status"] == "solved"
        ax.set_title(NAMES[r["solver"]], fontsize=11, color="#191919")
        text = f"no plan: {r['status'].replace('_', ' ')}" if not solved else f"total arrival time {r['sum_of_costs']}"
        crash = r.get("checker", {}).get("conflict_count", 0)
        ax.text(.5, -.04, text + (f", {crash} collisions" if crash else ", no collisions" if solved else ""), ha="center",
                va="top", transform=ax.transAxes, fontsize=10, color="#dc3c3d" if crash or not solved else "#191919")
        dots = []
        for k, agent in enumerate(data["agents"]):
            gx, gy = at[agent["goal"]]
            ax.add_patch(Rectangle((gx - .4, gy - .4), .8, .8, fill=False, ec=COLORS[k], lw=1.6))
            x, y = at[agent["start"]]
            dots.append((ax.scatter([x], [y], s=150, color=COLORS[k], zorder=3), ax.text(x, y, str(k + 1), ha="center",
                         va="center", color="white", fontsize=8, zorder=4)))
        hit = ax.scatter([], [], s=520, facecolors="none", edgecolors="#dc3c3d", linewidths=2.5, zorder=5)
        panels.append((r, dots, hit))
    clock = fig.text(.5, .02, "", ha="center", fontsize=10, color="#666666")
    end = max(len(path) for r in results for path in r.get("paths", [[0]])) - 1

    def frame(n):
        t = min(n / STEPS, end)
        tick, part = int(t), t - int(t)
        for r, dots, hit in panels:
            for k, (dot, label) in enumerate(dots):
                if "paths" not in r:
                    continue
                path = r["paths"][k]
                (x0, y0), (x1, y1) = (at[path[min(tick + d, len(path) - 1)]] for d in (0, 1))
                x, y = x0 + (x1 - x0) * part, y0 + (y1 - y0) * part
                dot.set_offsets([[x, y]])
                label.set_position((x, y))
            now = [c for c in r.get("checker", {}).get("conflicts", []) if abs(c["tick"] - t) < .7]
            spots = [((at[c["at"][0]][0] + at[c["at"][1]][0]) / 2, (at[c["at"][0]][1] + at[c["at"][1]][1]) / 2)
                     if c["kind"] == "swap" else at[c["at"][0]] for c in now]
            hit.set_offsets(spots if spots else [[-99, -99]])
        clock.set_text(f"step {tick}   (planner animation on a grid, not a Gazebo run)")
        return []
    fig.subplots_adjust(.01, .13, .99, .9, .04)
    FuncAnimation(fig, frame, frames=(end + 2) * STEPS).save(a.out, writer=PillowWriter(fps=a.fps))
    print(a.out)


if __name__ == "__main__":
    main()
