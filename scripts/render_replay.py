#!/usr/bin/env python3
"""Render a video from logged Gazebo runs. This is a drawing of recorded positions, not simulator footage.

render_replay.py OUT.mp4 REPORT.json [REPORT2.json] [--speed 4] [--title A --title B] [--still SECONDS]
"""
import argparse
import bisect
import json
import math
import re
import subprocess
from pathlib import Path

import matplotlib
import yaml

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.patches import Polygon, Rectangle  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
CONFIG = yaml.safe_load((ROOT / "src/warehouse_description/config/layouts.yaml").read_text())
COLORS = {"r1": "#257de0", "r2": "#f47230", "r3": "#00b894"}
INK, MUTED = "#191919", "#666666"
SHOWN = {"granted": "{robot} may enter the aisle", "released": "{robot} has left the aisle",
         "completed": "{robot} finished {id}", "failed": "{robot} failed: {detail}",
         "delay_detected": "delay detected: {robot}", "stale_leg": "{robot} refused old command",
         "denied": "entry denied to {robot}", "guard_stop": "{robot} stopped at the aisle"}


class Run:
    def __init__(self, path, title):
        r = json.loads(Path(path).read_text())
        self.title, self.start = title, r["path_start"]
        self.paths = {k: [[p[0] - self.start, *p[1:]] for p in v] for k, v in r["paths"].items()}
        self.times = {k: [p[0] for p in v] for k, v in self.paths.items()}
        self.end, self.guarded = r["simulated_s"], r["mode"] == "guarded"
        self.events, self.contacts = r["events"], r["contact_episodes"]
        self.layout = CONFIG["layouts"]["aisle" if r["aisle_occupied_s"] else "open"]
        self.plans = [e for e in self.events if e["source"] == "schedule"]

    def pose(self, robot, t):
        i = min(max(bisect.bisect_right(self.times[robot], t) - 1, 0), len(self.paths[robot]) - 1)
        return self.paths[robot][i][1:], i

    def zone(self, t):
        holder, queue = None, []
        for e in self.events:
            if e["t"] > t or e["source"] != "zone":
                continue
            if e["type"] == "requested" and e["robot"] not in queue:
                queue.append(e["robot"])
            elif e["type"] == "granted":
                holder, queue = e["robot"], [q for q in queue if q != e["robot"]]
            elif e["type"] == "released":
                holder = None
        return holder, queue

    def captions(self, t, count=3):
        out = []
        for e in self.events:
            if e["t"] <= t and e["type"] in SHOWN and e["source"] in ("zone", "agent", "schedule"):
                if e["type"] == "released" and e["source"] != "zone":
                    continue
                out.append(f"{e['t']:6.1f} s  " + SHOWN[e["type"]].format(**e))
            elif e["t"] <= t and e["type"] == "plan":
                out.append(f"{e['t']:6.1f} s  plan {e['detail'].split()[0]} issued")
        return out[-count:]

    def predictions(self, t, count=5):
        """Planned and observed arrival of the latest legs, as logged by the schedule executor."""
        rows = []
        for e in self.plans:
            m = re.match(r"#(\d+) at (\S+) planned=([\d.]+) actual=([\d.]+)", e["detail"])
            if e["type"] == "leg_done" and m and e["t"] <= t:
                late = float(m[4]) - float(m[3])
                rows.append(f"{e['robot']} {m[2]:<11} planned {float(m[3]):5.1f}  observed {float(m[4]):5.1f}  {late:+5.1f} s")
        return rows[-count:]


def body(x, y, a):
    length, width = CONFIG["robot"]["length"] / 2, CONFIG["robot"]["width"] / 2
    c, s = math.cos(a), math.sin(a)
    return [(x + c * i * length - s * j * width, y + s * i * length + c * j * width)
            for i, j in ((1, 1), (-1, 1), (-1, -1), (1, -1))]


def draw(ax, run, t):
    ax.clear()
    ax.set(xlim=(-6.2, 6.2), ylim=(-7.0, 4.9), aspect="equal")
    ax.axis("off")
    for _, x, y, w, h in run.layout["common"] + run.layout["boxes"]:
        ax.add_patch(Rectangle((x - w / 2, y - h / 2), w, h, color="#9a9a9a", lw=0))
    shown = min(t, run.end)
    holder, queue = run.zone(shown)
    a = run.layout["aisle"]
    if a:
        color = COLORS.get(holder, "#dddddd") if run.guarded else "#dddddd"
        ax.add_patch(Rectangle((a["min_x"], a["min_y"]), a["max_x"] - a["min_x"], a["max_y"] - a["min_y"], color=color,
                               alpha=0.3, lw=0))
    for r in run.paths:
        (x, y, yaw), i = run.pose(r, shown)
        trail = run.paths[r][max(0, i - 60):i + 1]
        ax.plot([p[1] for p in trail], [p[2] for p in trail], color=COLORS[r], lw=1.6, alpha=0.45)
        ax.add_patch(Polygon(body(x, y, yaw), color=COLORS[r], lw=0, zorder=3))
        ax.plot([x, x + 0.2 * math.cos(yaw)], [y, y + 0.2 * math.sin(yaw)], color="white", lw=2, zorder=4)
        ax.text(x, y + 0.42, r, ha="center", fontsize=9, color=INK, zorder=5)
    ax.text(-6.1, 4.45, run.title, fontsize=11, color=INK, weight="bold")
    ax.text(6.1, 4.45, f"{shown:.1f} s" + (" (ended)" if t > run.end else ""), fontsize=11, color=INK, ha="right",
            family="monospace")
    line = -4.6
    if a:
        text = f"aisle holder: {holder or 'none'}   waiting: {', '.join(queue) or 'nobody'}" if run.guarded else \
            "no reservations: robots enter the aisle when they like"
        ax.text(-6.1, line, text, fontsize=9.5, color=INK)
    for row in (run.predictions(shown) if run.plans else run.captions(shown)):
        line -= 0.45
        ax.text(-6.1, line, row, fontsize=7.6 if run.plans else 8.5, color=MUTED, family="monospace")
    if run.plans:
        for k, row in enumerate(run.captions(shown, 4)):
            ax.text(1.35, -5.05 - 0.45 * k, row, fontsize=7.6, color=MUTED, family="monospace")
    if run.contacts and run.contacts != "unavailable":
        hits = sum(c["t"] - run.start <= shown for c in run.contacts if set(c["pair"]) <= set(run.paths))
        if hits:
            ax.text(6.1, -4.6, f"robot contacts: {hits}", fontsize=9.5, color="#dc3c3d", ha="right", weight="bold")


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("out", type=Path)
    p.add_argument("reports", nargs="+")
    p.add_argument("--title", action="append", default=[])
    p.add_argument("--speed", type=float, default=4.0)
    p.add_argument("--fps", type=int, default=15)
    p.add_argument("--still", type=float, help="write one PNG at this simulated time instead of a video")
    a = p.parse_args()
    if a.out.exists():
        raise SystemExit(f"refusing to overwrite {a.out}")
    runs = [Run(f, t) for f, t in zip(a.reports, a.title + [Path(f).stem for f in a.reports[len(a.title):]])]
    fig, axes = plt.subplots(1, len(runs), figsize=(6.4 * len(runs), 6.4), squeeze=False, dpi=100)
    fig.subplots_adjust(0.01, 0.05, 0.99, 0.99, 0.02)
    note = "Replay drawn from logged Gazebo positions (simulation, " + f"{a.speed:g}x simulated time)"
    fig.text(0.5, 0.015, note, ha="center", fontsize=9, color=MUTED)

    def frame(t):
        for ax, run in zip(axes[0], runs):
            draw(ax, run, t)
        fig.canvas.draw()
        return bytes(fig.canvas.buffer_rgba())
    if a.still is not None:
        frame(a.still)
        fig.savefig(a.out)
        return
    end = max(r.end for r in runs) + 2 * a.speed
    w, h = fig.canvas.get_width_height()
    encoder = subprocess.Popen(["ffmpeg", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgba", "-s", f"{w}x{h}",
                                "-r", str(a.fps), "-i", "-", "-c:v", "libx264", "-pix_fmt", "yuv420p", "-crf", "26",
                                "-movflags", "+faststart", str(a.out)], stdin=subprocess.PIPE)
    for k in range(int(end / a.speed * a.fps)):
        encoder.stdin.write(frame(k * a.speed / a.fps))
    encoder.stdin.close()
    if encoder.wait():
        raise SystemExit("ffmpeg failed")
    print(a.out)


if __name__ == "__main__":
    main()
