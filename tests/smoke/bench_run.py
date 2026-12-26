#!/usr/bin/env python3
"""Observe one benchmark run. usage: bench_run.py SCENARIO.yaml MODE REPORT.json [BAG_DIR]

Adds the scenario's obstacle schedule and memory sampling to the truth-based observer.
"""
import json
import math
import os
import signal
import subprocess
import sys
import threading
import time
from pathlib import Path

import yaml

from navlib import Session
from observe import Observer


def run_memory_mib():
    """Proportional memory of every process that belongs to this run."""
    total, mark = 0, f"GZ_PARTITION={os.environ['GZ_PARTITION']}".encode()
    for d in Path("/proc").iterdir():
        if d.name.isdigit():
            try:
                if mark in (d / "environ").read_bytes().split(b"\0"):
                    total += next(int(x.split()[1]) for x in (d / "smaps_rollup").read_text().splitlines()
                                  if x.startswith("Pss:"))
            except (OSError, StopIteration):
                pass
    return total / 1024


class Bench(Observer):
    def begin(self):
        self.memory, self.obstacle_log, self.stop, self.busy = [], [], threading.Event(), None
        self.waiting = [dict(o, state="off") for o in self.scenario.get("obstacles", [])]
        threading.Thread(target=self.watch_memory, daemon=True).start()

    def watch_memory(self):
        while not self.stop.wait(10):
            self.memory.append(run_memory_mib())

    def background(self, call, *args):
        """Gazebo service calls take about a second; keep receiving messages meanwhile."""
        def work():
            try:
                call(Session, *args)
            except Exception as e:  # noqa: BLE001 - recorded, the run goes on
                self.obstacle_log.append({"error": repr(e)})
        self.busy = threading.Thread(target=work, daemon=True)
        self.busy.start()

    def hook(self, now):
        started = [e["t"] for e in self.events if e["type"] == "scenario_started"]
        if not started or (self.busy and self.busy.is_alive()):
            return
        t = now - started[0]
        for o in self.waiting:
            if o["state"] == "off" and t >= o["at"]:
                # Never drop it onto a robot: wait until every body is at least 0.7 m away.
                if all(math.hypot(p[1] - o["x"], p[2] - o["y"]) > 0.7 for p in self.pose.values()):
                    o.update(state="on", placed=t)
                    self.background(Session.add_box, o["name"], o["x"], o["y"], o["sx"], o["sy"])
                    self.obstacle_log.append({"placed": round(t, 1)})
                    return
            elif o["state"] == "on" and t >= o["placed"] + o["for"]:
                o["state"] = "gone"
                self.background(lambda _, name: Session.remove(_, name), o["name"])
                self.obstacle_log.append({"removed": round(t, 1)})
                return


def main():
    scenario = yaml.safe_load(Path(sys.argv[1]).read_text())
    watcher = Bench(scenario, sys.argv[2])
    watcher.begin()
    recorder = None
    if len(sys.argv) > 4:
        topics = ["/fleet/events", "/zone/state", *(f"/ground_truth/{r}" for r in scenario["robots"])]
        recorder = subprocess.Popen(["ros2", "bag", "record", "-s", "mcap", "-o", sys.argv[4], "--topics", *topics],
                                    stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    wall = time.clock_gettime(time.CLOCK_MONOTONIC_RAW)
    report = watcher.run()
    watcher.stop.set()
    if recorder:
        recorder.send_signal(signal.SIGINT)
        try:
            recorder.wait(15)
        except subprocess.TimeoutExpired:
            recorder.kill()
    report.update(wall_s=round(time.clock_gettime(time.CLOCK_MONOTONIC_RAW) - wall, 1), arm=sys.argv[2],
                  peak_memory_mib=round(max(watcher.memory)) if watcher.memory else None,
                  obstacle_log=watcher.obstacle_log)
    with open(sys.argv[3], "x") as f:
        json.dump(report, f)
    sys.exit(0 if report["end_reason"] in ("all jobs terminal", "horizon") else 1)


if __name__ == "__main__":
    main()
