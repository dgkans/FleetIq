#!/usr/bin/env python3
"""Milestone B gate. usage: schedule_gate.py nominal|delay SCENARIO REPORT.json BAG_DIR

nominal  pause the simulation for 5 wall seconds in mid-mission, then resume
delay    slow the first robot to a crawl inside the aisle; later send an outdated leg command
"""
import json
import math
import signal
import subprocess
import sys
import time
from pathlib import Path

import yaml
from nav2_msgs.msg import SpeedLimit
from warehouse_msgs.srv import ExecuteLeg

from navlib import Session
from observe import CONFIG, Observer

SLOW, SLOW_FOR = 12.0, 45.0  # percent of full speed, simulated seconds


class Gate(Observer):
    kind, log, stage = "", {}, 0

    def limit(self, robot, percent):
        m = SpeedLimit()
        m.percentage, m.speed_limit = True, percent
        self.speed[robot].publish(m)

    def prepare(self):
        self.speed = {r: self.node.create_publisher(SpeedLimit, f"/{r}/speed_limit", 1) for r in self.robots}
        self.legs = {r: self.node.create_client(ExecuteLeg, f"/{r}/execute_leg") for r in self.robots}

    def hook(self, now):
        inside = [r for r, v in self.intervals.items() if now - v[-1][1] < 0.3]
        if self.stage == 0 and inside:
            self.stage, self.robot = 1, inside[0]
            self.log.update(robot=inside[0], injected=now)
            if self.kind == "delay":
                self.limit(inside[0], SLOW)
            else:
                world = "/world/warehouse/control"
                Session.gz_service(world, "gz.msgs.WorldControl", "pause: true")
                time.sleep(5)
                Session.gz_service(world, "gz.msgs.WorldControl", "pause: false")
                self.log["paused_wall_s"] = 5
        elif self.stage == 1 and self.kind == "delay":
            if any(e["type"] == "plan" and e["detail"].startswith("v2") for e in self.events):
                self.stage, self.asked = 2, now
                other = next(r for r in self.robots if r != self.robot)
                self.log.update(stale_to=other, stale_sent=now, stale_pose=self.pose[other][1:3])
                request = ExecuteLeg.Request(version=1, seq=99, cross=True, origin="east_gate", target="west_gate")
                self.future = self.legs[other].call_async(request)
        elif self.stage == 2 and self.future.done():
            self.log["stale_reply"] = self.future.result().state
            self.stage = 3
        if self.kind == "delay" and "restored" not in self.log and "injected" in self.log \
                and now > self.log["injected"] + SLOW_FOR:
            self.limit(self.robot, 100.0)
            self.log["restored"] = now


def deviation(report):
    """Largest distance between the driven path and the roadmap once the robots are staged."""
    layout = CONFIG["layouts"]["aisle"]
    p = {n: v[:2] for n, v in layout["stations"].items()}
    p["aisle"] = (0.0, 0.0)
    staged = next(e["t"] for e in report["events"] if e["type"] == "staged") + report["path_start"]

    def distance(x, y, a, b):
        d = b[0] - a[0], b[1] - a[1]
        t = max(0, min(1, ((x - a[0]) * d[0] + (y - a[1]) * d[1]) / (d[0] ** 2 + d[1] ** 2)))
        return math.hypot(x - a[0] - t * d[0], y - a[1] - t * d[1])
    return {r: round(max(min(distance(x, y, p[a], p[b]) for a, b in layout["roadmap"])
                         for t, x, y, _ in path if t > staged), 3) for r, path in report["paths"].items()}


def main():
    kind, scenario, out, bag = sys.argv[1:5]
    g = Gate(yaml.safe_load(Path(scenario).read_text()), "guarded")
    g.kind = kind
    g.prepare()
    robots = g.robots
    recorder = subprocess.Popen(
        ["ros2", "bag", "record", "-s", "mcap", "-o", bag, "--topics", "/clock", "/fleet/events", "/fleet/schedule",
         "/fleet/heartbeats", "/zone/state"] + [f"/{r}/cmd_vel" for r in robots]
        + [f"/ground_truth/{r}" for r in robots], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    try:
        report = g.run()
    finally:
        recorder.send_signal(signal.SIGINT)
        recorder.wait(20)
    ev = report.get("events", [])
    kinds = [e["type"] for e in ev]
    checks = {"injected": "injected" in g.log, "mission_finished": "finished" in kinds,
              "no_robot_contact": report.get("contact_episodes") == [],
              "no_dual_occupancy": report.get("dual_occupancy_samples") == 0,
              "no_entry_without_grant": report.get("entries_without_grant") == 0}
    if "staged" in kinds:
        report["roadmap_deviation_m"] = deviation(report)
        checks["stays_near_roadmap"] = max(report["roadmap_deviation_m"].values()) < 0.45
    if kind == "nominal":
        checks["pause_causes_no_alarm"] = kinds.count("plan") == 1 and not any(
            "heartbeat lost" in e["detail"] for e in ev)
    else:
        checks["replanned"] = "delay_detected" in kinds and kinds.count("plan") >= 2
        checks["stale_command_refused"] = g.log.get("stale_reply") == ExecuteLeg.Response.REJECTED
        t = [e["t"] for e in ev if e["type"] == "granted"]
        exit_t = report["aisle_occupied_s"].get(g.log.get("robot"), [[0, math.inf]])[0][1]
        checks["others_kept_out_until_exit"] = len(t) == 2 and t[1] >= exit_t
    report.update(gate=kind, log=g.log, checks=checks, passed=all(checks.values()))
    with open(out, "x") as f:
        json.dump(report, f)
    print(kind, "PASS" if report["passed"] else "FAIL", json.dumps(checks))
    print({k: report.get(k) for k in ("end_reason", "simulated_s", "real_time_factor", "roadmap_deviation_m",
                                      "aisle_occupied_s", "min_centre_distance_m")})
    sys.exit(0 if report["passed"] else 1)


if __name__ == "__main__":
    main()
