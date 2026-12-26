#!/usr/bin/env python3
"""Watch one fleet run and judge it from simulator truth.

usage: observe.py SCENARIO.yaml MODE REPORT.json
Exit 0 means the run was observed completely; the report says what happened, good or bad.
"""
import json
import math
import sys
import time
from pathlib import Path

import rclpy
import yaml
from nav_msgs.msg import Odometry
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile
from ros_gz_interfaces.msg import Contacts
from warehouse_msgs.msg import FleetEvent, ZoneState

ROOT = Path(__file__).resolve().parents[2]
CONFIG = yaml.safe_load((ROOT / "src/warehouse_description/config/layouts.yaml").read_text())
HALF = CONFIG["robot"]["length"] / 2, CONFIG["robot"]["width"] / 2


def corners(x, y, a, grow=0.0):
    c, s, l, w = math.cos(a), math.sin(a), HALF[0] + grow, HALF[1] + grow
    return [(x + c * i * l - s * j * w, y + s * i * l + c * j * w)
            for i, j in ((1, 1), (-1, 1), (-1, -1), (1, -1))]


def overlap(p, q):
    """Separating axis test for convex polygons."""
    for poly in (p, q):
        for (ax, ay), (bx, by) in zip(poly, poly[1:] + poly[:1]):
            nx, ny = ay - by, bx - ax
            a, b = [nx * x + ny * y for x, y in p], [nx * x + ny * y for x, y in q]
            if max(a) < min(b) or max(b) < min(a):
                return False
    return True


def raw_clock():
    """Unadjusted hardware clock; CLOCK_MONOTONIC can run fast on some WSL hosts."""
    return time.clock_gettime(time.CLOCK_MONOTONIC_RAW)


class Observer:
    def __init__(self, scenario, mode):
        rclpy.init()
        self.mode, self.scenario = mode, scenario
        self.node = rclpy.create_node("observer", parameter_overrides=[
            Parameter("use_sim_time", value=True)])
        zone = CONFIG["layouts"][scenario["layout"]]["aisle"]
        self.zone = zone and [(zone["min_x"], zone["min_y"]), (zone["max_x"], zone["min_y"]),
                              (zone["max_x"], zone["max_y"]), (zone["min_x"], zone["max_y"])]
        self.robots = scenario["robots"]
        self.pose, self.path, self.events, self.zone_log = {}, {r: [] for r in self.robots}, [], []
        self.contact_last, self.contact_episodes = {}, []
        self.samples = self.dual = self.touching = self.unauthorized = 0
        self.min_gap, self.last_sample, self.intervals = math.inf, 0.0, {}
        self.distance = dict.fromkeys(self.robots, 0.0)
        for r in self.robots:
            self.node.create_subscription(Odometry, f"/ground_truth/{r}",
                                          lambda m, r=r: self.on_truth(r, m), 50)
            self.node.create_subscription(Contacts, f"/{r}/contacts",
                                          lambda m, r=r: self.on_contact(r, m), 50)
        latched = QoSProfile(depth=500, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.node.create_subscription(FleetEvent, "/fleet/events", self.on_event, latched)
        self.node.create_subscription(ZoneState, "/zone/state", self.on_zone, 10)
        self.holder = ""

    @staticmethod
    def seconds(stamp):
        return stamp.sec + stamp.nanosec * 1e-9

    def on_event(self, m):
        self.events.append({"t": round(self.seconds(m.stamp), 3), "source": m.source, "type": m.type,
                            "robot": m.robot, "id": m.id, "generation": m.generation,
                            "detail": m.detail})
        if m.source == "zone" and m.type == "granted":
            self.holder = m.robot

    def on_zone(self, m):
        state = (m.holder, m.blocked, tuple(m.queue))
        if not self.zone_log or self.zone_log[-1][1:] != state:
            self.zone_log.append((round(self.seconds(m.stamp), 3), *state))

    def on_contact(self, r, m):
        t = self.node.get_clock().now().nanoseconds * 1e-9
        for c in m.contacts:
            other = c.collision2.name if c.collision1.name.startswith(f"{r}::") else c.collision1.name
            key = tuple(sorted((r, other.split("::")[0])))  # both robots report the same touch
            if t - self.contact_last.get(key, -9) > 1.0:  # a gap of 1 s starts a new episode
                self.contact_episodes.append({"t": round(t, 2), "pair": key})
            self.contact_last[key] = t

    def on_truth(self, r, m):
        p, q = m.pose.pose.position, m.pose.pose.orientation
        t = self.seconds(m.header.stamp)
        self.pose[r] = (t, p.x, p.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2)))
        if len(self.pose) < len(self.robots) or t - self.last_sample < 0.099:
            return
        if max(v[0] for v in self.pose.values()) - min(v[0] for v in self.pose.values()) > 0.03:
            return  # only judge synchronized poses
        self.last_sample = t
        self.samples += 1
        bodies = {k: corners(*v[1:]) for k, v in self.pose.items()}
        for k, v in self.pose.items():
            if self.path[k]:
                self.distance[k] += math.dist(self.path[k][-1][1:3], v[1:3])
            self.path[k].append([round(x, 3) for x in v])
        names = sorted(bodies)
        for i, a in enumerate(names):
            for b in names[i + 1:]:
                self.touching += overlap(bodies[a], bodies[b])
                self.min_gap = min(self.min_gap, math.dist(self.pose[a][1:3], self.pose[b][1:3]))
        if self.zone:
            inside = [k for k in names if overlap(bodies[k], self.zone)]
            self.dual += len(inside) > 1
            for k in inside:
                spans = self.intervals.setdefault(k, [])
                if spans and t - spans[-1][1] < 0.25:
                    spans[-1][1] = round(t, 2)
                else:
                    spans.append([round(t, 2), round(t, 2)])
                    if self.mode == "guarded" and self.holder != k:
                        self.unauthorized += 1

    def hook(self, now):
        """Fault injection point; the plain observer never interferes."""

    def grants_overlap(self):
        """Independent check of the event log: a grant while another is still open."""
        open_by, bad = None, 0
        for e in sorted((e for e in self.events if e["source"] == "zone"), key=lambda e: e["t"]):
            if e["type"] == "granted":
                bad += open_by is not None
                open_by = e["robot"]
            elif e["type"] == "released":
                open_by = None
        return bad

    def run(self):
        start = None
        wall = raw_clock()
        budget = 60 + self.scenario["horizon_s"] * 1.5
        reason = "wall watchdog"
        while raw_clock() - wall < budget:
            rclpy.spin_once(self.node, timeout_sec=0.1)
            now = self.node.get_clock().now().nanoseconds * 1e-9
            self.hook(now)
            if start is None:
                hit = [e for e in self.events if e["type"] == "scenario_started"]
                if hit:
                    start, wall_start = hit[0]["t"], raw_clock()
                elif raw_clock() - wall > 60:
                    reason = "never started"
                    break
                continue
            if any(e["type"] == "all_jobs_terminal" for e in self.events):
                reason = "all jobs terminal"
                break
            if now - start > self.scenario["horizon_s"]:
                reason = "horizon"
                break
        observed = {"end_reason": reason, "samples": self.samples}
        if start is None:
            return observed
        end = self.node.get_clock().now().nanoseconds * 1e-9
        done = {e["id"]: round(e["t"] - start, 2) for e in self.events if e["type"] == "completed"}
        for e in self.events:
            e["t"] = round(e["t"] - start, 3)
        self.events.sort(key=lambda e: e["t"])
        contact_topics = all(self.node.count_publishers(f"/{r}/contacts") for r in self.robots)
        return {**observed, "mode": self.mode, "scenario": self.scenario["name"],
                "simulated_s": round(end - start, 1),
                "real_time_factor": round((end - start) / (raw_clock() - wall_start), 2),
                "released_jobs": sum(e["type"] == "job_released" for e in self.events),
                "completed_at_s": done,
                "failed": [f"{e['id']}: {e['detail']}" for e in self.events if e["type"] == "failed"],
                "grants": sum(e["type"] == "granted" for e in self.events),
                "overlapping_grants": self.grants_overlap(),
                "contested": any(z[1] and z[3] for z in self.zone_log),
                "dual_occupancy_samples": self.dual, "body_overlap_samples": self.touching,
                "entries_without_grant": self.unauthorized if self.mode == "guarded" else None,
                "min_centre_distance_m": round(self.min_gap, 3),
                "contact_episodes": self.contact_episodes if contact_topics else "unavailable",
                "aisle_occupied_s": {k: [[round(a - start, 1), round(b - start, 1)] for a, b in v]
                                     for k, v in self.intervals.items()},
                "distance_m": {k: round(v, 2) for k, v in self.distance.items()},
                "events": self.events,
                "path_columns": ["t", "x", "y", "yaw"],
                "path_start": start, "paths": {k: v[::2] for k, v in self.path.items()}}


def main():
    scenario = yaml.safe_load(Path(sys.argv[1]).read_text())
    report = Observer(scenario, sys.argv[2]).run()
    with open(sys.argv[3], "x") as f:
        json.dump(report, f)
    print(json.dumps({k: v for k, v in report.items() if k not in ("events", "paths", "path_columns")},
                     indent=1))
    sys.exit(0 if report["end_reason"] in ("all jobs terminal", "horizon") else 1)


if __name__ == "__main__":
    main()
