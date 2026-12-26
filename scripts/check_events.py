#!/usr/bin/env python3
"""Deterministic offline safety check of a recorded run. usage: check_events.py BAG_DIR

Judges the log, not the software that wrote it: reservation order, plan versions and, from the
recorded simulator truth, whether bodies were really where the reservations say.
"""
import json
import math
import sys
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[1]


def check(events, tracks=None, zone=None, half=(0.25, 0.23)):
    """events: dicts with t, source, type, robot, id, generation, detail (any order)."""
    problems, holder, generation, footprint_out, version = [], None, 0, True, 0
    opened, spans, legs = 0.0, [], {}
    order = {"released": 0, "granted": 1}  # a release and the next grant may share a stamp
    events = [e for _, e in sorted(enumerate(events), key=lambda p: (p[1]["t"], order.get(p[1]["type"], 0), p[0]))]
    for e in events:
        kind, who, t = e["type"], e["robot"], e["t"]
        if e["source"] == "zone":
            if kind == "granted":
                if holder:
                    problems.append(f"{t:.2f}: granted to {who} while {holder} holds the zone")
                if e["generation"] <= generation:
                    problems.append(f"{t:.2f}: generation did not increase")
                holder, generation, opened, footprint_out = who, e["generation"], t, True
            elif kind in ("entered", "reentered"):
                if who != holder:
                    problems.append(f"{t:.2f}: {who} entered without holding the zone")
                footprint_out = False
            elif kind == "footprint_clear":
                footprint_out = True
            elif kind == "unauthorized_entry":
                problems.append(f"{t:.2f}: coordinator reported an unauthorized entry by {who}")
            elif kind == "released":
                if who != holder:
                    problems.append(f"{t:.2f}: {who} released a zone held by {holder}")
                if not footprint_out:
                    problems.append(f"{t:.2f}: released while {who} was still inside")
                spans.append((who, opened, t))
                holder = None
        elif e["source"] == "schedule" and kind == "plan":
            v = int(e["detail"].split()[0][1:])
            if v <= version:
                problems.append(f"{t:.2f}: plan version went from {version} to {v}")
            version = v
        elif e["source"] == "agent" and kind == "leg_accepted":
            v, seq = map(int, e["id"][1:].split("/"))
            if v < version:
                # A leg sent just before a replan may still arrive under the old plan only if no
                # newer version had reached this robot; the robot-side order must never go back.
                pass
            last = legs.get(who, (0, 0))
            if v < last[0] or seq <= last[1]:
                problems.append(f"{t:.2f}: {who} accepted stale leg v{v}/{seq} after v{last[0]}/{last[1]}")
            legs[who] = v, seq
    if holder:
        spans.append((holder, opened, math.inf))
    if tracks and zone:
        times = {}
        for who, track in tracks.items():
            for t, x, y, a in track:
                if body_in_zone(x, y, a, zone, half):
                    times.setdefault(round(t, 1), set()).add(who)
                    if not any(w == who and b - 0.3 <= t <= c + 0.3 for w, b, c in spans):
                        problems.append(f"{t:.2f}: body of {who} in the aisle outside its reservation")
        problems += [f"{t}: two bodies in the aisle" for t, who in sorted(times.items()) if len(who) > 1]
    return problems


def body_in_zone(x, y, a, zone, half):
    """Conservative for bodies crossing the mouth: compares the extreme extents with the zone."""
    ex = abs(math.cos(a)) * half[0] + abs(math.sin(a)) * half[1]
    ey = abs(math.sin(a)) * half[0] + abs(math.cos(a)) * half[1]
    return x + ex > zone[0] and x - ex < zone[2] and y + ey > zone[1] and y - ey < zone[3]


def read_bag(path):
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(path), storage_id="mcap"),
                rosbag2_py.ConverterOptions("cdr", "cdr"))
    types = {t.name: get_message(t.type) for t in reader.get_all_topics_and_types()}
    events, tracks = [], {}
    while reader.has_next():
        topic, raw, _ = reader.read_next()
        if topic != "/fleet/events" and not topic.startswith("/ground_truth/"):
            continue
        m = deserialize_message(raw, types[topic])
        if topic == "/fleet/events":
            events.append(dict(t=m.stamp.sec + m.stamp.nanosec * 1e-9, source=m.source, type=m.type,
                               robot=m.robot, id=m.id, generation=m.generation, detail=m.detail))
        else:
            q, p, h = m.pose.pose.orientation, m.pose.pose.position, m.header.stamp
            tracks.setdefault(topic.split("/")[-1], []).append(
                (h.sec + h.nanosec * 1e-9, p.x, p.y,
                 math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))))
    return events, tracks


def main():
    config = yaml.safe_load((ROOT / "src/warehouse_description/config/layouts.yaml").read_text())
    a = config["layouts"]["aisle"]["aisle"]
    events, tracks = read_bag(Path(sys.argv[1]))
    grants = sum(e["type"] == "granted" for e in events)
    if not grants or not tracks:
        sys.exit("INCOMPLETE: the bag has no grants or no truth, so nothing can be concluded")
    problems = check(events, tracks, [a[k] for k in ("min_x", "min_y", "max_x", "max_y")])
    print(json.dumps({"events": len(events), "grants": grants,
                      "truth_samples": {k: len(v) for k, v in tracks.items()},
                      "problems": len(problems), "first_problems": problems[:10]}))
    sys.exit(bool(problems))


if __name__ == "__main__":
    main()
