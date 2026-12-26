#!/usr/bin/env python3
"""Commanding r1 must not move r2, and each robot must appear in the other's live scan."""
import json
import math
import sys

from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

from navlib import Session, wrap


def sees(scan, me, other):
    x, y, a = me
    lx, ly = x + 0.20 * math.cos(a), y + 0.20 * math.sin(a)
    distance = math.hypot(other[0] - lx, other[1] - ly)
    bearing = wrap(math.atan2(other[1] - ly, other[0] - lx) - a)
    i = round((bearing - scan.angle_min) / scan.angle_increment)
    r = min(scan.ranges[max(0, i - 2):i + 3], default=math.inf)
    # The surface is nearer than the centre by between half a width and half a diagonal.
    return distance - 0.40 < r < distance - 0.05, round(r, 3), round(distance, 3)


def main():
    s = Session(("r1", "r2"))
    scans = {}
    for r in s.robots:
        s.node.create_subscription(LaserScan, f"/{r}/scan", lambda m, r=r: scans.update({r: m}),
                                   qos_profile_sensor_data)
    ok = False
    try:
        s.wait_ready()
        before = s.robots["r2"].true_pose()
        status, _ = s.finish(s.send("r1", -1.5, 0.6, -0.35))
        s.sleep(1.0)
        a, b = s.robots["r1"].true_pose(), s.robots["r2"].true_pose()
        s.check("r1_moved", status == "succeeded" and math.hypot(a[0] + 1.5, a[1] - 0.6) < 0.25)
        moved = math.dist(before[:2], b[:2])
        s.check("r2_did_not_move", moved < 0.01, metres=round(moved, 4))
        for me, other, p, q in (("r1", "r2", a, b), ("r2", "r1", b, a)):
            hit, measured, centre = sees(scans[me], p, q)
            s.check(f"{me}_sees_{other}", hit, measured=measured, centre_distance=centre)
        s.check("no_contacts", not any(r.contacts for r in s.robots.values()))
        ok = all(c["ok"] for c in s.checks.values())
    except Exception as e:
        print("FAIL exception", repr(e))
    with open(sys.argv[1], "x") as f:
        json.dump({"passed": ok, "checks": s.checks}, f, indent=1)
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
