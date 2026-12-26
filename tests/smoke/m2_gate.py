#!/usr/bin/env python3
"""Milestone 2 gate. usage: m2_gate.py {stations|blocked|turnaround} REPORT.json"""
import json
import math
import sys
import time
from pathlib import Path

import yaml
from geometry_msgs.msg import PoseWithCovarianceStamped

from navlib import Session

ROOT = Path(__file__).resolve().parents[2]
STATIONS = yaml.safe_load((ROOT / "src/warehouse_description/config/layouts.yaml").read_text())[
    "layouts"]["aisle"]["stations"]


def error_to(robot, goal):
    x, y, _ = robot.true_pose()
    return round(math.hypot(x - goal[0], y - goal[1]), 3)


def stations(s, r):
    nodes = {n for n, _ in s.node.get_node_names_and_namespaces()}
    s.check("mapping_is_off", "slam_toolbox" not in nodes and "amcl" in nodes)
    publishers = [p.node_name for p in s.node.get_publishers_info_by_topic("/tf")]
    s.check("one_odometry_source", publishers.count("ekf") == 1 and publishers.count("amcl") == 1,
            tf_publishers=sorted(set(publishers)))
    # Declared initial guess that is wrong by 0.28 m and 0.2 rad, sigma 0.3 m / 0.26 rad.
    guess = PoseWithCovarianceStamped()
    guess.header.frame_id = "map"
    x, y, a = r.true_pose()
    guess.pose.pose.position.x, guess.pose.pose.position.y = x + 0.2, y - 0.2
    guess.pose.pose.orientation.z, guess.pose.pose.orientation.w = math.sin((a + .2) / 2), math.cos((a + .2) / 2)
    guess.pose.covariance[0] = guess.pose.covariance[7] = 0.09
    guess.pose.covariance[35] = 0.068
    pub = s.node.create_publisher(PoseWithCovarianceStamped, "/r1/initialpose", 1)
    s.spin_until(lambda: pub.get_subscription_count() > 0, 10, "amcl initialpose")
    for _ in range(10):  # AMCL drops the message until it is active
        pub.publish(guess)
        s.sleep(2.0)
        before = r.errors[-1][1]
        if before > 0.15:
            break
    for i, name in enumerate(("west_hold", "W1", "E1", "E2")):
        goal = STATIONS[name]
        status, code = s.finish(s.send("r1", *goal))
        if i == 0:
            s.sleep(1.0)
            s.check("localization_converges", before > 0.15 and r.errors[-1][1] < 0.10,
                    initial_error_m=round(before, 3), after_first_goal_m=round(r.errors[-1][1], 3))
            converged = s.now()
        s.check(f"reach_{name}", status == "succeeded" and error_to(r, goal) < 0.25,
                status=status, code=code, true_error_m=error_to(r, goal))
    rmse = r.rmse(converged)
    s.check("localization_rmse", rmse["translation_m"] < 0.08 and rmse["yaw_rad"] < 0.06, **rmse)


def blocked(s, r):
    goal = STATIONS["E1"]
    handle = s.send("r1", *goal)
    state = {}

    def watch():
        if "added" not in state and r.true_pose()[0] > -2.7:
            s.add_box("crate", 0.3, 0.0, 0.4, 0.86)
            state["added"] = s.now()
        recovering = any(t > state.get("added", 1e9) and n in ("Wait", "Spin", "ClearingActions")
                         for t, n, _ in r.bt)
        if recovering and "recovery" not in state:
            state["recovery"] = s.now()
        if "recovery" in state and "removed" not in state and s.now() > state["recovery"] + 6:
            s.remove("crate")
            state["removed"] = s.now()
            state["x_when_removed"] = round(r.true_pose()[0], 3)
    status, code = s.finish(handle, each=watch)
    s.check("temporary_obstacle", status == "succeeded" and "removed" in state
            and state["x_when_removed"] < 0.1 and error_to(r, goal) < 0.25, status=status, code=code,
            true_error_m=error_to(r, goal), **{k: round(v, 1) for k, v in state.items()})
    # Permanently closed aisle: must end by itself with a failure, still on the near side.
    s.add_box("crate2", 0.0, 0.0, 0.4, 0.86)
    s.sleep(1.0)
    t0, n0 = s.now(), len(r.bt)
    status, code = s.finish(s.send("r1", *STATIONS["W1"]))
    s.check("closed_aisle_is_bounded", status == "aborted" and r.true_pose()[0] > 0.3,
            status=status, code=code, simulated_s=round(s.now() - t0, 1))
    trace = [e for e in r.bt[n0:] if e[1] in ("Wait", "Spin", "ClearingActions", "ComputePathToPose",
                                              "FollowPath", "NavigateRecovery")]
    t0 = s.now()
    status, code = s.finish(s.send("r1", 0.0, 2.2, 0.0))  # inside the solid block
    s.check("unreachable_goal", status == "aborted", status=status, code=code,
            simulated_s=round(s.now() - t0, 1))
    return {"recovery_trace": trace[:200]}


def turnaround(s, r):
    """The limit allows one extra swing at the goal (a few seconds) but no stall. Short legs that start facing away from the target or arrive side-on to the final heading."""
    legs = []
    exit_, gate, side = (-4.1, 0.0, math.pi), (-3.0, 0.0, 0.0), (-4.0, 1.4, 0.0)
    hold, low = STATIONS["west_hold"], STATIONS["west_low"]
    for goal in [exit_, gate, exit_, side, hold, gate, low, exit_, hold, side, low, gate] * 2:
        t0, n0 = s.now(), len(r.bt)
        metres = round(math.dist(r.true_pose()[:2], goal[:2]), 2)
        trace = []

        def watch():
            if not trace or s.now() - trace[-1][0] >= 0.5:
                trace.append([round(v, 2) for v in (s.now(), *r.true_pose())])
        status, _ = s.finish(s.send("r1", *goal), wall=150, each=watch)
        legs.append({"status": status, "metres": metres, "simulated_s": round(s.now() - t0, 1), "true_error_m": error_to(r, goal), "trace": trace,
                     "recoveries": sum(n in ("Wait", "Spin", "ClearingActions") and st == "RUNNING"
                                       for _, n, st in r.bt[n0:])})
        print({k: v for k, v in legs[-1].items() if k != "trace"}, flush=True)
    s.check("turnaround", all(x["status"] == "succeeded" and x["simulated_s"] < 12 + x["metres"] / 0.3 and not x["recoveries"]
                              and x["true_error_m"] < 0.25 for x in legs),
            slowest_s=max(x["simulated_s"] for x in legs), recoveries=sum(x["recoveries"] for x in legs))
    return {"legs": legs}


def main():
    s = Session()
    extra, ok = {}, False
    try:
        s.wait_ready()
        t0 = time.monotonic(), s.now()
        r = s.robots["r1"]
        extra = {"stations": stations, "blocked": blocked, "turnaround": turnaround}[sys.argv[1]](s, r) or {}
        extra["real_time_factor"] = round((s.now() - t0[1]) / (time.monotonic() - t0[0]), 2)
        s.check("no_contacts", not r.contacts, contacts=sorted(r.contacts))
        ok = all(c["ok"] for c in s.checks.values())
    except Exception as e:  # keep partial evidence
        print("FAIL exception", repr(e))
        extra["exception"] = repr(e)
    print("RTF", extra.get("real_time_factor"))
    with open(sys.argv[2], "x") as f:
        json.dump({"passed": ok, "checks": s.checks, **extra}, f, indent=1)
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
