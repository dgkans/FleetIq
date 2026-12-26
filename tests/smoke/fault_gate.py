#!/usr/bin/env python3
"""Inject one fault while a robot is in the aisle. usage: fault_gate.py KIND SCENARIO REPORT.json

heartbeat   suspend the holder's agent for 15 s, then resume it
restart     kill the coordinator and start a new one while the aisle is occupied
obstructed  permanently close the aisle ahead of the holder
uncertain   blur the position estimate of a robot that is parked outside, waiting for its turn
"""
import json
import math
import os
import signal
import subprocess
import sys
from pathlib import Path

import yaml
from geometry_msgs.msg import PoseWithCovarianceStamped

from navlib import Session
from observe import Observer


def own_process(*needles):
    """Find a process of THIS run only: same ROS domain and Gazebo partition."""
    for d in Path("/proc").iterdir():
        if not d.name.isdigit():
            continue
        try:
            command = (d / "cmdline").read_bytes().decode().split("\0")
            env = dict(x.split("=", 1) for x in (d / "environ").read_bytes().decode().split("\0") if "=" in x)
        except (OSError, UnicodeDecodeError):
            continue
        if (all(any(n in c for c in command) for n in needles)
                and all(env.get(k) == os.environ[k] for k in ("ROS_DOMAIN_ID", "GZ_PARTITION"))):
            return int(d.name)
    raise RuntimeError(f"process not found: {needles}")


class Fault(Observer):
    kind, log, child, stage = "", {}, None, 0

    def blur(self, now):
        """AMCL only updates while the robot moves, so this estimate cannot improve by itself."""
        waiting = [e["robot"] for e in self.events if e["source"] == "agent" and e["type"] == "waiting"]
        if self.stage or len(set(waiting)) < 2:
            return
        robot = waiting[-1]
        _, x, y, yaw = self.pose[robot][:4]
        m = PoseWithCovarianceStamped()
        m.header.frame_id = "map"
        m.pose.pose.position.x, m.pose.pose.position.y = x, y
        m.pose.pose.orientation.z, m.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        m.pose.covariance[0] = m.pose.covariance[7] = 0.2 ** 2
        m.pose.covariance[35] = 0.05 ** 2
        self.initial = self.node.create_publisher(PoseWithCovarianceStamped, f"/{robot}/initialpose", 1)
        self.message, self.stage = m, 1
        self.log.update(robot=robot, injected=now)

    def hook(self, now):
        if self.kind == "uncertain":
            self.blur(now)
            if self.stage == 1 and self.initial.get_subscription_count():
                self.initial.publish(self.message)
                self.stage = 2
            return
        inside = [r for r, v in self.intervals.items() if now - v[-1][1] < 0.3 and self.holder == r]
        if self.stage == 0 and inside:
            self.log.update(robot=inside[0], injected=now)
            self.stage = 1
            if self.kind == "heartbeat":
                self.pid = own_process("lib/warehouse_fleet/robot_agent", f"__ns:=/{inside[0]}")
                os.kill(self.pid, signal.SIGSTOP)
            elif self.kind == "restart":
                pid = own_process("lib/warehouse_fleet/zone_coordinator")
                command = Path(f"/proc/{pid}/cmdline").read_bytes().decode().split("\0")[:-1]
                os.kill(pid, signal.SIGKILL)
                self.child = subprocess.Popen(command, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            else:
                x = self.pose[inside[0]][1]
                Session.add_box(Session, "crate", -1.2 if x > 0 else 1.2, 0.0, 0.3, 0.86)
        if self.stage == 1 and self.kind == "heartbeat" and now > self.log["injected"] + 15:
            os.kill(self.pid, signal.SIGCONT)
            self.log["resumed"] = now
            self.stage = 2


def judge(kind, r, log):
    start, t = r["path_start"], log["injected"] - r["path_start"]
    zone = [e for e in r["events"] if e["source"] == "zone"]
    after = [e for e in zone if e["t"] >= t]
    blocked = [e for e in after if e["type"] == "blocked"]
    grants = [e for e in zone if e["type"] == "granted"]
    checks = {"fault_injected": True, "no_dual_occupancy": r["dual_occupancy_samples"] == 0,
              "no_robot_contact": not [c for c in r["contact_episodes"] if set(c["pair"]) == set(r["paths"])],
              "no_entry_without_grant": r["entries_without_grant"] == 0}
    if kind == "heartbeat":
        resumed = log["resumed"] - start
        checks["blocked_while_silent"] = any("heartbeat lost" in e["detail"] for e in blocked)
        checks["no_grant_while_silent"] = not any(t <= e["t"] < resumed for e in grants)
        checks["recovers"] = len(r["completed_at_s"]) == 2
    elif kind == "restart":
        vacated = r["aisle_occupied_s"][log["robot"]][0][1]
        checks["starts_blocked"] = any("vacancy unproven" in e["detail"] for e in blocked)
        checks["no_grant_before_vacant"] = not any(t <= e["t"] < vacated for e in grants)
        checks["generations_increase"] = [e["generation"] for e in grants] == sorted(
            {e["generation"] for e in grants})
        checks["recovers"] = len(r["completed_at_s"]) == 2
    elif kind == "uncertain":
        checks["blocked_while_uncertain"] = bool(blocked)
        checks["recovers"] = len(r["completed_at_s"]) == 2
    else:
        checks["failure_reported"] = any(log["robot"] == e["robot"] and e["type"] == "failed" for e in r["events"])
        checks["aisle_stays_closed"] = not any(e["t"] > t for e in grants)
        checks["other_robot_waits_outside"] = len(r["aisle_occupied_s"]) == 1
    return checks


def main():
    kind, path, out = sys.argv[1:4]
    if kind not in ("heartbeat", "restart", "obstructed", "uncertain"):
        sys.exit(__doc__)
    watcher = Fault(yaml.safe_load(Path(path).read_text()), "guarded")
    watcher.kind = kind
    try:
        report = watcher.run()
    finally:
        if watcher.stage == 1 and kind == "heartbeat":
            os.kill(watcher.pid, signal.SIGCONT)
        if watcher.child:
            watcher.child.send_signal(signal.SIGINT)
            watcher.child.wait(10)
    checks = judge(kind, report, watcher.log) if "injected" in watcher.log else {"fault_injected": False}
    report.update(fault=kind, fault_log=watcher.log, checks=checks, passed=all(checks.values()))
    with open(out, "x") as f:
        json.dump(report, f)
    print(kind, "PASS" if report["passed"] else "FAIL", json.dumps(checks))
    print({k: report.get(k) for k in ("end_reason", "simulated_s", "real_time_factor", "completed_at_s", "failed")})
    sys.exit(0 if report["passed"] else 1)


if __name__ == "__main__":
    main()
