#!/usr/bin/env python3
"""Deadline recall, cancellation, online missions and reassignment. usage: jobs_gate.py SCENARIO REPORT.json"""
import json
import sys
from pathlib import Path

import yaml
from warehouse_msgs.srv import Mission

from navlib import Session
from observe import Observer


class Jobs(Observer):
    step, replies = 0, {}

    def call(self, name, **fields):
        future = self.client.call_async(Mission.Request(**fields))
        future.add_done_callback(lambda f: self.replies.update({name: f.result().result}))

    def hook(self, now):
        started = [e["t"] for e in self.events if e["type"] == "scenario_started"]
        if not started or "r1" not in self.pose:
            return
        t = now - started[0]
        if self.step == 0:
            self.client = self.node.create_client(Mission, "/fleet/mission")
            _, x, y, _ = self.pose["r1"]
            for i, (dx, dy, sx, sy) in enumerate(((.65, 0, .1, 1.4), (-.65, 0, .1, 1.4), (0, .65, 1.2, .1), (0, -.65, 1.2, .1))):
                Session.add_box(Session, f"cage{i}", x + dx, y + dy, sx, sy)
            self.step = 1
        elif self.step == 1 and t > 8 and self.client.service_is_ready():
            extra = dict(job_id="extra", pickup="E2", dropoff="E1")
            self.call("cancel_me", job_id="cancel_me", pickup="W2", dropoff="E2")
            self.call("bad_station", job_id="bad", pickup="nowhere", dropoff="E2")
            self.call("extra", **extra)
            self.step = 2
        elif self.step == 2 and t > 10:
            self.call("extra_again", job_id="extra", pickup="E2", dropoff="E1")
            self.call("extra_conflict", job_id="extra", pickup="W2", dropoff="E1")
            self.call("cancel", command=Mission.Request.CANCEL, job_id="cancel_me")
            self.step = 3


def main():
    w = Jobs(yaml.safe_load(Path(sys.argv[1]).read_text()), "guarded")
    r = w.run()
    ev = {(e["type"], e["id"]): e for e in r.get("events", [])}
    failed = ev.get(("failed", "moves"), {})
    done = [e for e in r.get("events", []) if e["type"] == "completed"]
    checks = {
        "overdue_job_recalled": ("cancelled", "expires") in ev and ("expired", "expires") in ev,
        "cancelled_on_request": ("job_cancelled", "cancel_me") in ev,
        "cancelled_job_not_done": not {"expires", "cancel_me"} & {e["id"] for e in done},
        "submission_answers": w.replies == {"cancel_me": 0, "bad_station": 2, "extra": 0, "extra_again": 1,
                                            "extra_conflict": 2, "cancel": 0},
        "extra_mission_done": ("completed", "extra") in ev,
        "old_owner_failed_first": failed.get("robot") == "r1" and ("requeued", "moves") in ev
        and ev[("requeued", "moves")]["t"] >= failed["t"],
        "reassigned_and_done": ev.get(("completed", "moves"), {}).get("robot") == "r2",
        "no_robot_contact": not [c for c in r.get("contact_episodes", [0]) if set(c["pair"]) == {"r1", "r2"}]}
    ok = all(checks.values())
    r.update(checks=checks, passed=ok, replies=w.replies)
    with open(sys.argv[2], "x") as f:
        json.dump(r, f)
    print("jobs", "PASS" if ok else "FAIL", json.dumps(checks))
    print({k: r.get(k) for k in ("end_reason", "simulated_s", "completed_at_s", "failed")}, w.replies)
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
