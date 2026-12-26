#!/usr/bin/env python3
"""Paired physics benchmark, one simulation at a time.

benchmark.py freeze                         record digests in results/freeze.json (refuses to overwrite)
benchmark.py run dev|heldout OUT [options]  run every pair; `heldout` requires an unchanged freeze
"""
import argparse
import hashlib
import json
import os
import shutil
import signal
import subprocess
import sys
import time
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[1]
FREEZE = ROOT / "results/freeze.json"
FAMILIES = ["opposing", "repeated", "obstruction", "open", "dispatch"]
SOURCES = {"source": ["src", "tests/smoke", "scripts/benchmark.py", "scripts/bench_scenarios.py",
                      "scripts/mapf_benchmark.py", "scripts/dispatch_benchmark.py", "scripts/bench_report.py",
                      "docs/benchmark_protocol.md"],
           "binaries": ["install", "build/core/fleetiq_plan"], "scenarios": ["scenarios/bench"],
           "maps": ["src/warehouse_bringup/maps"], "nav_parameters": ["src/warehouse_bringup/config"]}
MIN_FREE_GB, BUDGET_MB = 5, 600


def digest(paths):
    h = hashlib.sha256()
    for p in paths:
        p = ROOT / p
        files = [p] if p.is_file() else sorted(p.rglob("*"))
        for f in files:
            if f.is_file() and "__pycache__" not in f.parts and "rviz" not in f.parts:
                h.update(str(f.relative_to(ROOT)).encode() + b"\0" + f.read_bytes() + b"\0")
    return h.hexdigest()


def current():
    return {k: digest(v) for k, v in SOURCES.items()}


def arms(family):
    return ("greedy", "hungarian") if family == "dispatch" else ("baseline", "guarded")


def freeze():
    if FREEZE.exists():
        sys.exit(f"{FREEZE} exists; archive it before freezing again")
    versions = subprocess.run(["dpkg-query", "-W", "-f=${Package} ${Version}\n", "ros-jazzy-navigation2",
                               "ros-jazzy-ros-gz-sim", "ros-jazzy-robot-localization", "ros-jazzy-rmw-fastrtps-cpp",
                               "ros-jazzy-gz-sim-vendor"], capture_output=True, text=True).stdout.split("\n")
    FREEZE.write_text(json.dumps({"date": time.strftime("%Y-%m-%d"), "sha256": current(),
                                  "heldout_seeds": [101, 102, 103, 104, 105], "speed": 2.0,
                                  "versions": [v for v in versions if v]}, indent=1) + "\n")
    print(FREEZE.read_text())


def one(scenario, family, arm, out, record):
    """Run one arm. Returns the report path or None when the fleet never started."""
    source = ROOT / "scenarios/bench" / scenario
    mode = arm
    if family == "dispatch":  # the arm is the assignment rule; everything else is identical
        data = yaml.safe_load(source.read_text())
        source, mode = out.with_suffix(".yaml"), "guarded"
        source.write_text(yaml.safe_dump({**data, "assignment": arm}, sort_keys=False))
    env = dict(os.environ, ROS_DOMAIN_ID="90")
    command = [str(ROOT / "tests/smoke/with_launch.sh"), str(out.with_suffix(".log")),
               f"warehouse_bringup fleet.launch.py scenario:={source} mode:={mode} truth:=true speed:=2.0"]
    task = ["python3", str(ROOT / "tests/smoke/bench_run.py"), str(source), mode, str(out)]
    if record:
        task.append(str(out.with_suffix("")) + "-bag")
    with open(out.with_suffix(".out"), "w") as f:
        p = subprocess.Popen(command + task, stdout=f, stderr=subprocess.STDOUT, env=env, start_new_session=True)
        try:
            p.wait(420)
        except subprocess.TimeoutExpired:  # with_launch.sh stops only what it started
            p.send_signal(signal.SIGTERM)
            p.wait(60)
            return None
    if p.returncode == 5:
        sys.exit(f"stopping: the ROS domain is in use, see {out.with_suffix('.out')}")
    if not out.exists():
        return None
    return None if json.loads(out.read_text())["end_reason"] == "never started" else out


def leftovers():
    r = subprocess.run(["pgrep", "-af", "gz sim|robot_agent|zone_coordinator|ros2 bag record"], capture_output=True, text=True)
    return r.stdout.strip()


def run(args):
    split, out = args.split, Path(args.out).resolve()
    if split == "heldout":
        want = json.loads(FREEZE.read_text())["sha256"]
        changed = [k for k, v in current().items() if want[k] != v]
        if changed:
            sys.exit(f"refusing: changed since the freeze: {changed}")
    if leftovers():
        sys.exit("refusing: another simulation is running")
    if shutil.disk_usage(ROOT).free < MIN_FREE_GB * 1e9:
        sys.exit("refusing: not enough free disk space")
    out.mkdir(parents=True)  # fails if it exists
    seeds = sorted({int(p.stem.split("_")[1]) for p in (ROOT / "scenarios/bench" / split).glob("*.yaml")})
    index, pair = [], 0
    for seed in args.seeds or seeds:  # seed by seed, so an interrupted run still has whole blocks
        for family in args.families:
            order = arms(family) if pair % 2 == 0 else arms(family)[::-1]
            pair += 1
            for position, arm in enumerate(order):
                size = sum(f.stat().st_size for f in out.rglob("*") if f.is_file()) / 1e6
                entry = {"family": family, "seed": seed, "arm": arm, "position": position, "attempts": []}
                for attempt in (1, 2):
                    name = out / f"{family}_{seed}_{arm}{'' if attempt == 1 else '_retry'}.json"
                    record = seed == (args.seeds or seeds)[0] and attempt == 1 and size < BUDGET_MB
                    report = one(f"{split}/{family}_{seed}.yaml", family, arm, name, record)
                    entry["attempts"].append("ok" if report else "never started")
                    if left := leftovers():
                        entry["leftover_processes"] = left
                    if report:
                        entry["report"] = report.name
                        break
                index.append(entry)
                (out / "index.json").write_text(json.dumps(index, indent=1) + "\n")
                print(time.strftime("%H:%M:%S"), family, seed, arm, entry["attempts"], flush=True)
    if split == "heldout" and [k for k, v in current().items() if want[k] != v]:
        sys.exit("WARNING: files changed during the run; these results do not match the freeze")


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = p.add_subparsers(dest="command", required=True)
    sub.add_parser("freeze")
    r = sub.add_parser("run")
    r.add_argument("split", choices=["dev", "heldout"])
    r.add_argument("out")
    r.add_argument("--families", nargs="+", default=FAMILIES, choices=FAMILIES)
    r.add_argument("--seeds", nargs="+", type=int)
    args = p.parse_args()
    freeze() if args.command == "freeze" else run(args)


if __name__ == "__main__":
    main()
