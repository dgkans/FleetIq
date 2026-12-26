#!/usr/bin/env python3
"""Greedy vs Hungarian dispatch in the traffic-free travel model (no Gazebo, no congestion).

usage: dispatch_benchmark.py OUTDIR [--seeds N] [--first-seed S]
"""
import argparse
import json
import random
import statistics
import subprocess
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
ROWS = ["..........", ".##.##.##.", ".##.##.##.", "..........", ".##.##.##.", ".##.##.##.", ".........."]
HORIZON, SPEED, JOBS = 600, 0.4, 40
# mean seconds between jobs per robot: a light load and one that keeps a queue
LOADS = {"light": 60, "heavy": 20}


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("out", type=Path)
    p.add_argument("--seeds", type=int, default=20)
    p.add_argument("--first-seed", type=int, default=0)
    a = p.parse_args()
    (a.out / "instances").mkdir(parents=True)
    free = [f"{x},{y}" for y, row in enumerate(ROWS) for x, c in enumerate(row) if c == "."]
    records = []
    for robots in (2, 4, 8):
        for load, gap in LOADS.items():
            for seed in range(a.first_seed, a.first_seed + a.seeds):
                rng = random.Random(f"dispatch-{robots}-{load}-{seed}")
                name = f"{load}_r{robots}_s{seed}"
                lines = ["fleetiq-instance 1", f"name {name}", "grid 10 7 1.0", *ROWS]
                lines += [f"robot r{i + 1} {v}" for i, v in enumerate(rng.sample(free, robots))]
                t, releases = 0.0, []
                for j in range(JOBS):
                    pick, drop = rng.sample(free, 2)
                    lines.append(f"job j{j + 1} {pick} {drop}")
                    releases.append(round(t, 1))
                    t += rng.expovariate(robots / gap)
                source = a.out / "instances" / f"{name}.txt"
                source.write_text("\n".join(lines) + "\n")
                r = json.loads(subprocess.run(
                    [ROOT / "build/core/fleetiq_plan", "dispatch", source, "--releases", ",".join(map(str, releases)),
                     "--speed", str(SPEED), "--horizon", str(HORIZON)], capture_output=True, text=True, check=True).stdout)
                row = {"robots": robots, "load": load, "seed": seed, "released": sum(t <= HORIZON for t in releases)}
                for m in ("greedy", "hungarian"):
                    done = [(c, s) for c, s in zip(r[m]["completed_at"], releases) if c is not None]
                    row[m] = {"completed": len(done), "driven_m": r[m]["driven_m"], "empty_m": r[m]["empty_m"],
                              "mean_latency_s": statistics.mean(c - s for c, s in done) if done else None}
                records.append(row)
    (a.out / "results.json").write_text(json.dumps({"horizon_s": HORIZON, "speed_m_s": SPEED, "records": records}, indent=1))


if __name__ == "__main__":
    main()
