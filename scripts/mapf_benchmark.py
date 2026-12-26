#!/usr/bin/env python3
"""Prioritized planning vs CBS on seeded grid instances (discrete simulation only, no Gazebo).

Runs solvers one at a time so timings do not disturb each other. Every instance stays in the
denominator, including timeouts. Refuses to write into an existing run directory.
"""
import argparse
import json
import platform
import random
import statistics
import subprocess
import sys
from collections import Counter
from pathlib import Path

LAYOUTS = {
    # name: rows. Aisles of width one between shelf blocks, versus an open floor.
    "shelves": ["..........", ".##.##.##.", ".##.##.##.", "..........", ".##.##.##.",
                ".##.##.##.", ".........."],
    "open": [".........."] * 7,
}


def make_instance(layout, agents, seed):
    rows = LAYOUTS[layout]
    free = [f"{x},{y}" for y, row in enumerate(rows) for x, c in enumerate(row) if c != "#"]
    rng = random.Random(f"{layout}-{agents}-{seed}")  # str seeding is stable across processes
    starts, goals = rng.sample(free, agents), rng.sample(free, agents)
    name = f"{layout}_n{agents:02d}_s{seed}"
    lines = ["fleetiq-instance 1", f"name {name}", f"grid {len(rows[0])} {len(rows)} 1.0", *rows]
    lines += [f"agent r{i + 1} {s} {g}" for i, (s, g) in enumerate(zip(starts, goals))]
    return name, "\n".join(lines) + "\n"


def median(values):
    return round(statistics.median(values), 3) if values else None


def summarise(records):
    groups = {}
    for r in records:
        groups.setdefault((r["layout"], r["agents"]), []).append(r)
    rows = []
    for (layout, agents), items in sorted(groups.items()):
        row = {"layout": layout, "agents": agents, "instances": len(items)}
        row["independent_conflicts_median"] = median([i["independent"]["conflicts"] for i in items])
        for s in ("prioritized", "cbs"):
            row[f"{s}_solved"] = sum(i[s]["status"] == "solved" for i in items)
            row[f"{s}_statuses"] = dict(Counter(i[s]["status"] for i in items))
            row[f"{s}_runtime_ms_median_all"] = median([i[s]["runtime_ms"] for i in items])
        both = [i for i in items if i["prioritized"]["status"] == i["cbs"]["status"] == "solved"]
        row["both_solved"] = len(both)
        row["soc_saved_by_cbs"] = [i["prioritized"]["soc"] - i["cbs"]["soc"] for i in both]
        row["makespan_saved_by_cbs"] = [i["prioritized"]["makespan"] - i["cbs"]["makespan"]
                                        for i in both]
        rows.append(row)
    return rows


def markdown(rows, args):
    out = [f"# MAPF comparison (discrete graph simulation)", "",
           f"{args.seeds} seeds per row, {args.wall_ms} ms wall cap per solve, horizon "
           f"{args.horizon}. Costs are compared only where both planners solved; all instances "
           "stay in the solve-rate denominators.", "",
           "| layout | agents | conflicts if uncoordinated (median) | prioritized solved | "
           "CBS solved | median ms prioritized | median ms CBS | pairs compared | "
           "cost saved by CBS (median / max) |", "|---|---|---|---|---|---|---|---|---|"]
    for r in rows:
        saved = r["soc_saved_by_cbs"]
        gain = f"{median(saved)} / {max(saved)}" if saved else "n/a"
        out.append(f"| {r['layout']} | {r['agents']} | {r['independent_conflicts_median']} | "
                   f"{r['prioritized_solved']}/{r['instances']} | {r['cbs_solved']}/{r['instances']} | "
                   f"{r['prioritized_runtime_ms_median_all']} | {r['cbs_runtime_ms_median_all']} | "
                   f"{r['both_solved']} | {gain} |")
    out += ["", "Failure statuses:", ""]
    for r in rows:
        for s in ("prioritized", "cbs"):
            bad = {k: v for k, v in r[f"{s}_statuses"].items() if k != "solved"}
            if bad:
                out.append(f"- {r['layout']} n={r['agents']} {s}: {bad}")
    return "\n".join(out) + "\n"


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--binary", default="build/core/fleetiq_plan")
    p.add_argument("--out", required=True, type=Path)
    p.add_argument("--agents", type=int, nargs="+", default=[2, 4, 8, 16])
    p.add_argument("--seeds", type=int, default=5)
    p.add_argument("--first-seed", type=int, default=0, help="0-4 are development seeds")
    p.add_argument("--wall-ms", type=int, default=1000)
    p.add_argument("--horizon", type=int, default=128)
    args = p.parse_args()
    try:
        args.out.mkdir(parents=True)
        (args.out / "instances").mkdir()
        (args.out / "plans").mkdir()
    except FileExistsError:
        sys.exit(f"refusing to overwrite existing run directory {args.out}")

    records = []
    for layout in LAYOUTS:
        for agents in args.agents:
            for seed in range(args.first_seed, args.first_seed + args.seeds):
                name, text = make_instance(layout, agents, seed)
                source = args.out / "instances" / f"{name}.txt"
                source.write_text(text)
                plan = args.out / "plans" / f"{name}.json"
                run = subprocess.run([args.binary, "solve", source, "--out", plan, "--wall-ms",
                                      str(args.wall_ms), "--horizon", str(args.horizon)],
                                     capture_output=True, text=True)
                if run.returncode != 0:
                    sys.exit(f"{name}: planner exited {run.returncode}\n{run.stderr}")
                record = {"instance": name, "layout": layout, "agents": agents, "seed": seed}
                for r in json.loads(plan.read_text())["results"]:
                    record[r["solver"]] = {
                        "status": r["status"], "runtime_ms": r["runtime_ms"],
                        "soc": r.get("sum_of_costs"), "makespan": r.get("makespan"),
                        "conflicts": r.get("checker", {}).get("conflict_count"),
                        "high_level_expanded": r["high_level_expanded"],
                        "low_level_expanded": r["low_level_expanded"]}
                records.append(record)
    rows = summarise(records)
    report = {"config": {k: str(v) if isinstance(v, Path) else v for k, v in vars(args).items()},
              "python": platform.python_version(), "summary": rows, "records": records}
    (args.out / "results.json").write_text(json.dumps(report, indent=1) + "\n")
    (args.out / "SUMMARY.md").write_text(markdown(rows, args))
    print(markdown(rows, args))


if __name__ == "__main__":
    main()
