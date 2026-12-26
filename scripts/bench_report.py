#!/usr/bin/env python3
"""Turn raw benchmark output into tables and plots, with metrics as defined in docs/benchmark_protocol.md.

usage: bench_report.py OUTDIR [--physics RUNDIR] [--mapf RUNDIR] [--dispatch RUNDIR]
"""
import argparse
import json
import math
import statistics
from pathlib import Path

import matplotlib
import yaml

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
STATIONS = yaml.safe_load((ROOT / "src/warehouse_description/config/layouts.yaml").read_text())["layouts"]
BLUE, ORANGE, INK, MUTED, GRID = "#257de0", "#f47230", "#191919", "#666666", "#e4e4e4"
STALL_M, STALL_S, MAX_LOST = 0.10, 15.0, 0.05
PAIRS = {"dispatch": ("greedy", "hungarian")}
FIXED = ("opposing", "obstruction")
plt.rcParams.update({"font.size": 9, "text.color": INK, "axes.labelcolor": MUTED, "xtick.color": MUTED,
                     "ytick.color": MUTED, "axes.edgecolor": GRID, "axes.grid": True, "grid.color": GRID,
                     "axes.axisbelow": True, "axes.spines.top": False, "axes.spines.right": False,
                     "svg.hashsalt": "fleetiq"})


def arms(family):
    return PAIRS.get(family, ("baseline", "guarded"))


def median(v):
    v = [x for x in v if x is not None]
    return statistics.median(v) if v else None


def show(v, digits=1):
    return "n/a" if v is None else f"{v:.{digits}f}" if isinstance(v, float) else str(v)


def stalls(path, active, end):
    """Spans of at least STALL_S inside `active` intervals with less than STALL_M net motion."""
    out = []
    for a, b, last in active:
        points = [p for p in path if a <= p[0] <= b]
        i = 0
        while i < len(points):
            j = i
            while j + 1 < len(points) and math.dist(points[j + 1][1:3], points[i][1:3]) < STALL_M:
                j += 1
            if points[j][0] - points[i][0] >= STALL_S:
                unresolved = j == len(points) - 1 and (last == "failed" or b >= end - 0.5)
                out.append((points[i][0], points[j][0], unresolved))
                i = j + 1
            else:
                i += 1
    return out


def metrics(r, scenario):
    """All values of one run. `r` is the observer's report; times are relative to the scenario start."""
    horizon, start = scenario["horizon_s"], r["path_start"]
    events, end = r["events"], r["simulated_s"]
    done = {k: v for k, v in r["completed_at_s"].items() if v <= horizon}
    release = {j["id"]: j["release"] for j in scenario["jobs"]}
    released = sum(t <= horizon for t in release.values())
    waits, stall_list = [], []
    for robot in scenario["robots"]:
        mine = [e for e in events if e["source"] == "agent" and e["robot"] == robot]
        asked, active = None, []
        for k, e in enumerate(mine):
            if e["type"] == "waiting":
                asked = e["t"]
            elif e["type"] == "grant_received" and asked is not None:
                waits.append(e["t"] - asked)
                asked = None
            elif e["type"] == "nav_goal" and not (k and mine[k - 1]["type"] == "nav_retry"):
                # A retry continues the same attempt to get somewhere, so it does not end a stall.
                after = next((x for x in mine[k + 1:] if x["type"] not in ("nav_retry", "nav_goal")), None)
                active.append((e["t"], after["t"] if after else end, after["type"] if after else "end"))
        if asked is not None:
            waits.append(end - asked)  # still waiting when the run ended
        path = [[p[0] - start, *p[1:]] for p in r["paths"][robot]]
        stall_list += stalls(path, active, end)
    lost = max(0.0, 1 - r["samples"] / max(1.0, 10 * (end - 0.5)))
    usable = lost <= MAX_LOST and r["contact_episodes"] != "unavailable"
    robots = set(scenario["robots"])
    pair = [c for c in r["contact_episodes"] if set(c["pair"]) == robots] if usable else None
    return {
        "released": released, "completed": len(done), "throughput_per_h": len(done) * 3600 / horizon,
        "finish_s": max(done.values()) if len(done) == released and scenario["family"] in FIXED else None,
        "median_latency_s": median([done[k] - release[k] for k in done]),
        "queue_wait_s": sum(waits), "stalls": len(stall_list), "stall_s": sum(b - a for a, b, _ in stall_list),
        "unresolved_stalls": sum(u for *_, u in stall_list),
        "robot_contacts": len(pair) if usable else None,
        "other_contacts": len(r["contact_episodes"]) - len(pair) if usable else None,
        "dual_occupancy_s": r["dual_occupancy_samples"] / 10 if usable and scenario["layout"] == "aisle" else None,
        "entries_without_grant": r["entries_without_grant"] if usable else None,
        "overlapping_grants": r["overlapping_grants"], "failed_robots": len(r["failed"]),
        "nav_retries": sum(e["type"] == "nav_retry" for e in events),
        "min_centre_distance_m": r["min_centre_distance_m"], "distance_m": sum(r["distance_m"].values()),
        "simulated_s": end, "real_time_factor": r["real_time_factor"], "wall_s": r["wall_s"],
        "peak_memory_mib": r["peak_memory_mib"], "lost_observations": round(lost, 4),
        "obstacle_log": r["obstacle_log"]}


def load_physics(run):
    rows = []
    for e in json.loads((run / "index.json").read_text()):
        row = {k: e[k] for k in ("family", "seed", "arm", "position", "attempts")}
        if "report" in e:
            split = "heldout" if e["seed"] > 100 else "dev"
            scenario = yaml.safe_load((ROOT / f"scenarios/bench/{split}/{e['family']}_{e['seed']}.yaml").read_text())
            row.update(metrics(json.loads((run / e["report"]).read_text()), scenario))
        rows.append(row)
    return rows


def table(head, rows):
    return ["| " + " | ".join(head) + " |", "|" + "---|" * len(head)] + ["| " + " | ".join(map(str, r)) + " |" for r in rows]


def physics_tables(rows):
    out, families = [], list(dict.fromkeys(r["family"] for r in rows))
    out += ["### Totals", ""]
    body = []
    for f in families:
        for arm in arms(f):
            g = [r for r in rows if r["family"] == f and r["arm"] == arm]
            ok = [r for r in g if "completed" in r]

            def total(key):
                v = [r[key] for r in ok]
                return "n/a" if None in v or not v else show(sum(v))
            body.append([f, arm, f"{len(ok)}/{len(g)}", f"{sum(r['completed'] for r in ok)}/{sum(r['released'] for r in ok)}",
                         show(median([r["throughput_per_h"] for r in ok])), show(median([r["median_latency_s"] for r in ok])),
                         total("robot_contacts"), f"{sum((r['robot_contacts'] or 0) > 0 for r in ok)}/{len(ok)}", total("other_contacts"),
                         total("dual_occupancy_s"), total("entries_without_grant") if arm == "guarded" else "n/a",
                         total("stalls"), total("unresolved_stalls"), total("failed_robots")])
    out += table(["family", "arm", "runs observed", "jobs done / released", "median jobs/h", "median latency s",
                  "robot contacts", "runs with contact", "other contacts", "both in aisle, s", "entries without grant", "stalls",
                  "unresolved", "failed robots"], body)
    for f in families:
        a, b = arms(f)
        main_key, label = ("finish_s", "finish time s") if f in FIXED else ("throughput_per_h", "jobs/h")
        out += ["", f"### {f}, per seed ({a} / {b})", ""]
        body, diffs = [], {main_key: [], "median_latency_s": []}
        for seed in sorted({r["seed"] for r in rows if r["family"] == f}):
            x, y = ({r["arm"]: r for r in rows if r["family"] == f and r["seed"] == seed}.get(k, {}) for k in (a, b))

            def both(key, digits=1):
                return f"{show(x.get(key), digits)} / {show(y.get(key), digits)}"
            for k, d in diffs.items():
                if x.get(k) is not None and y.get(k) is not None:
                    d.append(y[k] - x[k])
            body.append([seed, both("completed"), both(main_key), both("median_latency_s"), both("queue_wait_s"),
                         both("robot_contacts"), both("min_centre_distance_m", 2), both("stalls"), both("failed_robots"),
                         both("distance_m")])
        out += table(["seed", "jobs done", label, "latency s", "queue wait s", "contacts", "closest centres m", "stalls",
                      "failed robots", "driven m"], body)
        for k, d in diffs.items():
            name = label if k == main_key else "median latency s"
            out.append("" if k == main_key else "")
            out.append(f"Paired difference in {name}, {b} minus {a}: " + (
                f"median {median(d):+.1f}, range {min(d):+.1f} to {max(d):+.1f} (n = {len(d)})." if d else "no complete pair."))
    ok = [r for r in rows if "completed" in r]
    out += ["", "### Run quality", "", f"- Real-time factor: median {median([r['real_time_factor'] for r in ok]):.2f}, "
            f"lowest {min(r['real_time_factor'] for r in ok):.2f}.",
            f"- Peak memory (PSS): median {median([r['peak_memory_mib'] for r in ok]):.0f} MiB, "
            f"highest {max(r['peak_memory_mib'] or 0 for r in ok)} MiB.",
            f"- Lost observations: worst run {max(r['lost_observations'] for r in ok):.1%}.",
            f"- Failed starts: {sum(a != 'ok' for r in rows for a in r['attempts'])} of {sum(len(r['attempts']) for r in rows)} attempts.",
            f"- Total wall time of the runs: {sum(r['wall_s'] for r in ok) / 60:.0f} min."]
    return out


def dots(ax, rows, family, key, seeds):
    """One line per seed joins its two arms."""
    a, b = arms(family)
    for seed in seeds:
        v = [next((r.get(key) for r in rows if (r["family"], r["seed"], r["arm"]) == (family, seed, arm)), None)
             for arm in (a, b)]
        if None not in v:
            ax.plot([0, 1], v, color="#bdbdbd", lw=1.2, zorder=1)
        for x, y, c in zip((0, 1), v, (ORANGE, BLUE)):
            if y is not None:
                ax.scatter([x], [y], s=42, color=c, edgecolor="white", linewidth=1.5, zorder=2)
    ax.set_xticks([0, 1], [a, b])
    ax.set_xlim(-0.4, 1.4)
    ax.set_ylim(0, 1.08 * ax.get_ylim()[1])
    ax.grid(axis="x", visible=False)


def physics_plot(rows, path):
    families = [f for f in dict.fromkeys(r["family"] for r in rows)]
    fig, axes = plt.subplots(2, len(families), figsize=(2.3 * len(families) + 0.6, 5.2), squeeze=False)
    seeds = sorted({r["seed"] for r in rows})
    for c, f in enumerate(families):
        fixed = f in FIXED
        dots(axes[0][c], rows, f, "finish_s" if fixed else "throughput_per_h", seeds)
        axes[0][c].set_title(f, fontsize=10, color=INK)
        axes[0][c].set_ylabel("finish time, s (lower is better)" if fixed else "jobs per hour (higher is better)")
        dots(axes[1][c], rows, f, "min_centre_distance_m", seeds)
        axes[1][c].set_ylabel("closest robot centres, m")
    fig.suptitle("Gazebo runs: each line joins one seed's two arms. Missing dots: not every job finished.", fontsize=10,
                 color=INK, x=0.01, ha="left")
    fig.tight_layout()
    fig.savefig(path, dpi=150)
    plt.close(fig)


NICE = {"opposing": "one job each,\nopposite ends", "repeated": "stream of jobs\nthrough the aisle", "obstruction": "a crate blocks\nthe aisle for 25 s",
        "open": "open floor,\nno aisle"}


def outcome_plot(rows, path):
    """Jobs finished out of jobs released, summed over seeds."""
    families = [f for f in dict.fromkeys(r["family"] for r in rows) if f != "dispatch"]
    if not families:
        return
    fig, ax = plt.subplots(figsize=(7.4, 3.2))
    for k, (arm, color, name) in enumerate((("baseline", ORANGE, "no coordinator"), ("guarded", BLUE, "FleetIQ coordinator"))):
        for x, f in enumerate(families):
            runs = [r for r in rows if r["family"] == f and r["arm"] == arm]
            done, asked = sum(r["completed"] for r in runs), sum(r["released"] for r in runs)
            at = x + (k - .5) * .3
            ax.bar(at, 100 * done / asked, width=.27, color=color, label=name if x == 0 else None)
            ax.text(at, 100 * done / asked + 2, f"{done}/{asked}", ha="center", fontsize=9, color=INK)
    ax.set_xticks(range(len(families)), [NICE.get(f, f) for f in families])
    ax.set_ylim(0, 112)
    ax.set_yticks(range(0, 101, 25))
    ax.set_ylabel("jobs finished, %")
    ax.legend(frameon=False, loc="lower center", bbox_to_anchor=(.5, 1), ncol=2, fontsize=9)
    fig.tight_layout()
    fig.savefig(path, dpi=150)
    plt.close(fig)


def mapf_section(run, out_dir):
    data = json.loads((run / "results.json").read_text())
    rows = data["summary"]
    body = []
    for r in rows:
        saved, faster = r["soc_saved_by_cbs"], r["makespan_saved_by_cbs"]
        items = [i for i in data["records"] if (i["layout"], i["agents"]) == (r["layout"], r["agents"])]
        body.append([r["layout"], r["agents"], show(r["independent_conflicts_median"]),
                     f"{r['prioritized_solved']}/{r['instances']}", f"{r['cbs_solved']}/{r['instances']}",
                     show(r["prioritized_runtime_ms_median_all"], 2), show(r["cbs_runtime_ms_median_all"], 2),
                     show(float(median([i["cbs"]["high_level_expanded"] for i in items])), 0), r["both_solved"],
                     f"{show(float(median(saved)))} / {max(saved)}" if saved else "n/a",
                     f"{show(float(median(faster)))} / {max(faster)}" if faster else "n/a"])
    lines = table(["layout", "agents", "conflicts if uncoordinated", "prioritized solved", "CBS solved",
                   "prioritized ms", "CBS ms", "CBS nodes", "pairs", "cost saved by CBS, median / max",
                   "makespan saved, median / max"], body)
    fig, axes = plt.subplots(1, 2, figsize=(7.4, 3), sharey=True)
    for ax, layout in zip(axes, ("shelves", "open")):
        g = [r for r in rows if r["layout"] == layout]
        x = range(len(g))
        for s, c in (("prioritized", ORANGE), ("cbs", BLUE)):
            v = [100 * r[f"{s}_solved"] / r["instances"] for r in g]
            ax.plot(x, v, color=c, lw=2, marker="o", ms=7, markeredgecolor="white", label="CBS" if s == "cbs" else s)
        ax.set_xticks(list(x), [r["agents"] for r in g])
        ax.set_xlabel("agents")
        ax.set_title(layout, fontsize=10, color=INK)
        ax.set_ylim(0, 105)
    axes[0].set_ylabel("instances solved within 1 s, %")
    axes[0].legend(frameon=False, loc="lower left")
    fig.tight_layout()
    fig.savefig(out_dir / "mapf_solved.png", dpi=150)
    plt.close(fig)
    return lines


def dispatch_section(run):
    records = json.loads((run / "results.json").read_text())["records"]
    body = []
    for key in dict.fromkeys((r["robots"], r["load"]) for r in records):
        g = [r for r in records if (r["robots"], r["load"]) == key]

        def pair(name):
            return f"{median([float(r['greedy'][name]) for r in g]):.1f} / {median([float(r['hungarian'][name]) for r in g]):.1f}"
        d = [r["hungarian"]["mean_latency_s"] - r["greedy"]["mean_latency_s"] for r in g]
        e = [r["hungarian"]["empty_m"] - r["greedy"]["empty_m"] for r in g]
        body.append([key[0], key[1], len(g), pair("completed"), pair("mean_latency_s"),
                     f"{median(d):+.1f} ({min(d):+.1f} to {max(d):+.1f})", pair("empty_m"),
                     f"{median(e):+.1f} ({min(e):+.1f} to {max(e):+.1f})"])
    return table(["robots", "load", "seeds", "jobs done", "mean latency s", "paired latency difference s",
                  "empty driving m", "paired empty difference m"], body)


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("out", type=Path)
    for k in ("physics", "mapf", "dispatch"):
        p.add_argument(f"--{k}", type=Path)
    a = p.parse_args()
    a.out.mkdir(parents=True, exist_ok=True)
    lines = ["# Benchmark tables", "", "Generated by `scripts/bench_report.py`. Definitions: `docs/benchmark_protocol.md`.",
             "All robots are simulated."]
    if a.mapf:
        lines += ["", "## (i) Prioritized planning vs CBS, discrete graphs", "", *mapf_section(a.mapf, a.out)]
    if a.dispatch:
        lines += ["", "## (ii-a) Dispatch rule, traffic-free model (greedy / hungarian)", "", *dispatch_section(a.dispatch)]
    if a.physics:
        rows = load_physics(a.physics)
        (a.out / "physics_runs.json").write_text(json.dumps(rows, indent=1) + "\n")
        lines += ["", "## (iii) and (ii-b) Gazebo runs", "", *physics_tables(rows)]
        physics_plot(rows, a.out / "physics_pairs.png")
        outcome_plot(rows, a.out / "jobs_finished.png")
    (a.out / "TABLES.md").write_text("\n".join(lines) + "\n")
    print("\n".join(lines))


if __name__ == "__main__":
    main()
