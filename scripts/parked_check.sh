#!/usr/bin/env bash
# usage: parked_check.sh OUTDIR [FIRST_SEED] [LAST_SEED]
# Do guarded robots ever wait for ever? Runs new `repeated` and `obstruction` scenarios, three at a
# time (about 12 minutes for ten seeds). A pass/fail check on fresh seeds, not a speed measurement.
cd "$(dirname "$0")/.." || exit 1
out=${1:?}; first=${2:-201}; last=${3:-210}; mkdir "$out" || exit 2
out=$(readlink -f "$out")
python3 - "$out" "$first" "$last" <<'P'
import sys
sys.path.insert(0, "scripts")
import yaml
from bench_scenarios import make
for seed in range(int(sys.argv[2]), int(sys.argv[3]) + 1):
    for family in ("repeated", "obstruction"):
        open(f"{sys.argv[1]}/{family}_{seed}.yaml", "x").write(yaml.safe_dump(make(family, seed), sort_keys=False))
P
worker() { # INDEX: every third scenario
  ls "$out"/*.yaml | awk "NR % 3 == $1" | while read -r sc; do
    n=$(basename "$sc" .yaml)
    ROS_DOMAIN_ID=$((71 + $1)) timeout 300 tests/smoke/with_launch.sh "$out/$n.log" \
      "warehouse_bringup fleet.launch.py scenario:=$sc mode:=guarded truth:=true speed:=2.0" \
      python3 tests/smoke/bench_run.py "$sc" guarded "$out/$n.json" >"$out/$n.out" 2>&1 </dev/null
    echo "$n rc $?"
  done
}
worker 0 & worker 1 & worker 2 & wait
python3 - "$out" <<'P'
import glob, json, sys
bad = 0
for f in sorted(glob.glob(sys.argv[1] + "/*.json")):
    r = json.load(open(f)); ev = r["events"]; start = {}; wait = 0.0
    for e in ev:
        if e["source"] == "agent" and e["type"] == "waiting": start[e["robot"]] = e["t"]
        if e["source"] == "agent" and e["type"] == "grant_received" and e["robot"] in start:
            wait = max(wait, e["t"] - start.pop(e["robot"]))
    open_wait = max([r["simulated_s"] - t for t in start.values()], default=0.0)
    stuck = open_wait > 90
    bad += stuck or r["dual_occupancy_samples"] > 0 or r["entries_without_grant"] > 0
    print(f"{r['scenario']:17} jobs {len(r['completed_at_s'])}/{r['released_jobs']:<3} longest wait {wait:5.1f} s, still waiting at end {open_wait:5.1f} s,"
          f" both in aisle {r['dual_occupancy_samples']}, contacts {len(r['contact_episodes'])},"
          f" refreshes {sum(e['type'] == 'localization_refresh' for e in ev)}, failed {len(r['failed'])}{'  STUCK' if stuck else ''}")
print("runs", len(glob.glob(sys.argv[1] + "/*.json")), "problems", bad)
sys.exit(bool(bad))
P
