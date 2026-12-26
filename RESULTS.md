# Results

Everything here is **simulated**: two robots in Gazebo Harmonic, or agents on a grid. The rules,
metrics and definitions were fixed in [docs/benchmark_protocol.md](docs/benchmark_protocol.md) before
the held-out scenarios were run, once, on 23 December 2026. Full tables:
[results/heldout/TABLES.md](results/heldout/TABLES.md). Per-run data:
[physics_runs.json](results/heldout/physics_runs.json).

## 1. Does the aisle coordinator help?

The same robots, jobs, waypoints and Nav2 settings, with and without the reservation. Five seeds per
row, 200 simulated seconds each.

![Jobs finished with and without the coordinator](results/heldout/jobs_finished.png)

| Scenario | | Jobs finished | Runs that jammed or hung | Robots touched | Both in the aisle at once |
|---|---|---|---|---|---|
| One job each, opposite ends | without | 8 / 10 | 1 of 5 | 0 | 48.1 s |
| | with | 10 / 10 | 0 | 0 | 0 s |
| Stream of jobs through the aisle | without | 2 / 50 | 5 of 5 | 3 times | 241.5 s |
| | with | 21 / 50 | **1 of 5** | 0 | 0 s |
| A crate blocks the aisle for 25 s | without | 0 / 10 | 5 of 5 | 7 times | 151.2 s |
| | with | 8 / 10 | **1 of 5** | 0 | 0 s |
| Open floor, no aisle | without | 50 / 50 | 0 | 0 | n/a |
| | with | 50 / 50 | 0 | 0 | n/a |

**What this shows**

- When the aisle is contested, robots without a coordinator usually meet head-on and stay stuck. The
  coordinator kept them apart in all 15 aisle runs, with no contact and no entry without permission.
- **It is slower when nothing goes wrong.** In the four "one job each" pairs where both versions
  finished, the coordinator took a median of 11.6 s longer (4.8 to 13.1 s), because the second robot
  waits outside until the first is confirmed clear.
- It is not a throughput miracle. One aisle is a bottleneck: 21 of 50 jobs fitted in 200 s.
- With no aisle it changes nothing, as expected.

**What weakens the comparison**

- These robots may not reverse, in either version, because the laser cannot see behind them. A robot that
  could back out safely might clear some of the jams, so the uncoordinated result is specific to this robot.
- A robot is taken out of service after navigation fails twice, so one jam can cost all later jobs.
- Five seeds support medians and ranges, not claims of statistical significance.

### The benchmark found a real bug

In two of the 15 coordinated aisle runs, both robots waited outside until time ran out (`repeated` 101
and `obstruction` 103). They were safe, but stuck for good.

A waiting robot may not be let in while its position uncertainty is above 0.12 m. Those two robots had
parked at 0.122 m and 0.123 m. The localizer (AMCL) only updates while a robot moves, so the number could
never improve, and the coordinator rightly kept the aisle closed.

The fix: a parked robot that is too uncertain asks AMCL for a scan update, once a second, until it is
good enough. The safety limit is unchanged. A new check blurs a waiting robot's position on purpose. It
failed before the fix and passes after it (`./fleetiq faults`).

**The tables above are from before the fix and have not been touched.** The fix was then tried on 20
scenarios nobody had run before (seeds 201 to 210, coordinator on):

| Scenario | Runs | Stuck | Jobs finished | Robots touched | Both in the aisle |
|---|---|---|---|---|---|
| Stream of jobs | 10 | 0 | 49 / 100 (no run fitted more than 5) | 0 | 0 s |
| Crate in the aisle | 10 | 0 | 20 / 20 | 0 | 0 s |

Robots needed the new scan update in 6 of these 20 runs. The longest completed wait was 52.9 s. One run's
simulator had to be force-closed after its results were saved. Raw output:
[results/after_fix_check.txt](results/after_fix_check.txt), from `scripts/parked_check.sh`.

That is a pass/fail check, run three simulations at a time. It is not a new benchmark, and it has no
uncoordinated runs to compare with.

## 2. Prioritized planning or Conflict-Based Search?

Twenty held-out instances per row, one second per solve, on a grid with no physics.

![Share of instances solved](results/heldout/mapf_solved.png)

| Layout | Agents | Prioritized solved | CBS solved | Median time, prioritized / CBS | Arrival time CBS saved, median / largest |
|---|---|---|---|---|---|
| Shelves | 4 | 20 / 20 | 20 / 20 | 0.01 / 0.01 ms | 0 / 5 steps |
| Shelves | 8 | 12 / 20 | **17 / 20** | 0.06 / 23 ms | 8.5 / 24 steps (10 pairs) |
| Shelves | 16 | 0 / 20 | 0 / 20 | 0.09 / 1000 ms | n/a |
| Open | 8 | 20 / 20 | 20 / 20 | 0.04 / 0.08 ms | 1.5 / 11 steps |
| Open | 16 | **20 / 20** | 11 / 20 | 0.11 / 433 ms | 10 / 17 steps (11 pairs) |

Neither wins everywhere. In narrow shelves CBS finds plans that a fixed priority order cannot. On a
crowded open floor prioritized planning always answered at once, while CBS often ran out of time.
"Prioritized" means one fixed order without restarts; trying several orders would solve more.

## 3. Greedy or Hungarian job assignment?

| Where | Robots | Load | Mean job latency, Hungarian minus greedy: median (range) |
|---|---|---|---|
| Travel-time model, no traffic, 20 seeds | 2 | light | -1.0 s (-5.3 to +2.7) |
| | 4 | light | -3.9 s (-7.3 to -2.2) |
| | 8 | light | -7.8 s (-9.7 to -4.8) |
| | 8 | heavy | -5.3 s (-7.5 to -0.5) |
| Gazebo, 5 seeds | 2 | pairs of jobs | **no benefit**: 45 vs 44 of 60 jobs; median latency +0.6 s (-0.5 to +1.8) |

Hungarian assignment pays off with many robots to choose between. With two robots it made no measurable
difference in the physics simulation.

## How good was the measurement?

All 50 Gazebo runs started and finished, no position samples were lost, simulation speed was 1.96x or
better, and the simulation used at most 985 MiB. Source, binaries, maps and scenarios matched the
[freeze record](results/freeze.json) before and after. Changes made since then:
[results/after_freeze.patch](results/after_freeze.patch).

## Reproduce

```bash
./fleetiq mapf-bench --first-seed 100 --seeds 20   # comparison 2, about a minute
./fleetiq bench-smoke                   # one Gazebo pair, about 3 minutes
mv results/freeze.json results/freeze-original.json
python3 scripts/benchmark.py freeze     # record your own build
./fleetiq bench-full                    # all 50 Gazebo runs, about 1.5 hours
```

`bench-full` refuses to run if anything differs from the freeze record, and your own build always differs
from mine. Repeated runs give slightly different numbers: sensor noise and message timing are not seedable.
