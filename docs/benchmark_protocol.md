# Benchmark protocol

Written before the held-out runs. Three comparisons are kept apart, and each changes one thing.

| | Question | Where | Changed | Held fixed |
|---|---|---|---|---|
| i | Prioritized planning vs CBS | Discrete graph, no Gazebo | Solver | Instances, horizon, 1 s limit |
| ii-a | Greedy vs Hungarian dispatch | Traffic-free travel model | Assignment rule | Jobs, releases, routes, speed |
| ii-b | Greedy vs Hungarian dispatch | Gazebo, open layout | Assignment rule | Jobs, releases, Nav2, mode |
| iii | Independent vs guarded Nav2 | Gazebo | Reservation gate | Jobs, robots, waypoints, Nav2 settings |

## Physics scenario families

| Family | Layout | Workload | Horizon (simulated) |
|---|---|---|---|
| opposing | aisle | Fixed: one crossing job per robot from opposite ends | 200 s |
| repeated | aisle | Timed stream: up to 5 crossing jobs per robot | 200 s |
| obstruction | aisle | As opposing, plus a crate in the aisle for 25 s | 200 s |
| open | open floor | The same stream generator as repeated | 200 s |
| dispatch (ii-b) | open floor | Pairs of jobs without a preset robot | 200 s |

`scripts/bench_scenarios.py` derives every scenario from its family and seed. Development seeds (1, 2)
are for debugging and piloting. Held-out seeds (101-105) are run once, after the freeze.

## Procedure

- One simulation at a time, no GUI, software rendering, requested speed 2x.
- Each pair uses the same scenario file. The arm that goes first alternates from pair to pair.
- Every run starts new processes in its own ROS domain and Gazebo partition.
- `results/freeze.json` records digests of source, binaries, maps and scenarios. The runner refuses to
  start if any differs.
- A run whose fleet never starts is an infrastructure failure: it is kept, counted and repeated once.
  A run that starts is never repeated, whatever its outcome.
- Durations and planner limits use the raw hardware clock. Mission logic uses simulation time.
- Not seedable: Gazebo sensor noise, thread scheduling, message timing and AMCL sampling. The same
  scenario therefore gives slightly different runs.

## Definitions (fixed in advance)

| Metric | Definition |
|---|---|
| Success | Jobs completed within the horizon / jobs released. Failed runs stay in the denominator |
| Throughput | Completed jobs x 3600 / horizon. The full horizon counts even if a run ends early |
| Latency | Release to completion, completed jobs only |
| Finish time | Completion of the last job, fixed workloads only, when all jobs completed |
| Queue wait | From asking for the aisle to receiving the grant. Never counted as a stall |
| Stall | A robot with an active navigation goal moves less than 0.10 m for at least 15 s. A navigation retry does not end a stall |
| Unresolved stall | A stall that lasts until the run or the job ends. Not proof of a deadlock |
| Contact | Gazebo contact on a robot body other than wheel on floor. Gaps under 1 s are one episode |
| Dual occupancy | Both true footprints overlap the aisle in one synchronized 10 Hz sample |
| Entry without grant | A true footprint enters while the robot is not the last grant holder (guarded only) |
| Lost observations | 1 - received / expected 10 Hz truth samples. Above 5% the run's safety counts are marked unavailable |
| Peak memory | Largest sum of proportional memory (PSS) over the run's processes, sampled every 10 s |

Paired differences are guarded minus independent, or Hungarian minus greedy, per seed. Five seeds
support medians and ranges, not significance claims.

## Known before the held-out runs (from the pilot)

- Reversing is disabled in both arms, because the scanner cannot see behind the robot. Two robots that
  meet head-on in the aisle therefore cannot back out. A robot that can reverse safely might resolve
  some of these jams, so the independent arm's failure rate is specific to this robot.
- The open layout has no aisle, so both arms do the same thing there. That family shows run-to-run
  noise, and that the reservation code costs nothing when it is not needed.
- The coordinator only manages the aisle. Contacts on the open floor are outside its scope.
- A robot whose navigation fails twice is taken out of service, so one jam can cost all later jobs.
- About 1 in 40 arrivals takes a few extra seconds because the controller swings once at the goal.
