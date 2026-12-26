# Evidence

Each claim, where it is implemented, how to check it, and one way it can fail. Everything is simulated.
Commands write reports under `runs/`, which is not part of the repository. Benchmark data is in
[results/heldout](../results/heldout/TABLES.md).

## Claims

| Claim | Source | Command | Test or output | One failure mode |
|---|---|---|---|---|
| CBS finds minimum-cost collision-free plans on a grid | [planners](../src/fleet_core/src/planners.cpp) | `./fleetiq test-core` | `Mapf.RandomTinyInstancesAgreeWithOracle`: agrees with an exhaustive solver on small cases | Runs out of time in crowds: 9 of 20 instances with 16 agents on the open grid |
| Prioritized planning is fast but incomplete | same | `./fleetiq mapf-demo` | `Mapf.FixedPriorityFailsWhereCbsSucceeds` | The fixed order fails on 8 of 20 shelf instances with 8 agents |
| Plans are checked by code the planners do not share | [checker](../src/fleet_core/src/checker.cpp) | `./fleetiq test-core` | `Checker.FlagsVertexSwapGoalHoldAndIllegalMoves` | It checks the grid, not continuous robot motion |
| Hungarian assignment is optimal for one batch | [assignment](../src/fleet_core/src/assignment.cpp) | `./fleetiq test-core` | `Assignment.MatchesBruteForceOnRandomRectangles` | No measurable gain with two robots in Gazebo |
| One robot at a time holds the aisle | [zone coordinator](../src/fleet_core/src/zone_coordinator.cpp) | `./fleetiq demo guarded` | `ZoneFuzz.NeverTwoRobotsInsideUnderLossyTelemetry`; 0 s of double occupancy in 15 held-out aisle runs | If an agent process dies, Nav2 finishes the current move without the guard |
| Losing contact never frees the aisle | same | `./fleetiq faults` | `Zone.LostHeartbeatBlocksForeverUntilEvidenceReturns`; `heartbeat` check | A robot that never comes back keeps the aisle closed until an operator acts |
| A coordinator crash is survived | [coordinator node](../src/warehouse_fleet/src/zone_coordinator.cpp) | `./fleetiq faults` | `Zone.RestartUsesNewGenerationsAndNeedsFreshProof`; `restart` check | Grant numbers use host uptime, so agents must restart if that host reboots |
| A parked, uncertain robot recovers | [robot agent](../src/warehouse_fleet/src/robot_agent.cpp) | `./fleetiq faults` | `uncertain` check: failed before the fix, passes after | Needs a usable laser view; a robot lost in empty space stays blocked |
| A delay leads to a new plan, and old commands are refused | [schedule](../src/fleet_core/src/schedule.cpp) | `./fleetiq planned delay` | `Schedule.IdleRobotsRefuseTheOldVersionBeforeANewPlanExists`; recording re-checked by `scripts/check_events.py` | Restarting the schedule node during a mission is not supported |
| A job moves only after its robot has given it up | [job book](../src/fleet_core/src/job_book.cpp) | `./fleetiq jobs` | `JobBook.SilenceNeverReassigns`; `jobs` check | A silent robot's job waits rather than being done twice |
| The coordinator beats no coordinator in a contested aisle | [benchmark](../scripts/benchmark.py) | `./fleetiq bench-smoke`, `bench-full` | 39 of 70 jobs against 10 of 70; [RESULTS.md](../RESULTS.md) | About 12 s slower when no jam would have happened |
| Localization works on saved maps | [Nav2 settings](../src/warehouse_bringup/config/nav2.yaml) | `./fleetiq nav stations` | About 2 cm error against simulator truth | Uncertainty grows in the featureless aisle |

## Milestones

Raw outputs live in `runs/` on the development machine and are not published. The last full check was on
24 December 2026: 70 C++ tests (also clean under address and undefined-behaviour sanitizers), 9 model and world
tests, 34 Python tests, a launch test, a roadmap clearance check, and 16 simulation checks.

| Milestone | Command | Outcome | Artifact |
|---|---|---|---|
| 0 Environment | `./fleetiq doctor` | Verified | Terminal output |
| A Planning library | `./fleetiq test-core`, `mapf-bench` | Verified | [tables](../results/heldout/TABLES.md), [animation](media/planners.gif) |
| 1 One robot | `./fleetiq launch-test`, `nav stations` | Verified | `runs/gates-2/nav-stations.json` |
| 2 Map and navigate | `./fleetiq map aisle`, `nav blocked` | Verified; mapping last run on 23 December | [saved maps](../src/warehouse_bringup/maps), [method](map.md) |
| 3 Two robots | `./fleetiq demo baseline` | Verified | Benchmark, uncoordinated runs |
| 4 Aisle coordinator | `./fleetiq demo guarded`, `faults`, `jobs` | Verified | `runs/gates-2` |
| B Plan driven through Nav2 | `./fleetiq planned delay` | Verified, recording re-checked offline | [replay](media/replan.mp4) |
| 5 Benchmark | `./fleetiq bench-full` | 50 of 50 runs observed; found one bug, fixed afterwards | [RESULTS.md](../RESULTS.md) |
| 6 Demo and handoff | `./fleetiq view`, `dashboard`, `replay` | Verified | [media](media) |

**Hosted checks:** the GitHub Actions workflow builds everything and runs the unit tests. It passed on the first commit
(`2420047`). It does not run Gazebo.

**Written but not verified:** the HTML route replays from `mapf-demo` have not been opened in a browser. The live
dashboard was tested through its API.

**Observed:** in the last full check the three-robot run passed, but Gazebo then had to be force-closed.

## Short demo

1. `./fleetiq mapf-demo`: routes for four small puzzles, seconds.
2. `./fleetiq demo guarded`: two robots take turns, about a minute.
3. `./fleetiq demo baseline`: the same jobs without the coordinator. A jam is common but not certain.
4. `./fleetiq planned delay`: one robot is slowed and the fleet replans, about two minutes.
5. Live: `./fleetiq up`, then `./fleetiq view` and `./fleetiq dashboard` in two more terminals.

## Restarting

Press Ctrl-C in the terminal that runs `./fleetiq up` and wait for it to return, then start it again. Scripted runs
clean up after themselves. If a run reports that its ROS domain is in use, another run is still active; let it finish.
After a reboot nothing needs restoring: open a terminal in the project and run the command again.
