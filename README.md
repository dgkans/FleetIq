# FleetIQ

**Two warehouse robots reach a one-lane aisle from opposite ends. Who goes first, and what happens if the
first one gets stuck halfway?**

FleetIQ is my answer: a small robot fleet that assigns jobs, plans routes that do not collide, and makes
robots take turns in the narrow parts. The planning and coordination code is written from scratch in C++17
and drives simulated robots through ROS 2, Nav2 and Gazebo.

![Two Gazebo runs of the same jobs, replayed side by side](docs/media/aisle_side_by_side.gif)

*The same two jobs, replayed from recorded Gazebo positions. Left: each robot navigates on its own, and
they jam head-on. Right: FleetIQ makes one wait. In this scenario type 1 of 5 uncoordinated runs jammed;
with a steady stream of jobs, 5 of 5 did.*

Everything here runs in simulation. It has not been tried on real robots and is not safety certified.

## What I found

![Jobs finished with and without the coordinator](results/heldout/jobs_finished.png)

- **Taking turns works when the aisle is busy.** Across three aisle scenarios, robots finished 39 of 70 jobs
  with the coordinator and 10 of 70 without it. They touched in 3 of 15 runs without it and never with it.
- **It costs time when nothing goes wrong**: about 12 seconds on a 90-second task.
- **The benchmark caught a bug in my own design.** In 2 of 15 coordinated aisle runs both robots waited politely
  forever. I kept those runs in the results, found the cause and fixed it afterwards.

The full story, including where my code loses, is in [RESULTS.md](RESULTS.md).

## How it works

1. **Jobs come in.** The dispatcher gives each job to a robot, greedily or with the Hungarian algorithm.
2. **Each robot drives itself** using Nav2: it finds itself on the map with its laser, plans a path and
   avoids obstacles.
3. **The aisle has a gatekeeper.** A robot must ask before entering, and only one gets permission at a time.
4. **Permission ends on evidence, not on a timer.** The aisle reopens only when the robot has been seen
   fully outside. If it goes silent or is unsure where it is, the aisle stays closed.
5. **Plans can change.** In planned mode the multi-robot planner decides the order in advance. If a robot
   falls behind, the others hold, everyone confirms the new plan, and stale commands are refused.

[docs/architecture.md](docs/architecture.md) has the diagram, the interfaces and the safety rules.

## What goes in, what comes out

### A robot run

**In:** a short YAML file with the robots and their jobs. This is
[contested.yaml](scenarios/physics/contested.yaml):

```yaml
layout: aisle
robots: [r1, r2]
assignment: fixed
horizon_s: 240          # give up after this many simulated seconds
jobs:
  - {id: j1, robot: r1, pickup: W2, dropoff: E1, release: 0, deadline: 180}
  - {id: j2, robot: r2, pickup: E2, dropoff: W1, release: 0, deadline: 180}
```

`W1`, `W2` are stations on the west side, `E1`, `E2` on the east, and the aisle lies between them.

**Run it:** `./fleetiq demo guarded`

**Out:** a JSON report under `runs/`. The important lines from a real run:

```text
end_reason              "all jobs terminal"                           every job ended
simulated_s             94.2                                          simulated seconds
completed_at_s          {"j2": 61.8, "j1": 94.1}                      when each job finished
failed                  []                                            no robot gave up
entries_without_grant   0                                             nobody entered without permission
contact_episodes        []                                            the robots never touched
min_centre_distance_m   1.37                                          closest the two centres came, metres
aisle_occupied_s        {"r2": [[33.7, 45.0]], "r1": [[62.3, 73.7]]}  who was in the aisle, from when to when
```

The report also holds every robot position and event, which is what the animations are drawn from.

### A planning problem

**In:** a map and the robots' start and goal cells. Here two robots swap ends of a corridor that has a
single side pocket ([passing_bay.txt](scenarios/mapf/passing_bay.txt)):

```text
grid 7 2 1.0
.......          . is free
###b###          # is a wall, b is the pocket
agent r1 0,0 6,0
agent r2 6,0 0,0
```

**Out:** a step-by-step route for each robot, or a clear reason why there is none:

```text
prioritized   priority_stuck    no plan exists with this fixed order
cbs           solved            total arrival time 15 steps, 0 collisions
  r1          0,0 1,0 2,0 2,0 3,0 4,0 5,0 6,0
  r2          6,0 5,0 4,0 3,0 3,1 3,0 2,0 1,0 0,0      r2 steps into the pocket (3,1)
```

![Three planners on the same eight-robot problem](docs/media/planners.gif)

*Eight robots, same starts and goals. With no coordination they collide 8 times. Both real planners avoid
that, and here Conflict-Based Search gets everyone there sooner (arrival times add up to 58 steps instead of 82).
This is the biggest gap in the benchmark, not a typical one. Grid animation, no physics.*

## When a robot falls behind

![A robot slows down in the aisle and the fleet replans](docs/media/replan.gif)

*The planner's own schedule, driven in Gazebo. One robot is slowed to a crawl inside the aisle. The delay is
detected, the other robot is held outside, and both finish on a new plan.*

## The real thing on screen

| Gazebo | RViz |
|---|---|
| ![Gazebo window](docs/media/gazebo.png) | ![RViz view](docs/media/rviz.png) |

*Left: the orange robot is in the aisle while the blue one waits its turn. Right: the live view, with laser scans,
planned paths and the aisle (green means free).*

## Try it

**Planning only.** Any Ubuntu 24.04 machine, no ROS needed:

```bash
sudo apt install cmake g++ libgtest-dev python3-matplotlib python3-yaml
./fleetiq build-core && ./fleetiq test-core
./fleetiq mapf-demo          # writes routes and small HTML replays under runs/
```

**Full simulation.** Needs [ROS 2 Jazzy](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html)
and about 8 GB of memory:

```bash
sudo apt install ros-jazzy-desktop ros-dev-tools
source /opt/ros/jazzy/setup.bash
sudo rosdep init; rosdep update                  # "already exists" is fine
rosdep install --from-paths src --ignore-src -y
./fleetiq doctor             # checks the machine, changes nothing
./fleetiq build
./fleetiq demo guarded       # about a minute, no window; "exit 0" means it was fully observed
```

| Command | What it shows |
|---|---|
| `./fleetiq demo baseline` | The same jobs without the coordinator |
| `./fleetiq planned delay` | Planned schedule, slow robot, new plan |
| `./fleetiq faults` | Lost contact, a coordinator crash, a blocked aisle, a robot unsure of its position |
| `./fleetiq jobs`, `./fleetiq three-robots` | Deadlines, cancelling and handing over jobs; a third robot |
| `./fleetiq up`, then `./fleetiq view` or `./fleetiq dashboard` | A live fleet you can send jobs to |
| `./fleetiq test`, `./fleetiq gates` | Automated tests; every simulation check (several minutes) |

`./fleetiq help` lists the rest. If something fails, see [docs/troubleshooting.md](docs/troubleshooting.md).

## What I wrote and what I used

**Written here:** prioritized space-time A*, Conflict-Based Search, a small exhaustive solver to check them
against, an independent plan checker, greedy and Hungarian assignment, deadlock detection, the aisle
coordinator, the schedule executor with replanning, job handling, the ROS 2 nodes, the benchmark and the
viewers. CBS and the Hungarian method are published algorithms; the implementations are mine.

**Used and configured:** Nav2 (AMCL, NavFn, Rotation Shim, DWB, collision monitor), SLAM Toolbox,
robot_localization, Gazebo Harmonic, ros_gz and RViz. The warehouse and robot models are simple shapes made
for this project; there are no third-party meshes, maps or images.

I built this with an AI coding assistant (Claude Code).

Tested with Ubuntu 24.04 under WSL2, Nav2 1.3.14, SLAM Toolbox 2.8.5, robot_localization 3.8.4,
ros_gz 1.0.25, RViz 14.1.25 and GCC 13.

## Known limits

- Simulation only, with two robots in the benchmark and three in one demo.
- Robots never reverse, because the laser cannot see behind them.
- The coordinator protects the aisle. On open floor, robots rely on Nav2 alone.
- If a robot's supervising program dies, Nav2 still finishes the move it was on.
- After the results are saved, Nav2 often crashes while shutting down, and Gazebo sometimes has to be force-closed.

## Find your way around

| | |
|---|---|
| [src/fleet_core](src/fleet_core) | Planning and coordination library, no ROS |
| [src/warehouse_fleet](src/warehouse_fleet) | ROS 2 nodes that connect it to the robots |
| [docs/formats.md](docs/formats.md), [docs/schedule.md](docs/schedule.md) | File formats; how plans are executed |
| [docs/evidence.md](docs/evidence.md) | Each claim with its source, command, test and a way it can fail |
| [docs/benchmark_protocol.md](docs/benchmark_protocol.md) | Benchmark rules, fixed before the runs |

## License

[MIT](LICENSE). ROS 2, Nav2, Gazebo and the other tools keep their own licenses.
