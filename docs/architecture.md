# Architecture

```mermaid
flowchart LR
  subgraph core["fleet_core: original C++17, no ROS"]
    JB[JobBook + assignment]
    PL[Prioritized / CBS planner]
    SE[ScheduleExecutor + LegGate]
    ZC[ZoneCoordinator + geometry]
  end
  subgraph ros["warehouse_fleet: ROS 2 nodes"]
    D[dispatcher] --- JB
    S[schedule_node] --- PL
    S --- SE
    Z[zone_coordinator] --- ZC
    A["robot_agent (one per robot)"]
  end
  D -- AssignJob --> A
  S -- ExecuteLeg --> A
  A -- ZoneCommand --> Z
  Z -- ZoneState --> A
  A -- Heartbeat --> D & S & Z
  A -- NavigateToPose --> N["Nav2 per robot: AMCL, NavFn, Rotation Shim + DWB, collision monitor"]
  N -- cmd_vel --> G[Gazebo Harmonic via ros_gz_bridge]
  G -- scan, IMU, wheel odometry --> N
  G -. "true poses, contacts" .-> E["evaluator only"]
```

A scenario starts either the dispatcher (jobs) or the schedule node (a planned mission), never both.
Simulator truth goes only to the evaluator. No fleet or navigation node subscribes to it.

## Packages

| Package | Contents |
|---|---|
| `fleet_core` | Planning, assignment, job rules, coordination state machines, command-line tool, GoogleTest suite |
| `warehouse_msgs` | Messages and services below |
| `warehouse_fleet` | ROS adapters around `fleet_core`, and the per-robot supervisor |
| `warehouse_description` | Geometry in one YAML file, generated worlds and planning graph, robot model |
| `warehouse_bringup` | Launch files, Nav2, SLAM and EKF settings, saved maps, node activation |
| `warehouse_tools` | Optional RViz view and local dashboard. Nothing else depends on it |

## Interfaces

| Name | Type | QoS | From -> to | Notes |
|---|---|---|---|---|
| `/fleet/heartbeats` | Heartbeat | reliable, 20 | agents -> dispatcher, schedule, coordinator | 20 Hz; stamped when the pose was measured, so old evidence is recognisable |
| `/fleet/events` | FleetEvent | reliable, latched, 200 | all -> log, evaluator, viewers | A late subscriber still gets recent history |
| `/zone/state` | ZoneState | reliable, 1 | coordinator -> agents | Only the newest matters. An agent ignores it after 0.5 s |
| `/zone/command` | ZoneCommand | service | agent -> coordinator | Request, release, cancel. Repeatable by request id |
| `/<robot>/assign_job` | AssignJob | service | dispatcher -> agent | Repeatable by job id; also asks for a job back |
| `/<robot>/execute_leg` | ExecuteLeg | service | schedule -> agent | Version and sequence number; see [schedule.md](schedule.md) |
| `/<robot>/request_nomotion_update` | std_srvs/Empty | service | agent -> AMCL | Only while parked and too uncertain to enter |
| `/fleet/mission` | Mission | service | dashboard -> dispatcher | Submit or cancel, repeatable |
| `/fleet/schedule` | Schedule | reliable, latched, 10 | schedule -> viewers | Predicted occupancy. Never authorizes motion |
| `/<robot>/scan`, `imu`, `wheel_odom`, `cmd_vel` | standard | bridge defaults | Gazebo <-> robot stack | `cmd_vel` is `Twist` in this installation |
| `/ground_truth/<robot>`, `/<robot>/contacts` | Odometry, Contacts | bridge defaults | Gazebo -> evaluator | Bridged only with `truth:=true` |

State topics are repeated periodically, so a lost message heals itself. Commands are services with ids,
so a lost reply is handled by repeating the command. Middleware: Fast DDS, the Jazzy default.

## Frames

One TF tree: `map` -> `<robot>/odom` (AMCL) -> `<robot>/base_link` (EKF) -> sensors
(robot_state_publisher). The EKF uses forward speed from the wheels and yaw rate from the gyro, so
no measurement is counted twice.

## Rules that carry the safety argument (simulation only, not certified)

1. The coordinator grants the aisle to one robot at a time and starts closed.
2. A robot outside may touch the aisle only with a current grant. The agent stops it otherwise.
3. The aisle opens again only after a release **and** a later fresh position outside it. Time alone never opens it.
4. Lost heartbeats, uncertain positions and restarts keep it closed. A parked robot that is too uncertain asks AMCL
   for a scan update once a second, because AMCL otherwise only updates while the robot moves.
5. An uncollected job moves to another robot only after its owner confirms failure or cancellation. Silence is not confirmation.
