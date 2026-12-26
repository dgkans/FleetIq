# File formats

Lines starting with `//` are comments. Distances are metres; planner time is integer ticks.

## `fleetiq-graph 1` and `fleetiq-instance 1`

| Record | Meaning |
|---|---|
| `vertex NAME X Y [bay] [capacity=N]` | Vertex. `bay` marks a holding bay. MAPF solvers reject any capacity other than 1. |
| `edge A B [directed]` | Bidirectional unless `directed`. |
| `grid W H [CELL]` + H rows | `.` free, `#` blocked, `b` bay. Vertices are named `x,y`; neighbours are 4-connected. |

An instance may also contain:

| Record | Meaning |
|---|---|
| `name TEXT` | Instance name. |
| `graph PATH` | Load a graph file, relative to the instance. |
| `agent NAME START GOAL` | Fixed MAPF agent. Starts must be distinct and goals unique. |
| `robot NAME VERTEX`, `job NAME PICKUP DROPOFF` | Assignment batch. |

## Planning rules (all solvers and the checker)

- One tick per move or wait. No shared vertex at a tick, and no opposite traversals of one edge.
- An agent finishes at its last arrival and occupies its goal from then on.
- Cost is the sum of arrival ticks. CBS is optimal for this discrete problem only, and only when
  the result says `proven_optimal`. Nothing here is a guarantee about continuous robot motion.

| Status | Meaning |
|---|---|
| `solved` | Plan found; the independent checker's verdict is included. |
| `infeasible` | Proven: no plan at any horizon. |
| `priority_stuck` | This priority order has no plan. The instance may still be solvable. |
| `horizon_exhausted` | No plan within the horizon. |
| `timed_out`, `node_limit` | Budget hit. This is not evidence of infeasibility. |

`approx_peak_bytes` is an upper estimate of the CBS tree size, not measured process memory.
