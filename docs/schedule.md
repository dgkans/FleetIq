# Executing a multi-agent plan

The planner works in discrete ticks on the aisle roadmap (`graphs/aisle.txt`). Real robots do not keep
ticks, so the plan supplies the **order** in which robots visit each vertex and the coordinator
supplies **permission** for the aisle. Neither trusts the planned times for safety.

| Step | Rule |
|---|---|
| Release a leg | The robot's previous leg is confirmed, and every robot ordered earlier at the target has left it |
| Enter the aisle | The aisle is one exclusive vertex. The agent also needs a grant from the zone coordinator |
| Repeat a command | `ExecuteLeg` carries a schedule version and sequence number. Repeating it only returns its state |
| Detect a delay | A leg runs more than `late_after` (15 s) past its expected duration |
| Replan | Robots outside the aisle finish their leg and hold; a robot inside finishes crossing. **Every** robot must acknowledge the new version first, so an old command is then refused |
| Give up | After `max_replans` (3) the mission fails and says so |

`./fleetiq planned delay` exercises this in Gazebo, and `scripts/check_events.py` re-checks the bag
from events and ground truth without using the fleet code.

ROS middleware is the Jazzy default, Fast DDS.

## Known limits

- The entry guard runs in the robot's agent. If that process dies, Nav2 still finishes its current goal.
- Restarting the schedule node during a mission is not supported.
- A forged command with the current version number cannot be told from a real one.
- Localization uncertainty grows in the featureless aisle, so the coordinator can report "holder
  position uncertain" and keep the aisle closed for longer than necessary. A parked robot recovers by
  requesting scan updates; a moving one recovers when it sees more of the map.
- Grant numbers come from the coordinator host's uptime, so agents must be restarted if that host reboots.
