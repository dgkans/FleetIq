# Saved maps

| Map | Resolution | SHA-256 of the image |
|---|---|---|
| `aisle.pgm` | 0.05 m | `f526ee3d649f77b197211c75b43d242311ade49754dea3765596dd6adec5c591` |
| `open.pgm` | 0.05 m | `3447bf02c1f9c4f7205346b1aca5faa1deb8cd85f3b150849dd7ee7ecf5b574d` |

Both were recorded by driving robot r1 through Gazebo with SLAM Toolbox, not drawn by hand.
`./fleetiq map aisle` repeats the session: a fixed route that returns to places it has seen, for loop
closure. The new map is written under `runs/` and does not replace the saved one.

**Origin.** SLAM starts its map at the robot. The saved origin is shifted by the declared start pose
(-4.0, 1.4, heading 0), so the map frame equals the world frame. The shift is known in advance. It is
never fitted to simulator truth, so localization error can be measured honestly.

**Checked** with `scripts/check_map.py` against the layout file: median wall error 0.022 m (aisle) and
0.021 m (open), 95th percentile 0.044 m and 0.071 m, wall coverage 98.9% and 99.1%.
`scripts/check_roadmap.py` checks that a robot can turn at every graph point and drive every edge.
