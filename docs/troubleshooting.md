# Troubleshooting

Start with `./fleetiq doctor`. Every run writes its log next to its report under `runs/`.

| Symptom | Cause | What to do |
|---|---|---|
| `./fleetiq: No such file` | Wrong folder | `cd` to the project first |
| doctor warns about the clock | Some WSL hosts run the clock fast and step it back about every 31 s | In Windows: `wsl --shutdown`, then reopen. Runs avoid launching near a step, and durations use the raw clock |
| `ROS domain N is in use` | Another run, or a process left by one, holds the domain | Wait for it, or set another `ROS_DOMAIN_ID` |
| `startup failed after 60 s` | A Nav2 node never became active | Read the run's `.log`; it names the node |
| Report says `never started` | A robot did not localize or offer its services | Look for `waiting for` in the log |
| `holder position uncertain` | AMCL's estimate widens in the featureless aisle | Expected. The aisle stays closed until the estimate recovers |
| `localization_refresh` in the events | A parked robot is too uncertain to enter and asked for a scan update | Normal. If it repeats for long, the robot cannot recognise its surroundings |
| `bench-full` says `changed since the freeze` | The freeze record belongs to another build | Move `results/freeze.json` aside, then run `python3 scripts/benchmark.py freeze` |
| Nav2 `exit code -11` at shutdown | Nav2 containers often crash while closing, after results are saved | Harmless here; not fixed |
| `shutdown: forced`, exit code 4 | The Gazebo server ignored the stop signal (3 of 50 benchmark runs) | The results are already saved and valid. The run script closes it |
| Gazebo crashes on exit with `renderer:=gpu` | Mesa d3d12 driver under WSL | Use the default software renderer |
| Robot stopped and `out of service` | Navigation failed twice | Deliberate: restart that robot's agent after checking it |
| Slow or stuttering simulation | Too little CPU or memory | Close other programs, or use `speed:=1.0` |
