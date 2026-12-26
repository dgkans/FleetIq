#!/usr/bin/env bash
# usage: gates.sh OUTDIR   Every physics gate, three simulations at a time (about 8 minutes).
# These are pass/fail checks, not measurements; the benchmark runs one simulation at a time.
cd "$(dirname "$0")/.." || exit 1
out=${1:?}; mkdir "$out" || exit 2
P=$PWD/scenarios/physics; W=tests/smoke/with_launch.sh; T=tests/smoke
run() { # NAME DOMAIN LAUNCH COMMAND...
  local n=$1 d=$2 l=$3; shift 3
  ROS_DOMAIN_ID=$d timeout 300 $W "$out/$n.log" "warehouse_bringup $l truth:=true speed:=2.0" "$@" >"$out/$n.out" 2>&1
  echo "$n rc $?"
}
nav() { run "nav-$1" "$2" nav.launch.py python3 $T/m2_gate.py "$1" "$out/nav-$1.json"; }
fault() { run "$1" "$2" "fleet.launch.py scenario:=$P/contested_short.yaml mode:=guarded" python3 $T/fault_gate.py "$1" "$P/contested_short.yaml" "$out/$1.json"; }
plan() { run "plan-$1" "$2" "fleet.launch.py scenario:=$P/planned_swap.yaml mode:=guarded" python3 $T/schedule_gate.py "$1" "$P/planned_swap.yaml" "$out/plan-$1.json" "$out/plan-$1-bag"
  (source /opt/ros/jazzy/setup.bash; source install/setup.bash; python3 scripts/check_events.py "$out/plan-$1-bag" >"$out/plan-$1-offline.out"); echo "plan-$1-offline rc $?"; }
fleet() { ROS_DOMAIN_ID=$3 timeout 300 scripts/run_scenario.sh "$P/$1.yaml" "$2" "$out" | sed 's/exit/rc/'; }
{
  ( nav stations 71; nav blocked 71; fault heartbeat 71; fault restart 71; fleet open_crossing guarded 71 ) &
  ( plan delay 72; plan nominal 72; fault obstructed 72; fault uncertain 72; run isolation 72 "nav.launch.py layout:=open robots:=r1,r2" python3 $T/isolation_gate.py "$out/isolation.json" ) &
  ( run jobs 73 "fleet.launch.py scenario:=$P/job_control.yaml mode:=guarded" python3 $T/jobs_gate.py "$P/job_control.yaml" "$out/jobs.json"
    nav turnaround 73; fleet three_robots guarded 73; fleet contested guarded 73 ) &
  wait
} | tee "$out/summary.txt"
# rc 4: the check passed, but Gazebo ignored the stop signal afterwards and had to be force-closed.
grep "rc 4$" "$out/summary.txt" | sed 's/rc 4/passed, simulator force-closed/'
grep -v "rc [04]$" "$out/summary.txt" && exit 1
echo "all gates passed"
