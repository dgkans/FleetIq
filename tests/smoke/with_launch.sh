#!/usr/bin/env bash
# usage: with_launch.sh LOGFILE "LAUNCH ARGS" COMMAND...
# Runs COMMAND beside an isolated launch. Always stops that launch, including when this script is
# itself interrupted or terminated (for example by `timeout`), and fails if anything survives.
log=${1:?}; launch_args=${2:?}; shift 2
root=$(cd "$(dirname "$0")/../.." && pwd)
source /opt/ros/jazzy/setup.bash; source "$root/install/setup.bash"
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-$((60 + $$ % 40))} ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
# One simulation per domain: two would silently mix their clocks and transforms.
lock="${XDG_RUNTIME_DIR:-/tmp}/fleetiq_domain_$ROS_DOMAIN_ID.lock"
exec 9>"$lock"; flock -n 9 || { echo "ROS domain $ROS_DOMAIN_ID is in use by another run" >&2; exit 5; }
export GZ_PARTITION="fleetiq_$$"
# Some WSL hosts step the system clock back about every 31 s, and a step during discovery can lose
# messages. If one is due within the startup time, wait until it is over (11 s at most).
last=$(journalctl -b -q -n1 -g "Clock change detected" -o short-unix --since "-40s" 2>/dev/null | cut -d. -f1)
if [ -n "$last" ]; then
  due=$((last + 31 - $(date +%s)))
  [ "$due" -lt 9 ] && [ "$due" -gt -3 ] && sleep $((due + 2))
fi
set -m
ros2 launch $launch_args >"$log" 2>&1 & launch=$!
"$@" & command=$!
set +m
stop() {
  rc=$?; trap '' INT TERM; trap - EXIT
  [ -n "$1" ] && rc=$1
  kill -INT -- "-$command" 2>/dev/null
  kill -INT "$launch" 2>/dev/null  # launch forwards the interrupt to its own children
  for _ in $(seq 60); do kill -0 -- "-$launch" 2>/dev/null || break; sleep 0.25; done
  kill -KILL -- "-$command" 2>/dev/null
  if kill -0 -- "-$launch" 2>/dev/null; then
    echo "shutdown: forced"; kill -KILL -- "-$launch"; [ "$rc" = 0 ] && rc=4
  else echo "shutdown: clean"; fi
  exit "$rc"
}
trap 'stop ""' EXIT; trap 'stop 143' TERM; trap 'stop 130' INT
wait "$command"
