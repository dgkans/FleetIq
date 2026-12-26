#!/usr/bin/env bash
# usage: run_lidar_smoke.sh {gpu|software} LOGDIR. Starts and stops only its own processes.
set -o pipefail
here=$(cd "$(dirname "$0")" && pwd); mode=${1:?}; logs=${2:?}; mkdir -p "$logs"
source /opt/ros/jazzy/setup.bash
export GZ_PARTITION="fleetiq_smoke_$$" ROS_DOMAIN_ID=$((60 + $$ % 40)) ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
case $mode in
  gpu) export GALLIUM_DRIVER=d3d12 MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA ;;
  software) export LIBGL_ALWAYS_SOFTWARE=1 ;;
  *) echo "mode must be gpu or software" >&2; exit 2 ;;
esac
pids=()
cleanup() {
  for p in "${pids[@]}"; do kill -INT -- "-$p" 2>/dev/null || true; done
  for _ in $(seq 60); do
    alive=0; for p in "${pids[@]}"; do kill -0 -- "-$p" 2>/dev/null && alive=1; done
    [ $alive = 0 ] && { echo "clean shutdown"; return; }; sleep 0.25
  done
  echo "forced shutdown"; for p in "${pids[@]}"; do kill -KILL -- "-$p" 2>/dev/null || true; done
}
trap 'rc=$?; cleanup; wait "${pids[0]}" 2>/dev/null; echo "gz exit code $?"; exit $rc' EXIT
set -m  # each background job gets its own process group
gz sim -s -r -v 3 "$here/lidar_wall.sdf" >"$logs/$mode-gz.log" 2>&1 & pids+=($!)
ros2 run ros_gz_bridge parameter_bridge /scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan \
  /clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock >"$logs/$mode-bridge.log" 2>&1 & pids+=($!)
set +m
python3 "$here/check_scan.py"
