#!/usr/bin/env bash
# Read-only environment report. Exit 0 = everything required for the full project is present.
set -u
missing=0
need() { if command -v "$1" >/dev/null; then echo "ok       $1"; else echo "MISSING  $1"; missing=1; fi; }
echo "workspace: $PWD"
. /etc/os-release; echo "os:        $PRETTY_NAME ($(uname -m)), kernel $(uname -r)"
grep -qi microsoft /proc/version && echo "wsl:       yes, /dev/dxg $([ -e /dev/dxg ] && echo present || echo absent)"
echo "cpus:      $(nproc)"; free -h | sed 's/^/           /'
echo "disk:      $(df -h --output=avail . | tail -1 | tr -d ' ') available"
python3 - <<'PY'
import time
RAW = time.CLOCK_MONOTONIC_RAW
m, r = time.monotonic(), time.clock_gettime(RAW); time.sleep(10)  # the error comes in bursts
drift = (time.monotonic() - m) / (time.clock_gettime(RAW) - r) - 1
print(f"clock:     {drift:+.2%} against the hardware clock" + ("" if abs(drift) < 0.005 else
      "  WARNING: startup can fail and speed figures are skewed; on WSL run `wsl --shutdown` in Windows"))
PY
echo "display:   DISPLAY=${DISPLAY:-} WAYLAND_DISPLAY=${WAYLAND_DISPLAY:-}"
if command -v glxinfo >/dev/null; then
  for driver in "" d3d12; do
    printf 'renderer:  GALLIUM_DRIVER=%-6s ' "${driver:-unset}"
    if [ -n "$driver" ]; then export GALLIUM_DRIVER=$driver MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA; fi
    timeout 10 glxinfo -B 2>/dev/null | sed -n 's/^OpenGL renderer string: //p' | grep . || echo unavailable
  done
  unset GALLIUM_DRIVER MESA_D3D12_DEFAULT_ADAPTER_NAME
fi
if [ -f /opt/ros/jazzy/setup.bash ]; then
  set +u; . /opt/ros/jazzy/setup.bash; set -u; echo "ok       /opt/ros/jazzy"
  for p in ros_gz_sim ros_gz_bridge nav2_bringup slam_toolbox robot_localization xacro rviz2; do
    if v=$(ros2 pkg xml "$p" -t version 2>/dev/null); then echo "ok       $p $v"
    else echo "MISSING  $p"; missing=1; fi
  done
else echo "MISSING  /opt/ros/jazzy"; missing=1; fi
for t in g++ cmake python3 colcon rosdep gz ffmpeg; do need "$t"; done
exit $missing
