#!/usr/bin/env bash
# Runs beside a live interactive fleet: dashboard API, RViz and the Gazebo window on a virtual display.
out=${1:?}; url=http://127.0.0.1:8051
export DISPLAY=:97
Xvfb :97 -screen 0 1280x860x24 >/dev/null 2>&1 & x=$!
sleep 14
ros2 run warehouse_tools dashboard.py --port 8051 >"$out/dashboard.log" 2>&1 & d=$!
ros2 launch warehouse_tools view.launch.py >"$out/rviz.log" 2>&1 & v=$!
sleep 6
post() { curl -s -m 5 -X POST -H 'content-type: application/json' -d "$1" $url/api/missions; echo; }
{ post '{"job_id":"a1","pickup":"W2","dropoff":"E1"}'; post '{"job_id":"a1","pickup":"W2","dropoff":"E1"}'
  post '{"job_id":"a1","pickup":"W1","dropoff":"E1"}'; post '{"job_id":"b1","pickup":"E2","dropoff":"W1"}'
  post '{"job_id":"c1","pickup":"W1","dropoff":"nowhere"}'; } | tee "$out/dashboard.out"
sleep 15
ffmpeg -loglevel error -y -f x11grab -video_size 1280x860 -i :97 -frames:v 1 "$out/rviz.png"
kill $v; sleep 3
timeout 40 gz sim -g --gui-config "$(dirname "$0")/gazebo_view.config" >"$out/gzgui.log" 2>&1 & g=$!
for k in 1 2 3 4 5 6; do  # several moments, so that one shows the aisle in use
  sleep 5; ffmpeg -loglevel error -y -f x11grab -video_size 1100x760 -i :97 -frames:v 1 "$out/gazebo_$k.png"
done
curl -s -m 5 $url/api/status | tee -a "$out/dashboard.out"; echo
for _ in $(seq 60); do
  curl -s -m 5 "$url/api/events" >"$out/events.json"
  [ "$(grep -o '"type":"completed"' "$out/events.json" | wc -l)" -ge 2 ] && break; sleep 1
done
grep -o '"type":"completed"[^}]*' "$out/events.json"
wait $g; kill $d $x
sleep 1
[ "$(grep -o '"type":"completed"' "$out/events.json" | wc -l)" -ge 2 ]
