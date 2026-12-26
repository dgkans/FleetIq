#!/usr/bin/env bash
# usage: record_bag.sh OUTDIR SECONDS TOPIC...  Short, topic-filtered recording.
out=${1:?}; secs=${2:?}; shift 2
[ -e "$out" ] && { echo "refusing to overwrite $out" >&2; exit 2; }
sleep 6
timeout -s INT "$secs" ros2 bag record -s mcap -o "$out" --topics "$@" >/dev/null 2>&1
ros2 bag info "$out" | grep -E "Duration|Bag size|Messages|Topic:"
