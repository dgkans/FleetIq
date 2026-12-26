#!/usr/bin/env bash
# usage: run_scenario.sh SCENARIO.yaml guarded|baseline OUTDIR [SPEED]   One isolated, bounded run.
root=$(cd "$(dirname "$0")/.." && pwd); sc=$(readlink -f "${1:?}"); mode=${2:?}; out=${3:?}; speed=${4:-2.0}
name="$(basename "$sc" .yaml)-$mode"; mkdir -p "$out"
[ -e "$out/$name.json" ] && { echo "refusing to overwrite $out/$name.json" >&2; exit 2; }
"$root/tests/smoke/with_launch.sh" "$out/$name.log" \
  "warehouse_bringup fleet.launch.py scenario:=$sc mode:=$mode truth:=true speed:=$speed" \
  python3 "$root/tests/smoke/observe.py" "$sc" "$mode" "$out/$name.json" >"$out/$name.out" 2>&1
rc=$?; echo "$name exit $rc"; exit $rc
