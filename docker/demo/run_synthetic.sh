#!/usr/bin/env bash
# Offline check of the mapping server and of the CFAR module with synthetic data. It does not run the fusion or YOLO.
set -euo pipefail
work=$(mktemp -d)
roscore > "$work/core.log" 2>&1 & core=$!
trap 'kill -INT $core 2>/dev/null || true' EXIT
for _ in $(seq 60); do rostopic list > /dev/null 2>&1 && break; sleep 1; done
for mode in gpc gp; do
  rosparam load "$(rospack find gpcoctomap)/config/gpcoctomap_tank_disks.yaml" /gpcoctomap_server
  rosrun gpcoctomap gpcoctomap_server > "$work/$mode.log" 2>&1 & server=$!
  timeout 120 python3 "$DEMO/synthetic.py" run "$mode" "$work"
  kill -INT $server; wait $server || true
done
python3 "$DEMO/synthetic.py" check "$work"
