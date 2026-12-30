#!/usr/bin/env bash
# run_real.sh <tank_disks|marina> <bag name> <gpc|gp> : authors' launch file + bag, headless, saves raw outputs in $OUT/<name>.
# gp = ablation "GP SS RGB": the three confidences are 100, so every point has noise 1/100 = 0.01.
set -euo pipefail
env_name=$1; bag=/data/bags/$2; mode=$3; name=${4:-${env_name}_$mode}; rate=${RATE:-0.2}
dir=$OUT/$name; mkdir -p "$dir"
echo "[demo] $name start, load $(cut -d' ' -f1-3 /proc/loadavg)"
roslaunch "$DEMO/real.launch" environment:="$env_name" uniform:="$([ "$mode" = gp ] && echo true || echo false)" \
  > "$dir/launch.log" 2>&1 &
launch=$!
trap 'kill -INT $launch 2>/dev/null || true; wait $launch 2>/dev/null || true' EXIT
for _ in $(seq 120); do
  rostopic info /odom 2>/dev/null | grep -q stereo_merge_node && break
  sleep 1
done
rostopic info /odom | grep -q stereo_merge_node || { tail -30 "$dir/launch.log"; exit 1; }
python3 "$DEMO/recorder.py" "$dir" > "$dir/recorder.log" 2>&1 &
recorder=$!
sleep 4
for p in conf_ss conf_s conf_e; do echo "$p $(rosparam get "/stereo_merge_node/$p")"; done | tee "$dir/conf.txt"
rosbag play --clock -r "$rate" -q "$bag" > "$dir/play.log" 2>&1
sleep 20
rosnode list > "$dir/nodes_at_end.txt"
kill -INT $recorder; wait $recorder || true
kill -INT $launch; wait $launch || true
trap - EXIT
mv /home/ivana-rfal/gpcoctomap.pcd "$dir/" || echo "[demo] no PCD written"
echo "[demo] $name end, load $(cut -d' ' -f1-3 /proc/loadavg)"
python3 "$DEMO/count_keyframes.py" "$bag" "$dir"
