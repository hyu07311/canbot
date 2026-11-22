#!/usr/bin/env bash
# 맵핑: /scan → /scan_fixed 보정 + slam_toolbox. Ctrl+C로 둘 다 종료.
source "$(dirname "$0")/env.sh"
D="$(cd "$(dirname "$0")" && pwd)"
python3 "$D/scripts/scan_fix.py" &
FIX=$!
trap 'kill $FIX 2>/dev/null' EXIT
ros2 run slam_toolbox async_slam_toolbox_node --ros-args \
  --params-file "$D/config/slam_params.yaml" -p use_sim_time:=false
