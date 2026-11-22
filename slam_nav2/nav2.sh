#!/usr/bin/env bash
# 자율주행: ./nav2.sh [지도 yaml, 기본 maps/map.yaml]  (SLAM은 꺼둘 것)
source "$(dirname "$0")/env.sh"
D="$(cd "$(dirname "$0")" && pwd)"
MAP="${1:-$D/maps/map.yaml}"
[ -f "$MAP" ] || { echo "지도 없음: $MAP  (먼저 ./save_map.sh)"; exit 1; }
ros2 launch nav2_bringup bringup_launch.py map:="$MAP" use_sim_time:=False \
  params_file:="$D/config/nav2_params.yaml"
