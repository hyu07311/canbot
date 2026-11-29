#!/usr/bin/env bash
# 자율주행: ./nav2.sh [지도 yaml, 기본 maps/map.yaml]  (SLAM은 꺼둘 것)
# 설정 파일은 NAV2_PARAMS 로 바꿀 수 있음 (기본 config/nav2_params.yaml, nav_mission.sh 는 nav2_mission_params.yaml)
source "$(dirname "$0")/env.sh"
D="$(cd "$(dirname "$0")" && pwd)"
MAP="${1:-$D/maps/map.yaml}"
[ -f "$MAP" ] || { echo "지도 없음: $MAP  (먼저 ./save_map.sh)"; exit 1; }
ros2 launch nav2_bringup bringup_launch.py map:="$MAP" use_sim_time:=False \
  params_file:="${NAV2_PARAMS:-$D/config/nav2_params.yaml}"
