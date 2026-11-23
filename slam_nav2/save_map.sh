#!/usr/bin/env bash
# 지도 저장: ./save_map.sh [이름, 기본 map] → maps/<이름>.yaml/.pgm
source "$(dirname "$0")/env.sh"
D="$(cd "$(dirname "$0")" && pwd)"
NAME="${1:-map}"
ros2 run nav2_map_server map_saver_cli -f "$D/maps/$NAME" \
  --ros-args -p map_subscribe_transient_local:=true -p save_map_timeout:=10.0
