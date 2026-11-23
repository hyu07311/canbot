#!/usr/bin/env bash
# 맵핑 끝: 지도 + 마커 지도 좌표 + 웨이포인트를 한 번에 저장. ./save_all.sh [이름, 기본 map]
#   → maps/<이름>.yaml/.pgm, maps/<이름>_markers.yaml, waypoints.yaml (기존 파일은 .bak 로 백업)
source "$(dirname "$0")/env.sh"
D="$(cd "$(dirname "$0")" && pwd)"
NAME="${1:-map}"
"$D/save_map.sh" "$NAME" || { echo "지도 저장 실패"; exit 1; }
ros2 param set /marker_mapper map_name "$NAME" >/dev/null
ros2 service call /marker_mapper/save std_srvs/srv/Trigger | grep -o "message=.*"
echo "--- $D/waypoints.yaml"; cat "$D/waypoints.yaml"
