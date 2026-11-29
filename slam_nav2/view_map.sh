#!/usr/bin/env bash
# 저장한 지도 + 웨이포인트를 RViz 로 보기 (로봇 · 라이다 없이, bringup 필요 없음)
#   ~/slam_nav2/view_map.sh                 → maps/map.yaml
#   ~/slam_nav2/view_map.sh maps/office.yaml
# waypoints.yaml 을 고치면 1초 안에 RViz 에 반영된다. 끝: 이 터미널에서 Ctrl+C (또는 RViz 창 닫기)
# map_drive.sh · nav_drive.sh · demo.sh 와 동시에 켜지 말 것 (/map 이 겹침)
source "$(dirname "$0")/common_run.sh" view
MAP="$(realpath "${1:-$D/maps/map.yaml}")"
[ -f "$MAP" ] || { echo "지도 파일이 없음: $MAP"; exit 1; }
trap stop_all EXIT INT TERM
echo "== 지도 보기: $MAP (로그 $LOG) =="
start map_server ros2 run nav2_map_server map_server --ros-args -p yaml_filename:="$MAP"
start lifecycle  ros2 run nav2_lifecycle_manager lifecycle_manager --ros-args \
  -r __node:=lifecycle_manager_view -p node_names:="['map_server']" -p autostart:=true
wait_topic /map 20 map_server || exit 1
start waypoints python3 "$D/scripts/waypoint_nav.py" markers
python3 "$D/scripts/waypoint_nav.py" list 2>/dev/null || cat "$D/waypoints.yaml"
if [ -z "$DISPLAY" ]; then
  echo "  (화면 없음 → RViz 를 띄울 수 없음. Orin 모니터의 데스크톱 터미널에서 실행하세요)"; exit 1
fi
echo "RViz 실행 중 (창을 닫거나 Ctrl+C 로 끝)"
rviz2 -d "$D/rviz/view_map.rviz" > "$LOG/rviz.log" 2>&1
