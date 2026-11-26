#!/usr/bin/env bash
# 저장한 지도 위에서 웨이포인트 찍기 · 확인: bringup + LDS-03 + Nav2(AMCL) + RViz + 키보드 운전.
#   ~/slam_nav2/nav_drive.sh [지도 yaml, 기본 maps/map.yaml]
# RViz 의 '2D Pose Estimate' 로 처음 위치를 잡아 준 뒤 운전 → h/t/b 로 START/TRASH/BIN 기록.
source "$(dirname "$0")/common_run.sh" nav
MAP="${1:-$D/maps/map.yaml}"
[ -f "$MAP" ] || { echo "지도 없음: $MAP (먼저 map_drive.sh 로 맵핑)"; exit 1; }
trap stop_all EXIT INT TERM
echo "== 지도 위 운전 (로그 $LOG) =="
echo "1/4 bringup";  start bringup ros2 launch turtlebot3_manipulation_bringup base.launch.py
wait_topic /odom 40 bringup || exit 1
echo "2/4 라이다";   start lidar "$D/lidar.sh"
wait_topic /scan 30 lidar || exit 1
echo "3/4 Nav2";     start nav2 "$D/nav2.sh" "$MAP"
echo "4/4 RViz";     start_rviz "$D/rviz/nav_waypoints.rviz"
sleep 8
echo "RViz '2D Pose Estimate' 로 지금 위치 · 방향을 지도에 찍어 주세요 (START 를 이미 기록했다면 그 자리에서 시작)."
python3 "$D/scripts/drive.py"
