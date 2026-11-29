#!/usr/bin/env bash
# Nav2 미션: START → TRASH → (후진으로 빠지기) → BIN → 끝.  (팔 · 카메라 없이 주행만)
#   ~/slam_nav2/nav_mission.sh [지도 yaml, 기본 maps/map.yaml]
# 로봇을 START 자리 · 방향에 두고 실행. 켜기 전에 배터리 ON → OpenCR RESET.
# 속도 설정: config/nav2_mission_params.yaml,  순서 · 후진 거리: scripts/nav_mission.py 위쪽 값
# 끝: Ctrl+C (이동 취소 · 정지 → 전부 정상 종료)
source "$(dirname "$0")/common_run.sh" mission
MAP="$D/maps/map.yaml"
if [ $# -gt 0 ] && [[ "$1" != -* ]]; then MAP="$1"; shift; fi   # 나머지 인자(--no-initpose)는 nav_mission.py 로
MAP="$(realpath "$MAP")"
[ -f "$MAP" ] || { echo "지도 없음: $MAP (먼저 map_drive.sh)"; exit 1; }
[ -f "$D/waypoints.yaml" ] || { echo "웨이포인트 없음: $D/waypoints.yaml (drive.py 에서 h/t/b)"; exit 1; }
for w in START TRASH BIN; do grep -q "name: $w" "$D/waypoints.yaml" || { echo "waypoints.yaml 에 $w 가 없음"; exit 1; }; done
trap stop_all EXIT INT TERM
echo "== Nav2 미션 준비 (로그 $LOG) =="
echo "1/5 bringup (바퀴 · 팔)"; start bringup ros2 launch turtlebot3_manipulation_bringup base.launch.py
wait_topic /odom 40 bringup || exit 1
echo "2/5 라이다";              start lidar "$D/lidar.sh"
wait_topic /scan 30 lidar || exit 1
echo "3/5 Nav2 (지도 $MAP)";    export NAV2_PARAMS="$D/config/nav2_mission_params.yaml"; start nav2 "$D/nav2.sh" "$MAP"
echo "4/5 웨이포인트 표시 · RViz"
start waypoints python3 "$D/scripts/waypoint_nav.py" markers
start_rviz "$D/rviz/nav_waypoints.rviz"
echo "5/5 위치 추정(AMCL) 준비 확인"
timeout 60 bash -c 'until ros2 lifecycle get /amcl 2>/dev/null | grep -q "^active"; do sleep 1; done' \
  || { echo "  ✗ AMCL 이 60초 안에 안 켜짐 → $LOG/nav2.log"; exit 1; }
echo
python3 "$D/scripts/waypoint_nav.py" list
echo
read -r -p "준비 완료. 로봇을 START 자리 · 방향에 두고 Enter → 위치 설정 후 바로 출발 (중단: Ctrl+C) " _
python3 "$D/scripts/nav_mission.py" "$@"
read -r -p "끝. Enter 를 누르면 전부 종료합니다 " _
