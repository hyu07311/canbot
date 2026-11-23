#!/usr/bin/env bash
# 자율주행 + ArUco 위치 보정: Nav2 + aruco_localizer. ./nav2_aruco.sh [지도 yaml, 기본 maps/map.yaml]
# 마커 파일은 지도 이름에서 자동: maps/map.yaml → maps/map_markers.yaml. Ctrl+C로 모두 종료.
source "$(dirname "$0")/env.sh"
D="$(cd "$(dirname "$0")" && pwd)"
set -m   # 백그라운드 작업을 별도 그룹으로 → 종료 시 그룹 전체에 Ctrl+C 전달
ARUCO_DIR="${ARUCO_DIR:-$HOME/turtlebot/aruco/turtlebot3_aruco}"
MAP="${1:-$D/maps/map.yaml}"
MARKERS="${MAP%.yaml}_markers.yaml"
[ -f "$MAP" ] || { echo "지도 없음: $MAP  (먼저 ./slam_aruco.sh → ./save_all.sh)"; exit 1; }
"$D/nav2.sh" "$MAP" &
NAV=$!
trap 'kill -INT -- -$NAV 2>/dev/null; wait $NAV 2>/dev/null' EXIT
if [ -f "$MARKERS" ]; then
  sleep 5
  python3 "$ARUCO_DIR/aruco_localizer.py" --ros-args -p markers_file:="$MARKERS"
else
  echo "마커 파일 없음: $MARKERS → ArUco 위치 보정 없이 Nav2 만 실행"; wait $NAV
fi
