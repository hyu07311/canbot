#!/usr/bin/env bash
# 맵핑 + ArUco 마커 기록: scan_fix + slam_toolbox + marker_mapper. 반드시 '출발점'에서 실행 (켤 때 위치 = START)
# 라파에서 start_camera.sh → start_aruco.sh 가 떠 있어야 마커가 기록된다. Ctrl+C로 모두 종료 (마커·웨이포인트 자동 저장).
source "$(dirname "$0")/env.sh"
D="$(cd "$(dirname "$0")" && pwd)"
set -m   # 백그라운드 작업을 별도 그룹으로 → 종료 시 그룹 전체에 Ctrl+C 전달
ARUCO_DIR="${ARUCO_DIR:-$HOME/turtlebot/aruco/turtlebot3_aruco}"
NAME="${1:-map}"
"$D/slam.sh" &
SLAM=$!
trap 'kill -INT -- -$SLAM 2>/dev/null; wait $SLAM 2>/dev/null' EXIT
sleep 3
python3 "$ARUCO_DIR/marker_mapper.py" --ros-args -p map_name:="$NAME"
