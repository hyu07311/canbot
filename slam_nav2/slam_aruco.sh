#!/usr/bin/env bash
# SLAM 자율 탐색 맵핑: scan_fix + slam_toolbox + Nav2(맵핑용) + marker_mapper + aruco_explore. 반드시 '출발점'에서 실행 (켤 때 위치 = START)
#   [w] 탐색 시작  [s] 일시정지  [q] 끝내고 저장
#   아직 안 그린 곳(frontier)을 Nav2 로 찾아가고, 더 갈 곳이 없으면 맵핑 완료 → 지도·마커·웨이포인트 저장.
#   ArUco 마커 = 맵의 끝 표시: 보이면 그 앞까지 정렬해 다가가 위치를 기록하고, 그 뒤쪽은 탐색하지 않는다.
# 라파에서 start_camera.sh → start_aruco.sh 가 떠 있어야 한다. 직접 운전하려면: MANUAL=1 ./slam_aruco.sh (탐색 없이 기록만)
source "$(dirname "$0")/env.sh"
D="$(cd "$(dirname "$0")" && pwd)"
set -m   # 백그라운드 작업을 별도 그룹으로 → 종료 시 그룹 전체에 Ctrl+C 전달
ARUCO_DIR="${ARUCO_DIR:-$HOME/turtlebot/aruco/turtlebot3_aruco}"
NAME="${1:-map}"
"$D/slam.sh" &
SLAM=$!
sleep 3
if [ -n "$MANUAL" ]; then
  trap 'kill -INT -- -$SLAM 2>/dev/null; wait $SLAM 2>/dev/null' EXIT
  python3 "$ARUCO_DIR/marker_mapper.py" --ros-args -p map_name:="$NAME"
  exit
fi
"$D/nav2_slam.sh" > /tmp/nav2_slam.log 2>&1 &
NAV=$!
python3 "$ARUCO_DIR/marker_mapper.py" --ros-args -p map_name:="$NAME" &
MAPPER=$!
trap 'kill -INT -- -$MAPPER 2>/dev/null; wait $MAPPER 2>/dev/null; kill -INT -- -$NAV 2>/dev/null; wait $NAV 2>/dev/null; kill -INT -- -$SLAM 2>/dev/null; wait $SLAM 2>/dev/null' EXIT
sleep 8
cd "$ARUCO_DIR" && python3 aruco_explore.py --ros-args -p map_name:="$NAME"
