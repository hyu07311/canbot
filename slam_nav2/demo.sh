#!/usr/bin/env bash
# 시연: 저장한 지도 + 웨이포인트(START/TRASH/BIN)로 쓰레기 줍기 → 쓰레기통에 버리기 → 출발점 복귀.
#   ~/slam_nav2/demo.sh                 # 다 켜고 Enter 를 누르면 시나리오 시작
#   ~/slam_nav2/demo.sh go_bin align drop stow     # 원하는 단계만 (mission_node.py --list)
# 로봇은 START 웨이포인트 자리 · 방향에 두고 실행. 켜기 전에 배터리 ON → OpenCR RESET.
# 끝내기: Ctrl+C (이동 취소 · 정지 · 팔 접기 → 전부 정상 종료, 마지막에 팔을 접고 토크 OFF)
source "$(dirname "$0")/common_run.sh" demo
MISSION_DIR="${MISSION_DIR:-$HOME/turtlebot/aruco/turtlebot3_mission}"
MAP="${MAP:-$D/maps/map.yaml}"
[ -f "$MAP" ] || { echo "지도 없음: $MAP (먼저 map_drive.sh)"; exit 1; }
[ -f "$D/waypoints.yaml" ] || { echo "웨이포인트 없음: $D/waypoints.yaml (drive.py 에서 h/t/b)"; exit 1; }
for w in START TRASH BIN; do grep -q "name: $w" "$D/waypoints.yaml" || { echo "waypoints.yaml 에 $w 가 없음"; exit 1; }; done
wait_srv() {     # wait_srv <서비스|액션> <초>
  local t0=$SECONDS
  until ros2 service list 2>/dev/null | grep -q "^$1"; do
    [ $((SECONDS - t0)) -gt "$2" ] && { echo "  ✗ $1 이 ${2}초 안에 안 뜸 (로그 $LOG)"; return 1; }; sleep 1
  done
}
trap stop_all EXIT INT TERM
echo "== 시연 준비 (로그 $LOG) =="
echo "1/6 bringup · MoveIt · D435i · YOLO · grasp_node (system.launch mission:=true)"
start bringup ros2 launch omx_cola_grasp system.launch.py mission:=true rviz:=false   # 로그 이름 bringup = 끌 때 팔 접기 대기
wait_topic /odom 40 bringup || exit 1
echo "2/6 라이다";           start lidar "$D/lidar.sh"
wait_topic /scan 30 lidar || exit 1
echo "3/6 Nav2 (지도 $MAP)"; start nav2 "$D/nav2.sh" "$MAP"
echo "4/6 팔 서비스 · 쓰레기통 정렬"
start arm_server python3 "$MISSION_DIR/arm_server.py"
start bin_aligner python3 "$MISSION_DIR/bin_lidar_aligner.py"
echo "5/6 RViz";             start_rviz "$D/rviz/nav_waypoints.rviz"
echo "6/6 준비 확인"
# Nav2 주행 부분(경로 계획 · 제어)은 초기 위치가 들어와야 켜진다 → 여기서는 AMCL 까지만 확인하고,
# 초기 위치는 mission_node 의 init 단계가 START 로 넣은 뒤 Nav2 가 켜질 때까지 기다린다.
timeout 90 bash -c 'until ros2 lifecycle get /amcl 2>/dev/null | grep -q "^active"; do sleep 1; done' \
  || { echo "  ✗ AMCL 이 90초 안에 안 켜짐 → $LOG/nav2.log"; exit 1; }
wait_srv /arm/look 60 && wait_srv /bin_aligner/align 20 || exit 1
timeout 60 bash -c 'until ros2 action list 2>/dev/null | grep -q "^/move_action"; do sleep 1; done' || { echo "  ✗ MoveIt(move_group) 안 뜸"; exit 1; }
echo
read -r -p "준비 완료. 로봇이 START 자리에 있으면 Enter → 시나리오 시작 (중단: Ctrl+C) " _
python3 "$MISSION_DIR/mission_node.py" "$@" 2>&1 | tee -i "$LOG/mission.log"   # 진행 기록을 로그로도 남김 (-i: Ctrl+C 때 tee 가 먼저 죽지 않게 → 안전 정지 출력 유지)
read -r -p "끝. Enter 를 누르면 전부 종료합니다 (팔을 접고 토크 OFF) " _
