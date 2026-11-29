#!/usr/bin/env bash
# 시연 시뮬레이션 (하드웨어 없이): demo.sh 와 같은 구성을 가짜 하드웨어 · 가상 라이다 · 가짜 캔 검출로 실행.
#   ~/slam_nav2/sim/sim_demo.sh                 # 다 켜고 Enter → mission_node 전체 시나리오
#   ~/slam_nav2/sim/sim_demo.sh go_bin align    # 원하는 단계만
#   AUTO=1 ~/slam_nav2/sim/sim_demo.sh          # Enter 기다리지 않고 바로 시작 (자동 점검용)
# 실제 OpenCR · 라이다 · 카메라는 쓰지 않는다 (로봇이 연결돼 있어도 안 움직임).
# 실제 코드 그대로: Nav2(nav2.sh) · MoveIt · grasp_node · arm_server · bin_lidar_aligner · mission_node
source "$(dirname "$0")/../common_run.sh" sim
SIM="$D/sim"
MISSION_DIR="${MISSION_DIR:-$HOME/turtlebot/aruco/turtlebot3_mission}"
MAP="${MAP:-$D/maps/map.yaml}"
wait_srv() {
  local t0=$SECONDS
  until ros2 service list 2>/dev/null | grep -q "^$1"; do
    [ $((SECONDS - t0)) -gt "$2" ] && { echo "  ✗ $1 이 ${2}초 안에 안 뜸 (로그 $LOG)"; return 1; }; sleep 1
  done
}
trap stop_all EXIT INT TERM
echo "== 시뮬레이션 준비 (로그 $LOG) =="
echo "1/7 가짜 하드웨어 bringup (팔 · 그리퍼 · 바퀴)"
start bringup ros2 launch turtlebot3_manipulation_bringup base.launch.py use_fake_hardware:=true
wait_topic /odom 40 bringup || exit 1
echo "2/7 가상 세계 (지도 기반 라이다 · 캔 검출)"; start world python3 "$SIM/sim_world.py" --map "$MAP"
wait_topic /scan 20 world || exit 1
echo "3/7 Nav2 (지도 $MAP, 설정 ${NAV2_PARAMS:-config/nav2_params.yaml})"; start nav2 "$D/nav2.sh" "$MAP"
echo "4/7 MoveIt + grasp_node (execute, 손목 카메라 TF)"
start moveit ros2 launch turtlebot3_manipulation_moveit_config move_group.launch.py use_sim:=false
start grasp ros2 launch omx_cola_grasp grasp.launch.py execute:=true detector:=false camera_tf:=true \
  detect_topic:=/cola/target_point grasp_target_topic:=/grasp/target
echo "5/7 팔 서비스 · 쓰레기통 정렬"
# 가짜 그리퍼는 명령값(-0.019)까지 그대로 가서 '빈손'으로 판정되므로 시뮬레이션에서만 빈손 판정을 끔
start arm_server python3 "$MISSION_DIR/arm_server.py" --ros-args -p gripper_empty_below:=-1.0
start bin_aligner python3 "$MISSION_DIR/bin_lidar_aligner.py"
echo "6/7 RViz";             start_rviz "$D/rviz/nav_waypoints.rviz"
echo "7/7 준비 확인"
# demo.sh 와 같음: AMCL 까지만 확인 (Nav2 주행 부분은 mission_node 가 초기 위치를 넣은 뒤 켜짐)
timeout 90 bash -c 'until ros2 lifecycle get /amcl 2>/dev/null | grep -q "^active"; do sleep 1; done' \
  || { echo "  ✗ AMCL 이 90초 안에 안 켜짐 → $LOG/nav2.log"; exit 1; }
wait_srv /arm/look 60 && wait_srv /bin_aligner/align 20 || exit 1
timeout 90 bash -c 'until ros2 action list 2>/dev/null | grep -q "^/move_action"; do sleep 1; done' || { echo "  ✗ MoveIt 안 뜸"; exit 1; }
echo
[ -n "$AUTO" ] || read -r -p "준비 완료. Enter → 시나리오 시작 (중단: Ctrl+C) " _
python3 "$MISSION_DIR/mission_node.py" "$@" 2>&1 | tee "$LOG/mission.log"
[ -n "$AUTO" ] || read -r -p "끝. Enter 를 누르면 전부 종료합니다 " _
