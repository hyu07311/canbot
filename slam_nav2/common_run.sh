# map_drive.sh / nav_drive.sh 공용: 백그라운드 실행 · 대기 · 정리 함수 (source 해서 사용)
source "$(dirname "${BASH_SOURCE[0]}")/env.sh"
D="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
LOG="$D/logs/$(date +%Y%m%d_%H%M%S)_$1"
mkdir -p "$LOG"
PIDS=()          # 끌 때 역순으로 SIGINT
# [2026-11-27] 이전 실행이 남긴 노드가 있으면 새로 띄운 것과 충돌한다 (같은 노드 이름) → 먼저 알림
LEFT=$(pgrep -af "ros2_control_node|component_container_isolated|single_coin_d4_node|slam_toolbox|map_server" | grep -v pgrep)
if [ -n "$LEFT" ]; then
  echo "✗ 이전 실행의 ROS 노드가 아직 남아 있습니다 (창을 그냥 닫았거나 종료가 덜 됨):"
  echo "$LEFT" | cut -c1-110 | sed 's/^/    /'
  echo "  → 정리: pkill -INT -f 'ros2_control_node|component_container_isolated|single_coin_d4_node|slam_toolbox|map_server'"
  echo "    (5초 뒤에도 남으면 -INT 대신 -KILL) 후 다시 실행"
  exit 1
fi
start() {        # start <이름> <명령...>   → 로그 $LOG/<이름>.log
  local name=$1; shift
  setsid "$@" > "$LOG/$name.log" 2>&1 &
  PIDS+=("$!:$name")
}
wait_topic() {   # wait_topic <토픽> <초> <이름>
  local t0=$SECONDS
  until timeout 3 ros2 topic echo --once "$1" > /dev/null 2>&1; do
    if [ $((SECONDS - t0)) -gt "$2" ]; then echo "  ✗ $1 이 ${2}초 안에 안 나옴 → $LOG/$3.log 확인"; return 1; fi
    if grep -q "Not connected manipulator\|Failed to open port" "$LOG/bringup.log" 2>/dev/null; then
      echo "  ✗ OpenCR 연결 실패 → 배터리 켜기 · OpenCR RESET 누른 뒤 다시 실행 ($LOG/bringup.log)"; return 1; fi
  done
}
stop_all() {     # 역순으로 정상 종료. bringup 은 팔을 접은 뒤 토크를 끔
  trap - EXIT INT TERM
  echo; echo "== 종료 중 (bringup 은 팔을 접은 자세로 천천히 옮긴 뒤 토크를 끕니다, 팔 주변 비우기) =="
  for ((i=${#PIDS[@]}-1; i>=0; i--)); do
    local pid=${PIDS[i]%%:*} name=${PIDS[i]#*:}
    kill -0 "$pid" 2>/dev/null || continue
    kill -INT -- -"$pid" 2>/dev/null
    local lim=10; [ "$name" = bringup ] && lim=25
    for ((s=0; s<lim*5; s++)); do kill -0 "$pid" 2>/dev/null || break; sleep 0.2; done
    if kill -0 "$pid" 2>/dev/null; then
      kill -TERM -- -"$pid" 2>/dev/null
      for ((s=0; s<25; s++)); do kill -0 "$pid" 2>/dev/null || break; sleep 0.2; done
    fi
    kill -KILL -- -"$pid" 2>/dev/null   # [2026-11-27] 그룹에 남은 자식(nav2_container 등)까지 확실히 끔
    echo "  $name 종료"
    # [2026-11-27] bringup 이 강제 종료되면 토크가 켜진 채 남는다 → 포트가 비면 직접 끔
    [ "$name" = bringup ] && python3 "$D/scripts/torque_off.py"
  done
  echo "로그: $LOG"
}
start_rviz() {   # start_rviz <rviz 파일>
  if [ -n "$DISPLAY" ]; then start rviz rviz2 -d "$1"; else echo "  (화면 없음 → RViz 생략. 모니터가 연결된 데스크톱 터미널에서 실행하세요)"; fi
}
