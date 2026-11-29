#!/usr/bin/env bash
# 맵핑 (라이다만): bringup + LDS-03 + SLAM + RViz(지도 실시간) 를 켜고 이 터미널에서 키보드로 운전.
#   ~/slam_nav2/map_drive.sh
# 라이다까지 켜지면 0 을 눌러야 SLAM 시작 (로봇을 시작 위치에 세워 두고).
# 운전 중 h/t/b 로 웨이포인트(START/TRASH/BIN) 기록, m 으로 지도 저장, q 로 끝 (끝낼 때도 저장할지 물어봄).
# 켜기 전에: 배터리 ON → OpenCR RESET. 켜지면 OpenCR 이 팔을 대기 자세로 들어 올린다 (주변 비우기).
source "$(dirname "$0")/common_run.sh" map
trap stop_all EXIT INT TERM
echo "== 맵핑 시작 (로그 $LOG) =="
echo "1/4 bringup (바퀴 · 팔)"; start bringup ros2 launch turtlebot3_manipulation_bringup base.launch.py
wait_topic /odom 40 bringup || exit 1
echo "2/4 라이다 LDS-03";      start lidar "$D/lidar.sh"
wait_topic /scan 30 lidar || exit 1
# SLAM 은 켜지는 순간의 로봇 위치를 지도 원점으로 잡고, 켜지는 동안 로봇이 움직이면 지도가 틀어진다.
# → 로봇을 시작 위치에 세워 둔 뒤 0 을 눌러야 SLAM 을 켠다.
echo
echo "  ▶ 로봇을 시작 위치에 세우고 멈춘 상태에서 [0] 을 누르면 SLAM 시작 ([q] = 종료)"
while true; do
  read -r -s -n1 k
  [ "$k" = 0 ] && break
  [ "$k" = q ] && exit 0
done
echo "3/4 SLAM";               start slam "$D/slam.sh"
wait_topic /map 40 slam || exit 1
echo "4/4 RViz";               start_rviz "$D/rviz/slam.rviz"
echo
python3 "$D/scripts/drive.py"
read -r -p "지도를 maps/map.yaml 로 저장할까요? (이전 지도는 .bak) [y/N] " a
if [[ "$a" =~ ^[yY] ]]; then
  for f in map.yaml map.pgm; do [ -f "$D/maps/$f" ] && cp "$D/maps/$f" "$D/maps/$f.bak"; done
  "$D/save_map.sh" map && echo "저장 완료: $D/maps/map.yaml"
fi
