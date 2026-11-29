#!/usr/bin/env bash
# 카메라 · YOLO · 라이다 점검: D435i 컬러 + YOLO 박스, 뎁스 화면, 라이다 정면 거리를 한 창에 표시
#   ~/slam_nav2/camera_check.sh          모터 없이 (배터리 충전 중에도 가능). 팔이 접혀 있으면 카메라가 엉뚱한 곳을 봄
#   ~/slam_nav2/camera_check.sh look     팔을 관측 자세(home, 시연에서 캔을 찾는 자세)로 옮긴 뒤 점검
#                                        (배터리 ON → OpenCR RESET 필요, 끝나면 팔을 접고 토크 OFF)
# 끝: 창에서 q 또는 Ctrl+C
source "$(dirname "$0")/common_run.sh" camcheck
trap stop_all EXIT INT TERM
echo "== 카메라 점검 (로그 $LOG) =="
if [ "$1" = "look" ]; then
  echo "0/3 bringup + 팔 관측 자세 (팔이 움직임: 주변 비우기)"
  start bringup ros2 launch turtlebot3_manipulation_bringup base.launch.py
  wait_topic /joint_states 40 bringup || exit 1
  sleep 3
  ros2 run omx_cola_grasp arm_pose home --time 6 2>&1 | tail -1
fi
echo "1/3 D435i 카메라 (컬러 640x480, 뎁스 480x270 → 컬러에 정렬)"
start camera ros2 launch realsense2_camera rs_launch.py camera_name:=d435i align_depth.enable:=true \
  rgb_camera.color_profile:=640x480x30 depth_module.depth_profile:=480x270x30
echo "2/3 라이다";  start lidar "$D/lidar.sh"
wait_topic /camera/d435i/color/image_raw 30 camera || exit 1
wait_topic /scan 30 lidar || exit 1
echo "3/3 점검 화면 (YOLO 모델 불러오는 데 10초쯤 걸림)"
[ -n "$DISPLAY" ] || export DISPLAY=:1
YOLO_OFFLINE=1 python3 "$D/scripts/camera_check.py"
if [ "$1" = "look" ]; then
  echo "팔을 접고 토크 OFF"; ros2 run omx_cola_grasp arm_off 2>&1 | tail -1
fi
