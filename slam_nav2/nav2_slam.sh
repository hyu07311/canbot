#!/usr/bin/env bash
# 맵핑 중 Nav2 (SLAM 과 함께): 지도는 slam_toolbox 가 실시간으로 주고, AMCL · map_server 없이 주행만.
# aruco_explore 가 frontier(아직 안 그린 곳)를 목표로 보낸다. Ctrl+C로 종료.
source "$(dirname "$0")/env.sh"
D="$(cd "$(dirname "$0")" && pwd)"
ros2 launch nav2_bringup navigation_launch.py use_sim_time:=False autostart:=True \
  params_file:="$D/config/nav2_explore_params.yaml"
