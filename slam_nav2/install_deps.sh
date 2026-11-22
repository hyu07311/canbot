#!/usr/bin/env bash
# Orin(Ubuntu 22.04 / JetPack 6)에서 ROS 2 Humble이 설치된 뒤 한 번 실행
set -e
sudo apt update
sudo apt install -y \
  ros-humble-slam-toolbox \
  ros-humble-navigation2 ros-humble-nav2-bringup \
  ros-humble-turtlebot3-msgs ros-humble-turtlebot3-teleop \
  ros-humble-rviz2 python3-yaml
