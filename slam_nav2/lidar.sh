#!/usr/bin/env bash
# LDS-03 라이다 (Orin USB, coin_d4_driver). /scan 10 Hz. Ctrl+C로 종료.
source "$(dirname "$0")/env.sh"
D="$(cd "$(dirname "$0")" && pwd)"
ros2 launch coin_d4_driver single_lidar_node.launch.py single_lidar_node_param:="$D/config/lidar_lds03.yaml"
