#!/bin/bash
# 남은 ROS 프로세스 정리 (스크립트 파일로 실행해야 pkill 이 자기 셸을 죽이지 않음)
for pat in "system.launch.py" "realsense2_camera_node" "omx_cola_grasp/lib/omx_cola_grasp" "moveit_ros_move_group/move_group" "rviz2/rviz2" "tf2_ros/static_transform_publisher" "robot_state_publisher" "controller_manager/ros2_control_node" "controller_manager/spawner"; do
  pkill -INT -f "$pat"
done
sleep 5
for pat in "realsense2_camera_node" "omx_cola_grasp/lib/omx_cola_grasp" "moveit_ros_move_group/move_group" "rviz2/rviz2" "tf2_ros/static_transform_publisher" "robot_state_publisher" "controller_manager/"; do
  pkill -TERM -f "$pat"
done
sleep 1
pgrep -af "realsense2_camera_node|omx_cola_grasp/lib|move_group|rviz2/rviz2|static_transform_publisher|robot_state_publisher|controller_manager" | grep -v stop_all || echo "all clean"
