#!/usr/bin/env bash
# Nav2가 "Failed to make progress"만 반복하고 로봇이 안 움직일 때
source "$(dirname "$0")/env.sh"
ros2 service call /motor_power std_srvs/srv/SetBool "{data: true}"
