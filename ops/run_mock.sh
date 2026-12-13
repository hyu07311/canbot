#!/usr/bin/env bash
# 로봇 없이 운영 콘솔 + (선택) AI 에이전트를 한 번에 띄운다.
#   ops/run_mock.sh            # rosbridge + mock 미션 서버 + 웹 서버 (http://localhost:8000)
#   ops/run_mock.sh agent      # + AI 에이전트 (승인 모드 moves)
set -e
cd "$(dirname "$0")"
source /opt/ros/humble/setup.bash

pids=()
cleanup() { kill "${pids[@]}" 2>/dev/null || true; }
trap cleanup EXIT INT TERM

ros2 launch rosbridge_server rosbridge_websocket_launch.xml & pids+=($!)
python3 mock_mission_server.py --ros-args -p speed:=2.0 & pids+=($!)
[ "$1" = "agent" ] && { python3 agent_node.py & pids+=($!); }
python3 -m http.server 8000 --directory web & pids+=($!)
echo "운영 콘솔: http://localhost:8000"
wait
