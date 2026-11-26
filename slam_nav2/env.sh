# 모든 터미널에서 먼저: source ~/slam_nav2/env.sh
# 로봇·라이다가 바뀌면 아래 값만 고치면 된다.
source /opt/ros/humble/setup.bash
[ -f ~/turtlebot3_ws/install/setup.bash ] && source ~/turtlebot3_ws/install/setup.bash
export ROS_DOMAIN_ID=30
export TURTLEBOT3_MODEL=waffle_pi
export LDS_MODEL=LDS-03
export SLAM_NAV2=~/slam_nav2
# Cyclone DDS (라파 <-> 오린 유선). .bashrc 를 거치지 않는 systemd 실행(headless_map)에서도 필요
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
# 라파 유선(enP8p1s0)에 IPv4 가 없으면(케이블 빠짐) DDS 가 아예 안 떠서 모든 ROS 노드가 죽는다
# → 그때는 이 컴퓨터 안에서만 통신하는 설정으로 대신 (라파 토픽은 안 보임)
export ROS_LINK_IFACE=enP8p1s0
if ip -4 -o addr show dev "$ROS_LINK_IFACE" 2>/dev/null | grep -q inet; then
  export ROS_LINK_MODE=wired
  export CYCLONEDDS_URI=file://$HOME/.ros/cyclonedds.xml
else
  export ROS_LINK_MODE=local
  export CYCLONEDDS_URI=file://$HOME/slam_nav2/config/cyclonedds_local.xml
  [ -t 2 ] && echo "[env.sh] 라파 유선($ROS_LINK_IFACE) 없음 → DDS 로컬 전용(lo). 케이블 꽂은 뒤 새 터미널을 여세요." >&2
fi
