# 모든 터미널에서 먼저: source ~/slam_nav2/env.sh
# 로봇·라이다가 바뀌면 아래 값만 고치면 된다.
source /opt/ros/humble/setup.bash
[ -f ~/turtlebot3_ws/install/setup.bash ] && source ~/turtlebot3_ws/install/setup.bash
export ROS_DOMAIN_ID=30
export TURTLEBOT3_MODEL=waffle_pi
export LDS_MODEL=LDS-03
export SLAM_NAV2=~/slam_nav2
