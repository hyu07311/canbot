#!/usr/bin/env python3
"""저장된 지도 위의 핀(좌표)으로 로봇을 순서대로 보낸다.

사용법: python3 ~/slam_nav2/scripts/goto_pin.py x,y[,yaw_deg] [x,y[,yaw_deg] ...]
예시:   python3 ~/slam_nav2/scripts/goto_pin.py 1.5,0.3 2.0,-1.0,90

좌표 단위는 map 프레임의 m, yaw_deg는 도착 방향(도, 생략 시 0)이다.
Ctrl+C를 누르면 진행 중인 이동을 취소한다.
"""
import math
import sys

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.signals import SignalHandlerOptions


def parse_pin(text):
    parts = [float(v) for v in text.split(',')]
    if len(parts) not in (2, 3):
        raise ValueError(text)
    return parts[0], parts[1], parts[2] if len(parts) == 3 else 0.0


def spin_until(node, future, timeout=None):
    """future 완료까지 대기한다. 짧게 끊어 돌려야 Ctrl+C가 바로 먹는다."""
    start = node.get_clock().now()
    while not future.done():
        rclpy.spin_once(node, timeout_sec=0.1)
        if timeout is not None:
            if (node.get_clock().now() - start).nanoseconds > timeout * 1e9:
                return False
    return True


class PinNavigator(Node):
    def __init__(self):
        super().__init__('goto_pin')
        self.client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.localized = False
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(
            PoseWithCovarianceStamped, 'amcl_pose', self.on_pose, qos)

    def on_pose(self, _msg):
        self.localized = True

    def wait_ready(self, timeout=5.0):
        """Nav2가 떠 있고 AMCL이 위치를 잡았는지 확인한다."""
        if not self.client.wait_for_server(timeout_sec=timeout):
            print('Nav2를 찾지 못했습니다. navigation2.launch.py가 실행 중인지 확인하세요.')
            return False
        start = self.get_clock().now()
        while not self.localized:
            rclpy.spin_once(self, timeout_sec=0.1)
            if (self.get_clock().now() - start).nanoseconds > timeout * 1e9:
                print('로봇 위치가 잡히지 않았습니다. RViz에서 2D Pose Estimate를 먼저 하세요.')
                return False
        return True

    def go(self, x, y, yaw_deg, feedback=None):
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = x
        goal.pose.pose.position.y = y
        yaw = math.radians(yaw_deg)
        goal.pose.pose.orientation.z = math.sin(yaw / 2.0)
        goal.pose.pose.orientation.w = math.cos(yaw / 2.0)

        accepted = self.client.send_goal_async(goal, feedback_callback=feedback)
        spin_until(self, accepted)
        handle = accepted.result()
        if not handle.accepted:
            print('Nav2가 목표를 거부했습니다.')
            return False

        result = handle.get_result_async()
        try:
            spin_until(self, result)
        except KeyboardInterrupt:
            print('\n이동을 취소합니다...')
            spin_until(self, handle.cancel_goal_async(), timeout=3.0)
            raise
        status = result.result().status
        if status != GoalStatus.STATUS_SUCCEEDED:
            print(f'도착 실패 (status={status})')
            return False
        return True


def main():
    try:
        pins = [parse_pin(a) for a in sys.argv[1:]]
    except ValueError:
        pins = []
    if not pins:
        print(__doc__)
        return 2

    # 기본 핸들러는 Ctrl+C 때 ROS를 먼저 멈춰서 취소 요청을 못 보낼 수 있다.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = PinNavigator()
    try:
        if not node.wait_ready():
            return 1
        for i, (x, y, yaw) in enumerate(pins, 1):
            print(f'[{i}/{len(pins)}] 이동 중: x={x}, y={y}, yaw={yaw}')
            if not node.go(x, y, yaw):
                return 1
            print(f'[{i}/{len(pins)}] 도착')
        return 0
    except KeyboardInterrupt:
        return 130
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    sys.exit(main())
