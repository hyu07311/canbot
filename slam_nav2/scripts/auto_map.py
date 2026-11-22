#!/usr/bin/env python3
"""라이다를 보며 저속으로 돌아다녀 SLAM 지도를 그린다.

사용법: python3 ~/slam_nav2/scripts/auto_map.py [주행시간(초), 기본 180]

전진은 최대 0.1 m/s이고, 앞이 막히면 제자리에서 넓은 쪽으로 돈다.
스캔이 끊기거나 앞쪽 측정값이 부족하면 전진하지 않는다.
종료(시간 만료, Ctrl+C, kill) 시 정지 명령을 보낸다.
"""
import math
import signal
import sys
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import LaserScan

MAX_SPEED = 0.10        # m/s
TURN_SPEED = 0.5        # rad/s
STOP_DIST = 0.45        # 앞 장애물이 이보다 가까우면 제자리 회전 (m)
SLOW_DIST = 0.90        # 이보다 가까우면 감속 (m)
SIDE_DIST = 0.30        # 옆 장애물이 이보다 가까우면 반대로 조향 (m)
FRONT_HALF = 35         # 앞 구간 반각 (도)
SIDE_FROM, SIDE_TO = 35, 100  # 옆 구간 (도)
MIN_VALID = 0.3         # 앞 구간의 유효 측정 최소 비율
STALE_SEC = 0.5         # 스캔이 이 시간 이상 끊기면 정지


def sector(ranges, start_deg, end_deg):
    """start~end(도, 로봇 앞이 0, 왼쪽이 +) 구간의 유효 거리와 전체 칸 수."""
    n = len(ranges)
    idx = [round(d * n / 360.0) % n for d in range(start_deg, end_deg + 1)]
    return [ranges[i] for i in idx if math.isfinite(ranges[i])], len(idx)


def decide(ranges, turn_dir):
    """(선속도, 각속도, 회전방향)을 돌려준다. 회전방향은 회전이 끝나면 0."""
    front, total = sector(ranges, -FRONT_HALF, FRONT_HALF)
    left, _ = sector(ranges, SIDE_FROM, SIDE_TO)
    right, _ = sector(ranges, -SIDE_TO, -SIDE_FROM)
    left_mean = sum(left) / len(left) if left else 0.0
    right_mean = sum(right) / len(right) if right else 0.0

    # 라이다 최소 거리 안쪽의 물체는 측정값이 없게 나오므로 막힌 것으로 본다.
    blocked = len(front) < total * MIN_VALID or min(front) < STOP_DIST
    if blocked or turn_dir:
        if not turn_dir:
            turn_dir = 1 if left_mean >= right_mean else -1
        # 회전 방향을 유지해야 양쪽을 오가며 떠는 현상이 없다.
        if not blocked and min(front) > STOP_DIST * 1.3:
            turn_dir = 0
        else:
            return 0.0, TURN_SPEED * turn_dir, turn_dir

    ratio = (min(front) - STOP_DIST) / (SLOW_DIST - STOP_DIST)
    speed = MAX_SPEED * max(0.4, min(1.0, ratio))
    steer = 0.0
    if left and min(left) < SIDE_DIST:
        steer -= 0.4
    if right and min(right) < SIDE_DIST:
        steer += 0.4
    return speed, steer, 0


class AutoMap(Node):
    def __init__(self):
        super().__init__('auto_map')
        self.pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.create_subscription(
            LaserScan, 'scan_fixed', self.on_scan, qos_profile_sensor_data)
        self.ranges = None
        self.stamp = 0.0
        self.turn_dir = 0

    def on_scan(self, msg):
        self.ranges = list(msg.ranges)
        self.stamp = time.monotonic()

    def send(self, linear, angular):
        cmd = Twist()
        cmd.linear.x = linear
        cmd.angular.z = angular
        self.pub.publish(cmd)

    def step(self):
        if self.ranges is None or time.monotonic() - self.stamp > STALE_SEC:
            self.send(0.0, 0.0)
            return
        linear, angular, self.turn_dir = decide(self.ranges, self.turn_dir)
        self.send(linear, angular)

    def stop(self):
        for _ in range(5):
            self.send(0.0, 0.0)
            time.sleep(0.05)


def raise_interrupt(*_):
    raise KeyboardInterrupt


def main():
    seconds = float(sys.argv[1]) if len(sys.argv) > 1 else 180.0
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGTERM, raise_interrupt)
    node = AutoMap()
    end = time.monotonic() + seconds
    try:
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.1)
            node.step()
    except KeyboardInterrupt:
        pass
    finally:
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        signal.signal(signal.SIGTERM, signal.SIG_IGN)
        node.stop()
        node.destroy_node()
        rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
