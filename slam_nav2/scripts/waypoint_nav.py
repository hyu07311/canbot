#!/usr/bin/env python3
"""웨이포인트를 저장하고 순서대로 주행한다. 경로 재계획과 장애물 회피는 Nav2가 수행한다.

  python3 ~/slam_nav2/scripts/waypoint_nav.py record          RViz의 Publish Point로 클릭한 지점을 저장
  python3 ~/slam_nav2/scripts/waypoint_nav.py list            저장된 웨이포인트 보기
  python3 ~/slam_nav2/scripts/waypoint_nav.py markers         RViz에 웨이포인트 표시 (/waypoint_markers)
  python3 ~/slam_nav2/scripts/waypoint_nav.py run             저장된 순서대로 전부 주행
  python3 ~/slam_nav2/scripts/waypoint_nav.py run W3 W1       지정한 이름만 그 순서로 주행

웨이포인트는 ~/slam_nav2/waypoints.yaml에 있고, 도착 방향 yaw(도)는 파일에서 고칠 수 있다.
주행 중 Ctrl+C를 누르면 이동을 취소한다.
"""
import math
import os
import sys
import time

import rclpy
import yaml
from geometry_msgs.msg import Point, PointStamped
from nav_msgs.msg import Path
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from visualization_msgs.msg import Marker, MarkerArray

from goto_pin import PinNavigator

FILE = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), 'waypoints.yaml')
REPLAN_DEVIATION = 0.30     # 이전 경로에서 이만큼 벗어난 새 경로를 재계획으로 표시 (m)
RETRIES = 1                 # 웨이포인트별 실패 시 재시도 횟수
ARRIVAL_TOLERANCE = 0.40    # 도착으로 인정하는 목표와의 거리 (m)


def load():
    if not os.path.exists(FILE):
        return []
    with open(FILE, encoding='utf8') as f:
        return yaml.safe_load(f) or []


def save(points):
    with open(FILE, 'w', encoding='utf8') as f:
        yaml.safe_dump(points, f, default_flow_style=None, sort_keys=False)


def show(points):
    if not points:
        print(f'저장된 웨이포인트가 없습니다 ({FILE}).')
    for p in points:
        print(f"{p['name']}: x={p['x']}, y={p['y']}, yaw={p.get('yaw', 0.0)}")


def path_deviation(new, old):
    """새 경로의 점이 이전 경로에서 가장 멀리 벗어난 거리."""
    return max(min(math.hypot(x - a, y - b) for a, b in old) for x, y in new[::5])


class WaypointRunner(PinNavigator):
    def __init__(self):
        super().__init__()
        self.create_subscription(Path, 'plan', self.on_plan, 1)
        self.reset()

    def on_pose(self, msg):
        super().on_pose(msg)
        self.position = msg.pose.pose.position

    def arrived(self, point):
        """Nav2의 성공 보고를 믿지 않고 추정 위치로 도착을 확인한다."""
        end = time.monotonic() + 1.0
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.1)
        distance = math.hypot(self.position.x - point['x'], self.position.y - point['y'])
        if distance > ARRIVAL_TOLERANCE:
            print(f'  Nav2는 도착이라고 했지만 목표에서 {distance:.2f} m 떨어져 있습니다.')
            return False
        return True

    def reset(self):
        self.last_path = None
        self.replans = 0
        self.recoveries = 0
        self.last_notice = 0.0
        self.last_progress = 0.0

    def on_plan(self, msg):
        path = [(p.pose.position.x, p.pose.position.y) for p in msg.poses]
        if not path:
            return
        if self.last_path:
            deviation = path_deviation(path, self.last_path)
            now = time.monotonic()
            if deviation > REPLAN_DEVIATION and now - self.last_notice > 2.0:
                self.replans += 1
                self.last_notice = now
                print(f'  경로 재계획: 이전 경로에서 {deviation:.2f} m 벗어남')
        self.last_path = path

    def on_feedback(self, msg):
        fb = msg.feedback
        if fb.number_of_recoveries > self.recoveries:
            self.recoveries = fb.number_of_recoveries
            print(f'  복구 동작 실행 ({self.recoveries}회째)')
        now = time.monotonic()
        if now - self.last_progress > 5.0:
            self.last_progress = now
            print(f'  남은 거리 {fb.distance_remaining:.2f} m')

    def visit(self, point):
        self.reset()
        start = time.monotonic()
        for attempt in range(RETRIES + 1):
            if attempt:
                print('  실패해서 다시 시도합니다.')
            self.last_path = None
            if self.go(point['x'], point['y'], point.get('yaw', 0.0), self.on_feedback) \
                    and self.arrived(point):
                print(f"  도착:{time.monotonic() - start:.0f}초, "
                      f'재계획 {self.replans}회, 복구 {self.recoveries}회')
                return True
        return False


def record():
    points = load()
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = Node('waypoint_recorder')

    def on_click(msg):
        number = 1
        names = {p['name'] for p in points}
        while f'W{number}' in names:
            number += 1
        point = {'name': f'W{number}', 'x': round(msg.point.x, 3),
                 'y': round(msg.point.y, 3), 'yaw': 0.0}
        points.append(point)
        save(points)
        print(f"저장: {point['name']} x={point['x']}, y={point['y']}")

    node.create_subscription(PointStamped, 'clicked_point', on_click, 10)
    print('RViz의 Publish Point로 지도를 클릭하세요. 끝내려면 Ctrl+C.')
    try:
        while True:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        print()
    finally:
        node.destroy_node()
        rclpy.shutdown()
    return 0


def new_marker(marker_id, kind, r, g, b):
    m = Marker()
    m.header.frame_id = 'map'
    m.ns = 'waypoints'
    m.id = marker_id
    m.type = kind
    m.action = Marker.ADD
    m.pose.orientation.w = 1.0
    m.color.r, m.color.g, m.color.b, m.color.a = r, g, b, 1.0
    return m


def build_markers(points):
    clear = Marker()
    clear.action = Marker.DELETEALL
    out = MarkerArray(markers=[clear])
    if len(points) > 1:
        line = new_marker(0, Marker.LINE_STRIP, 1.0, 0.8, 0.0)
        line.scale.x = 0.02
        for p in points:
            line.points.append(Point(x=float(p['x']), y=float(p['y']), z=0.02))
        out.markers.append(line)
    for i, p in enumerate(points):
        x, y = float(p['x']), float(p['y'])
        yaw = math.radians(p.get('yaw', 0.0))

        sphere = new_marker(1 + i * 3, Marker.SPHERE, 0.1, 0.8, 0.2)
        sphere.pose.position.x, sphere.pose.position.y, sphere.pose.position.z = x, y, 0.09
        sphere.scale.x = sphere.scale.y = sphere.scale.z = 0.18

        arrow = new_marker(2 + i * 3, Marker.ARROW, 0.1, 0.5, 1.0)
        arrow.pose.position.x, arrow.pose.position.y, arrow.pose.position.z = x, y, 0.09
        arrow.pose.orientation.z = math.sin(yaw / 2.0)
        arrow.pose.orientation.w = math.cos(yaw / 2.0)
        arrow.scale.x, arrow.scale.y, arrow.scale.z = 0.4, 0.05, 0.05

        text = new_marker(3 + i * 3, Marker.TEXT_VIEW_FACING, 1.0, 1.0, 1.0)
        text.pose.position.x, text.pose.position.y, text.pose.position.z = x, y, 0.4
        text.scale.z = 0.22
        text.text = f"{i + 1}. {p['name']}"
        out.markers += [sphere, arrow, text]
    return out


def markers():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = Node('waypoint_markers')
    pub = node.create_publisher(MarkerArray, 'waypoint_markers', 10)
    print('RViz에서 Add → By topic → /waypoint_markers → MarkerArray. 끝내려면 Ctrl+C.')
    try:
        while True:
            pub.publish(build_markers(load()))   # 파일 수정이 바로 반영되도록 매번 읽는다
            end = time.monotonic() + 1.0
            while time.monotonic() < end:
                rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        print()
    finally:
        pub.publish(build_markers([]))
        time.sleep(0.2)
        node.destroy_node()
        rclpy.shutdown()
    return 0


def run(names):
    points = load()
    if names:
        by_name = {p['name']: p for p in points}
        missing = [n for n in names if n not in by_name]
        if missing:
            print(f"없는 웨이포인트: {', '.join(missing)}")
            return 2
        points = [by_name[n] for n in names]
    if not points:
        show(points)
        return 2

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = WaypointRunner()
    try:
        if not node.wait_ready():
            return 1
        for i, point in enumerate(points, 1):
            print(f"[{i}/{len(points)}] {point['name']}로 이동 (x={point['x']}, y={point['y']})")
            if not node.visit(point):
                print(f"{point['name']}에 도착하지 못해 여기서 멈춥니다.")
                return 1
        print('모든 웨이포인트 완료')
        return 0
    except KeyboardInterrupt:
        return 130
    finally:
        node.destroy_node()
        rclpy.shutdown()


def main():
    command = sys.argv[1] if len(sys.argv) > 1 else ''
    if command == 'record':
        return record()
    if command == 'markers':
        return markers()
    if command == 'list':
        show(load())
        return 0
    if command == 'run':
        return run(sys.argv[2:])
    print(__doc__)
    return 2


if __name__ == '__main__':
    sys.exit(main())
