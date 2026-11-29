#!/usr/bin/env python3
"""시뮬레이션 세계: 저장한 지도 + 가상 물체로 라이다(/scan)와 캔 검출(/cola/target_point)을 흉내 낸다.

  python3 sim_world.py [--map ~/slam_nav2/maps/map.yaml] [--waypoints ~/slam_nav2/waypoints.yaml]

- 로봇의 '실제' 위치 = START 웨이포인트(시작 위치) ∘ /odom (가짜 하드웨어라 바퀴 미끄럼 없음)
- /scan: 지도의 벽(occupied 셀) + 물체(원)에 광선을 쏴서 LDS-03 처럼 360개 · 10 Hz, frame base_scan
- 물체: TRASH 앞 캔 받침(캔), BIN 앞 원형 쓰레기통 (위치는 아래 상수 · 웨이포인트 기준)
- /cola/target_point: 팔이 관측 자세(look)이고 캔이 손목 카메라 앞 시야에 있으면 캔 앞 표면 위치(base_link)를 15 Hz
- /grasp/result 가 True 가 되면 캔은 집힌 것으로 보고 세계에서 지움
"""
import argparse
import math
import os

import numpy as np
import rclpy
import yaml
from geometry_msgs.msg import PointStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState, LaserScan
from std_msgs.msg import Bool

SCAN_XY = (-0.024, 0.0)          # base_link → base_scan (와플파이 URDF)
CAN_AHEAD = 0.22                 # TRASH 웨이포인트에서 캔 중심까지 앞쪽 거리 (m) — 팔로 집는 자리
CAN_R = 0.035                    # 캔 반지름 (받침 포함 라이다 높이에서 보이는 크기로 근사)
BIN_AHEAD = 0.22                 # BIN 웨이포인트에서 쓰레기통 중심까지 앞쪽 거리 (m) — 지도에 찍힌 통 자국 위치
BIN_R = 0.095
LOOK_POSE = [0.0, -1.57, 1.37, 0.26]   # arm_server look_pose (= home)
LOOK_TOL = 0.08
CAM_FOV = math.radians(35)       # 손목 카메라 수평 반화각 (근사)
CAM_RANGE = (0.12, 0.55)         # 캔이 보이는 거리 (base_link 기준, m) — 2026-11-29 실주행: 대기점(약 0.67 m)에선 못 봄


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class SimWorld(Node):
    def __init__(self, map_yaml, wp_file):
        super().__init__('sim_world')
        with open(map_yaml) as f:
            m = yaml.safe_load(f)
        img_path = m['image'] if os.path.isabs(m['image']) else os.path.join(os.path.dirname(map_yaml), m['image'])
        img = self.read_pgm(img_path)
        self.res = float(m['resolution'])
        self.origin = m['origin']
        occ = (255 - img.astype(float)) / 255.0 if not m.get('negate', 0) else img.astype(float) / 255.0
        self.occ = np.flipud(occ > float(m.get('occupied_thresh', 0.65)))   # [row=y, col=x], y 위로
        with open(wp_file) as f:
            wps = {p['name']: p for p in yaml.safe_load(f)}
        self.start = wps['START']
        t, b = wps['TRASH'], wps['BIN']
        ty, by = math.radians(t.get('yaw', 0)), math.radians(b.get('yaw', 0))
        self.objects = {
            'can': [t['x'] + CAN_AHEAD * math.cos(ty), t['y'] + CAN_AHEAD * math.sin(ty), CAN_R],
            'bin': [b['x'] + BIN_AHEAD * math.cos(by), b['y'] + BIN_AHEAD * math.sin(by), BIN_R],
        }
        # 맵핑 때 찍힌 실제 물체 자국(납작한 점들)을 지우고 가상 물체(원)로 대신한다.
        # 현실에선 지도 자국과 실제 물체가 같은 자리라 라이다엔 둥근 물체만 보이기 때문
        ys, xs = np.mgrid[0:self.occ.shape[0], 0:self.occ.shape[1]]
        wx, wy = self.origin[0] + (xs + 0.5) * self.res, self.origin[1] + (ys + 0.5) * self.res
        for k, (cx, cy, cr) in self.objects.items():
            near = (wx - cx) ** 2 + (wy - cy) ** 2 < (cr + 0.12) ** 2
            self.get_logger().info(f'물체 {k}: map ({cx:.2f}, {cy:.2f}) 반지름 {cr:.3f}, 지도 자국 {int((near & self.occ).sum())}칸 지움')
            self.occ[near] = False
        self.odom = None
        self.joints = {}
        self.create_subscription(Odometry, '/odom', lambda msg: setattr(self, 'odom', msg), 20)
        self.create_subscription(JointState, '/joint_states', self.on_js, 20)
        self.create_subscription(Bool, '/grasp/result', self.on_grasp, 10)
        self.scan_pub = self.create_publisher(LaserScan, '/scan', qos_profile_sensor_data)
        self.det_pub = self.create_publisher(PointStamped, '/cola/target_point', 10)
        self.angles = np.arange(360) * (2 * math.pi / 360)
        self.create_timer(0.1, self.publish_scan)
        self.create_timer(1 / 15, self.publish_detection)

    @staticmethod
    def read_pgm(path):
        with open(path, 'rb') as f:
            data = f.read()
        parts, idx = [], 0
        while len(parts) < 4:                       # P5 width height maxval (주석 건너뜀)
            while data[idx:idx + 1].isspace():
                idx += 1
            if data[idx:idx + 1] == b'#':
                idx = data.index(b'\n', idx) + 1
                continue
            end = idx
            while not data[end:end + 1].isspace():
                end += 1
            parts.append(data[idx:end])
            idx = end
        w, h = int(parts[1]), int(parts[2])
        return np.frombuffer(data[idx + 1: idx + 1 + w * h], dtype=np.uint8).reshape(h, w)

    def on_js(self, msg):
        self.joints.update(zip(msg.name, msg.position))

    def on_grasp(self, msg):
        if msg.data and 'can' in self.objects:
            self.get_logger().info('캔 집힘 → 세계에서 제거')
            del self.objects['can']

    def true_pose(self):
        """map 기준 로봇 위치 = START ∘ odom."""
        if self.odom is None:
            return None
        o = self.odom.pose.pose
        sx, sy, syaw = self.start['x'], self.start['y'], math.radians(self.start.get('yaw', 0))
        ox, oy, oyaw = o.position.x, o.position.y, yaw_of(o.orientation)
        return (sx + ox * math.cos(syaw) - oy * math.sin(syaw),
                sy + ox * math.sin(syaw) + oy * math.cos(syaw), syaw + oyaw)

    def ray_map(self, x0, y0, angs, rmax=8.0):
        steps = np.arange(0.0, rmax, self.res * 0.5)
        xs = x0 + np.outer(np.cos(angs), steps)
        ys = y0 + np.outer(np.sin(angs), steps)
        cols = ((xs - self.origin[0]) / self.res).astype(int)
        rows = ((ys - self.origin[1]) / self.res).astype(int)
        h, w = self.occ.shape
        inside = (cols >= 0) & (cols < w) & (rows >= 0) & (rows < h)
        hit = np.zeros_like(inside)
        hit[inside] = self.occ[rows[inside], cols[inside]]
        first = np.where(hit.any(axis=1), hit.argmax(axis=1), -1)
        return np.where(first >= 0, steps[np.clip(first, 0, None)], np.inf)

    def publish_scan(self):
        p = self.true_pose()
        if p is None:
            return
        x, y, th = p
        lx = x + SCAN_XY[0] * math.cos(th) - SCAN_XY[1] * math.sin(th)
        ly = y + SCAN_XY[0] * math.sin(th) + SCAN_XY[1] * math.cos(th)
        angs = self.angles + th
        r = self.ray_map(lx, ly, angs)
        for cx, cy, cr in self.objects.values():      # 원 물체와 교차
            fx, fy = lx - cx, ly - cy
            b = fx * np.cos(angs) + fy * np.sin(angs)
            c = fx * fx + fy * fy - cr * cr
            disc = b * b - c
            t = -b - np.sqrt(np.clip(disc, 0, None))
            r = np.where((disc >= 0) & (t > 0) & (t < r), t, r)
        r = r + np.random.normal(0, 0.008, r.shape)
        msg = LaserScan()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_scan'
        msg.angle_min, msg.angle_max = 0.0, 2 * math.pi * 359 / 360
        msg.angle_increment = 2 * math.pi / 360
        msg.scan_time, msg.time_increment = 0.1, 0.1 / 360
        msg.range_min, msg.range_max = 0.1, 8.0
        msg.ranges = [float(v) if 0.1 < v < 8.0 else float('inf') for v in r]
        self.scan_pub.publish(msg)

    def publish_detection(self):
        p = self.true_pose()
        if p is None or 'can' not in self.objects:
            return
        q = [self.joints.get(f'joint{i}') for i in range(1, 5)]
        if any(v is None for v in q) or max(abs(a - b) for a, b in zip(q, LOOK_POSE)) > LOOK_TOL:
            return
        x, y, th = p
        cx, cy, cr = self.objects['can']
        dx, dy = cx - x, cy - y
        bx = dx * math.cos(th) + dy * math.sin(th)          # base_link 기준 캔 중심
        by = -dx * math.sin(th) + dy * math.cos(th)
        d = math.hypot(bx, by)
        if not (CAM_RANGE[0] < d < CAM_RANGE[1]) or abs(math.atan2(by, bx)) > CAM_FOV:
            return
        msg = PointStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_link'
        k = (d - cr) / d                                     # 앞 표면 (검출기는 앞면 점을 보냄)
        msg.point.x = bx * k + np.random.normal(0, 0.003)
        msg.point.y = by * k + np.random.normal(0, 0.003)
        msg.point.z = 0.06                                   # base_link 기준 캔 중간 높이 근사
        self.det_pub.publish(msg)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--map', default=os.path.expanduser('~/slam_nav2/maps/map.yaml'))
    ap.add_argument('--waypoints', default=os.path.expanduser('~/slam_nav2/waypoints.yaml'))
    a, ros_args = ap.parse_known_args()
    rclpy.init(args=ros_args)
    rclpy.spin(SimWorld(a.map, a.waypoints))


if __name__ == '__main__':
    main()
