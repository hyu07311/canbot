#!/usr/bin/env python3
"""/scan을 고정 개수(기본 360, 1도 간격)로 리샘플해서 /scan_fixed로 재발행.
라이다가 메시지마다 ranges 개수/angle_increment를 다르게 보내 slam_toolbox가 스캔을 버리는 문제 보정."""
import math
import rclpy
import rclpy.executors
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan


class ScanFix(Node):
    def __init__(self):
        super().__init__('scan_fix')
        self.n = self.declare_parameter('num_readings', 360).value
        self.rmax = self.declare_parameter('range_max', 0.0).value  # 0이면 원래 값 유지
        self.pub = self.create_publisher(LaserScan, '/scan_fixed', qos_profile_sensor_data)
        self.create_subscription(LaserScan, '/scan', self.cb, qos_profile_sensor_data)

    def cb(self, m):
        n = self.n
        inc = 2.0 * math.pi / n
        out = [math.inf] * n
        outi = [0.0] * n
        rmax = self.rmax if self.rmax > 0.0 else m.range_max
        for i, r in enumerate(m.ranges):
            if not (math.isfinite(r) and m.range_min <= r <= rmax):
                continue
            a = (m.angle_min + i * m.angle_increment) % (2.0 * math.pi)
            b = int(round(a / inc)) % n
            if r < out[b]:
                out[b] = r
                if i < len(m.intensities):
                    outi[b] = m.intensities[i]
        s = LaserScan()
        s.header = m.header
        s.angle_min = 0.0
        s.angle_increment = inc
        s.angle_max = (n - 1) * inc
        s.time_increment = 0.0
        s.scan_time = m.scan_time
        s.range_min = m.range_min
        s.range_max = rmax
        s.ranges = out
        s.intensities = outi
        self.pub.publish(s)


def main():
    rclpy.init()
    try:
        rclpy.spin(ScanFix())
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
