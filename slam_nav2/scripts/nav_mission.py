#!/usr/bin/env python3
"""Nav2 미션: START(출발점) → TRASH → (후진으로 빠지기) → BIN → 끝.

  python3 ~/slam_nav2/scripts/nav_mission.py            (nav_mission.sh 가 실행)
  python3 ~/slam_nav2/scripts/nav_mission.py --no-initpose   (RViz 2D Pose Estimate 로 위치를 직접 잡을 때)

- 로봇을 START 자리 · 방향에 두고 시작한다. 시작할 때 AMCL 초기 위치를 START 로 자동 설정한다.
- 속도 · 가감속은 config/nav2_mission_params.yaml (출발 점진 가속, 도착 0.8 m 앞부터 점진 감속).
- 각 목표(TRASH · BIN)는 바로 앞에 물체(쓰레기 받침 · 쓰레기통)가 있어 Nav2 가 목표 자리를 '충돌'로 보고
  0.3 m 쯤 앞에서 멈춘다 (2026-11-27 실측). → Nav2 로는 목표 APPROACH_DIST m 뒤의 대기점까지 가고,
  마지막 APPROACH_DIST m 는 이 스크립트가 천천히 직진(가감속, 앞쪽 라이다 확인)해서 목표 자리에 선다.
- TRASH 도착 → WAIT_AT_TRASH 초 대기 → 뒤로 BACKUP_DIST m 천천히 후진(가감속, 뒤쪽 라이다 확인) → BIN.
- Ctrl+C: 진행 중인 이동 취소 · 정지.
"""
import math
import sys
import time

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from lifecycle_msgs.srv import GetState
from nav_msgs.msg import Odometry
from rclpy.duration import Duration
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformException, TransformListener

from waypoint_nav import WaypointRunner, load

ROUTE = ["TRASH", "BIN"]      # START 에서 출발해 이 순서로 방문
WAIT_AT_TRASH = 2.0           # TRASH 도착 후 대기 (초)

BACKUP_DIST = 0.50            # TRASH 에서 후진 거리 (m)
BACKUP_SPEED = 0.12           # 후진 최고 속도 (m/s)
BACKUP_ACC = 0.15             # 후진 가속 · 감속 (m/s²)
REAR_CLEAR = 0.30             # 라이다 기준 뒤쪽에 이보다 가까운 물체가 있으면 후진 멈춤 (m)
REAR_SELF = 0.15              # 이보다 가까운 값은 로봇 자신(몸체)으로 보고 무시 (m)
REAR_HALF_ANGLE = math.radians(25)

APPROACH_DIST = 0.45          # 목표 이만큼 뒤(목표 방향 기준)까지 Nav2, 나머지는 직진 접근 (m)
APPROACH_SPEED = 0.08         # 마지막 직진 접근 최고 속도 (m/s)
APPROACH_ACC = 0.10           # 직진 접근 가속 · 감속 (m/s²)
# 매니퓰레이터로 집고 버려야 해서 웨이포인트를 찍은 자리까지 붙어야 한다. 앞쪽 라이다 멈춤은 '부딪히기 직전'
# 안전장치로만: 라이다 → 로봇 앞 끝 약 0.10 m (base_scan x=-0.024, 와플파이 앞 끝 x=+0.077)
FRONT_STOP = 0.10             # 라이다 기준 앞쪽에 이보다 가까운 물체가 있으면 접근 멈춤 (m)
FRONT_SELF = 0.06             # 이보다 가까운 값은 로봇 자신(팔 · 몸체)으로 보고 무시 (m)
FRONT_HALF_ANGLE = math.radians(20)
STAGING_TOLERANCE = 0.25      # 대기점 도착 인정 거리 (m)


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class Mission(WaypointRunner):
    def __init__(self):
        super().__init__()
        self.cmd = self.create_publisher(Twist, "/cmd_vel", 10)
        self.init_pub = self.create_publisher(PoseWithCovarianceStamped, "/initialpose", 10)
        self.odom_xy = None
        self.scan = None
        self.create_subscription(Odometry, "/odom", self.on_odom, 10)
        self.create_subscription(LaserScan, "/scan", self.on_scan, qos_profile_sensor_data)
        self.tf = Buffer()
        self.tfl = TransformListener(self.tf, self)

    def on_odom(self, m):
        self.odom_xy = (m.pose.pose.position.x, m.pose.pose.position.y)

    def on_scan(self, m):
        self.scan = m

    def spin_for(self, sec):
        end = time.monotonic() + sec
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)

    # ---------- Nav2 준비 ----------
    def wait_nav2_active(self, timeout=90.0):
        """bt_navigator 가 active 가 될 때까지 대기. 액션 서버는 그 전부터 보이지만 목표를 거부한다."""
        cli = self.create_client(GetState, "/bt_navigator/get_state")
        t0 = time.monotonic()
        while time.monotonic() - t0 < timeout:
            if cli.wait_for_service(timeout_sec=1.0):
                fut = cli.call_async(GetState.Request())
                end = time.monotonic() + 2.0
                while not fut.done() and time.monotonic() < end:
                    rclpy.spin_once(self, timeout_sec=0.1)
                if fut.done() and fut.result() is not None and fut.result().current_state.label == "active":
                    return True
            self.spin_for(1.0)
        return False

    # ---------- 초기 위치 ----------
    def set_initial_pose(self, p, timeout=20.0):
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = "map"
        msg.pose.pose.position.x = float(p["x"])
        msg.pose.pose.position.y = float(p["y"])
        yaw = math.radians(p.get("yaw", 0.0))
        msg.pose.pose.orientation.z = math.sin(yaw / 2)
        msg.pose.pose.orientation.w = math.cos(yaw / 2)
        cov = [0.0] * 36
        cov[0] = cov[7] = 0.05 ** 2
        cov[35] = math.radians(5) ** 2
        msg.pose.covariance = cov
        self.localized = False
        t0 = time.monotonic()
        while not self.localized:
            if time.monotonic() - t0 > timeout:
                return False
            msg.header.stamp = self.get_clock().now().to_msg()
            self.init_pub.publish(msg)
            self.spin_for(1.0)
        return True

    # ---------- 위치 ----------
    def pose_tf(self):
        """지금 위치 (map 좌표 x, y, yaw[rad]). amcl_pose 는 0.25 m 움직여야 갱신돼 멈춘 뒤엔 낡은 값이라
        AMCL(map→odom) + 오도메트리(odom→base) 를 합친 TF 를 쓴다."""
        try:
            t = self.tf.lookup_transform("map", "base_footprint", Time(), timeout=Duration(seconds=0.3))
        except TransformException:
            return None
        q = t.transform.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        return t.transform.translation.x, t.transform.translation.y, yaw

    def arrived(self, point):
        self.spin_for(0.5)
        p = self.pose_tf()
        if p is None:
            print("  위치(TF map→base_footprint)를 못 읽음")
            return False
        d = math.hypot(p[0] - point["x"], p[1] - point["y"])
        if d > STAGING_TOLERANCE:
            print(f"  Nav2는 도착이라고 했지만 목표에서 {d:.2f} m 떨어져 있습니다.")
            return False
        return True

    # ---------- 라이다 ----------
    def sector_min(self, center, half, ignore):
        """로봇 기준 center 방향 ±half 안에서 가장 가까운 거리 (m). 라이다가 없으면 None."""
        s = self.scan
        if s is None:
            return None
        try:
            t = self.tf.lookup_transform("base_footprint", s.header.frame_id, Time(),
                                         timeout=Duration(seconds=0.2))
            q = t.transform.rotation
            off = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        except TransformException:
            off = 0.0
        best = math.inf
        for i, r in enumerate(s.ranges):
            if not math.isfinite(r) or r < max(ignore, s.range_min):
                continue
            a = s.angle_min + i * s.angle_increment + off
            if abs(wrap(a - center)) < half:
                best = min(best, r)
        return best

    def rear_min(self):
        return self.sector_min(math.pi, REAR_HALF_ANGLE, REAR_SELF)

    def front_min(self):
        return self.sector_min(0.0, FRONT_HALF_ANGLE, FRONT_SELF)

    # ---------- 마지막 직진 접근 ----------
    def approach(self, point):
        gx, gy = float(point["x"]), float(point["y"])
        gyaw = math.radians(point.get("yaw", 0.0))
        self.spin_for(1.2)   # Nav2 velocity_smoother 가 /cmd_vel 보내기를 멈출 때까지
        p = self.pose_tf()
        if p is None:
            print("  ✗ 위치를 못 읽어 접근할 수 없음")
            return False
        along0 = (gx - p[0]) * math.cos(gyaw) + (gy - p[1]) * math.sin(gyaw)
        print(f"  목표까지 {along0:.2f} m 천천히 직진 접근 (최고 {APPROACH_SPEED:.2f} m/s, 앞쪽 라이다 {FRONT_STOP:.2f} m 에서 멈춤)")
        v, dt, t0 = 0.0, 0.05, time.monotonic()
        try:
            while time.monotonic() - t0 < 20.0:
                rclpy.spin_once(self, timeout_sec=dt)
                p = self.pose_tf()
                if p is None:
                    break
                dx, dy = gx - p[0], gy - p[1]
                along = dx * math.cos(gyaw) + dy * math.sin(gyaw)
                if along <= 0.01:
                    break
                f = self.front_min()
                if f is not None and f < FRONT_STOP:
                    print(f"  ! 앞쪽 {f:.2f} m 에 물체 → 목표 {along:.2f} m 앞에서 접근 멈춤")
                    break
                target = min(APPROACH_SPEED, math.sqrt(2 * APPROACH_ACC * along) + 0.01)
                v = min(target, v + APPROACH_ACC * dt)
                aim = math.atan2(dy, dx) if math.hypot(dx, dy) > 0.08 else gyaw
                cmd = Twist()
                cmd.linear.x = v
                cmd.angular.z = max(-0.4, min(0.4, 1.5 * wrap(aim - p[2])))
                self.cmd.publish(cmd)
            self.stop()
            # 마지막으로 제자리에서 목표 방향 맞추기
            t1 = time.monotonic()
            while time.monotonic() - t1 < 8.0:
                rclpy.spin_once(self, timeout_sec=dt)
                p = self.pose_tf()
                if p is None:
                    break
                err = wrap(gyaw - p[2])
                if abs(err) < math.radians(3):
                    break
                w = max(-0.4, min(0.4, 1.2 * err))
                cmd = Twist()
                cmd.angular.z = w if abs(w) > 0.12 else math.copysign(0.12, w)
                self.cmd.publish(cmd)
        finally:
            self.stop()
        self.spin_for(0.5)
        p = self.pose_tf()
        if p is not None:
            d = math.hypot(gx - p[0], gy - p[1])
            print(f"  도착: 목표와 {d * 100:.0f} cm, 방향 차 {math.degrees(wrap(gyaw - p[2])):+.0f}°")
        return True

    def stop(self):
        for _ in range(3):
            self.cmd.publish(Twist())
            time.sleep(0.03)

    def back_up(self, dist):
        self.spin_for(1.2)
        if self.odom_xy is None:
            print("  ✗ /odom 이 안 들어와서 후진할 수 없음")
            return False
        r = self.rear_min()
        if r is not None and r < REAR_CLEAR:
            print(f"  ✗ 뒤쪽 {r:.2f} m 에 물체가 있어 후진하지 않고 멈춥니다")
            return False
        print(f"  뒤로 {dist:.2f} m 후진 (최고 {BACKUP_SPEED:.2f} m/s)")
        x0, y0 = self.odom_xy
        v, dt = 0.0, 0.05
        try:
            while True:
                rclpy.spin_once(self, timeout_sec=dt)
                done = math.hypot(self.odom_xy[0] - x0, self.odom_xy[1] - y0)
                left = dist - done
                if left <= 0.005:
                    break
                r = self.rear_min()
                if r is not None and r < REAR_CLEAR:
                    print(f"\n  ! 뒤쪽 {r:.2f} m 에 물체 → {done:.2f} m 에서 후진 멈춤")
                    break
                # 남은 거리에서 멈출 수 있는 속도 이하로 (점진 감속), 가속은 BACKUP_ACC 로
                target = min(BACKUP_SPEED, math.sqrt(2 * BACKUP_ACC * left) + 0.02)
                v = min(target, v + BACKUP_ACC * dt) if v < target else target
                cmd = Twist()
                cmd.linear.x = -v
                self.cmd.publish(cmd)
        finally:
            self.stop()
        self.spin_for(0.5)
        return True


def main():
    init_pose = "--no-initpose" not in sys.argv
    pts = {p["name"]: p for p in load()}
    missing = [n for n in ["START"] + ROUTE if n not in pts]
    if missing:
        print(f"waypoints.yaml 에 없는 웨이포인트: {', '.join(missing)}")
        return 2

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = Mission()
    try:
        # Nav2 는 로봇 위치(map→odom)를 알아야 준비가 끝나므로 초기 위치를 먼저 보낸다
        if init_pose:
            s = pts["START"]
            print(f"초기 위치를 START 로 설정 (x={s['x']}, y={s['y']}, yaw={s.get('yaw', 0.0)})")
            if not node.set_initial_pose(s, timeout=30.0):
                print("AMCL 이 위치를 받지 않습니다 (nav2.log 확인). --no-initpose 로 RViz 에서 직접 잡을 수도 있음.")
                return 1
        else:
            print("RViz 의 2D Pose Estimate 로 로봇 위치를 찍어 주세요 ...")
            while not node.localized:
                rclpy.spin_once(node, timeout_sec=0.1)
        print("Nav2 준비 기다리는 중 ...")
        if not node.client.wait_for_server(timeout_sec=90.0) or not node.wait_nav2_active(90.0):
            print("Nav2 가 90초 안에 준비되지 않았습니다 (nav2.log 확인).")
            return 1
        print("Nav2 준비 완료 → 출발")
        node.spin_for(1.0)
        t0 = time.monotonic()
        for i, name in enumerate(ROUTE, 1):
            p = pts[name]
            print(f"[{i}/{len(ROUTE)}] {name} 로 이동 (x={p['x']}, y={p['y']}, yaw={p.get('yaw', 0.0)})")
            yaw = math.radians(p.get("yaw", 0.0))
            staging = dict(p, name=name + "_앞",
                           x=round(p["x"] - APPROACH_DIST * math.cos(yaw), 3),
                           y=round(p["y"] - APPROACH_DIST * math.sin(yaw), 3))
            print(f"  Nav2 → {name} {APPROACH_DIST:.2f} m 앞 대기점 (x={staging['x']}, y={staging['y']})")
            if not node.visit(staging):
                print(f"{name} 앞 대기점에 도착하지 못해 여기서 멈춥니다.")
                return 1
            node.approach(p)
            if name == "TRASH":
                print(f"  {WAIT_AT_TRASH:.0f}초 대기")
                node.spin_for(WAIT_AT_TRASH)
                if not node.back_up(BACKUP_DIST):
                    return 1
        print(f"미션 완료 ({time.monotonic() - t0:.0f}초)")
        return 0
    except KeyboardInterrupt:
        print("\n중단")
        return 130
    finally:
        node.stop()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
