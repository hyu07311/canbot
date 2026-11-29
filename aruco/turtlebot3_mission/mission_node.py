#!/usr/bin/env python3
"""시연 시나리오 전체를 순서대로 실행하는 상위 노드 (Orin 에서 실행, ArUco · 라즈베리파이 없음)

  출발 → TRASH 이동 → 관측 자세 → YOLO 캔 인식 → 캔으로 미세 접근 → 집기 → 팔 접기
       → BIN 이동 → 라이다로 쓰레기통 정렬 → 놓기 → 팔 접기 → 출발점 복귀

  python3 mission_node.py                                  # 전체 실행
  python3 mission_node.py go_bin align drop stow           # 원하는 단계만 (리허설용)
  python3 mission_node.py --list                           # 단계 목록

웨이포인트: ~/slam_nav2/waypoints.yaml (START / TRASH / BIN)
  drive.py 로 로봇을 그 자리에 세우고 h / t / b 키로 기록한다 (map_drive.sh · nav_drive.sh).
  TRASH: 캔이 팔 앞 약 0.3~0.6 m 에 보이고 캔을 바라보는 방향
  BIN  : 쓰레기통 정면 약 0.4~0.6 m 앞, 통을 바라보는 방향

필요한 노드 (모두 Orin): Nav2 · AMCL, arm_server.py, bin_lidar_aligner.py,
  omx_cola_grasp system.launch.py mission:=true (bringup · MoveIt · D435i · cola_detector · grasp_node)
  → ~/slam_nav2/demo.sh 가 한 번에 켠다

Ctrl+C: 진행 중인 Nav2 이동을 취소하고 로봇을 정지시킨 뒤 팔을 접는다.
"""
import math
import os
import sys
import time

import rclpy
import yaml
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PointStamped, PoseWithCovarianceStamped, Twist
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from std_srvs.srv import Trigger
from tf2_geometry_msgs import do_transform_point
from tf2_ros import Buffer, TransformException, TransformListener

try:   # omx_cola_grasp 패키지(~/turtlebot3_ws)의 미세 접근 로직 재사용 (실기 검증, 단위 테스트 있음)
    from omx_cola_grasp.approach import ApproachParams, approach_cmd, median_point
except ImportError:  # pragma: no cover
    ApproachParams = approach_cmd = None

    def median_point(pts):
        return tuple(sorted(p[i] for p in pts)[len(pts) // 2] for i in range(3)) if pts else None

WAYPOINTS = os.path.expanduser("~/slam_nav2/waypoints.yaml")
STEPS = ["init", "go_trash", "look", "detect", "approach", "pick", "stow", "backoff",
         "go_bin", "align", "drop", "stow", "backoff", "go_start"]
STEP_INFO = {
    "init": "출발점(START) 초기 위치 설정 · Nav2 준비 확인",
    "go_trash": "Nav2: 쓰레기 집는 곳(TRASH) 대기점으로 이동 → 앞쪽 라이다 보며 0.5 m 더 직진",
    "look": "팔 관측 자세 (/arm/look) — 손목 D435i 가 앞쪽 바닥을 봄",
    "detect": "YOLO 캔 인식 대기 (안 보이면 제자리 좌우로 돌아봄)",
    "approach": "캔을 보면서 정면으로 돌고 → 카메라에서 캔까지 0.20 m 남을 때까지 천천히 접근",
    "pick": "집기 (/grasp/pick), 실패 시 재인식 · 재접근 후 재시도",
    "stow": "팔 접기 (/arm/stow)",
    "backoff": "물체(받침 · 쓰레기통)에서 천천히 후진 (뒤쪽 라이다 확인) — 붙은 채로 Nav2 를 시작하면 중단됨",
    "go_bin": "Nav2: 쓰레기통 앞(BIN)으로 이동",
    "align": "라이다로 쓰레기통 정렬 (/bin_aligner/align), 실패 시 BIN 재이동 후 재시도",
    "drop": "쓰레기통에 넣기 (/drop/place)",
    "go_start": "Nav2: 출발점(START)으로 복귀",
}

NAV_RETRIES = 1             # 이동 실패 시 재시도 횟수
ARRIVAL_TOL = 0.40          # Nav2 성공 후 AMCL 위치로 다시 확인하는 도착 허용 거리 (m)
# TRASH · BIN 웨이포인트는 물체(받침 · 쓰레기통) 바로 앞이라 Nav2 가 목표를 '충돌'로 보고 약 0.4 m 앞에서 멈춘다
# (2026-11-27 실주행 · 2026-11-29 시뮬레이션). → 웨이포인트 방향으로 이만큼 뒤(대기점)까지만 Nav2 로 가고,
# 나머지는 approach(YOLO) · align(라이다) 단계가 센서를 보며 다가간다.
STAGING_BACK = {"TRASH": 0.45, "BIN": 0.45}
# 2026-11-29 실주행: TRASH 대기점(0.45 m 뒤)에서는 캔이 멀어 YOLO 가 못 찾음 → 대기점 도착 후 이만큼 천천히 직진
CREEP_AFTER = {"TRASH": 0.50}   # 2026-11-29: 0.30 → 0.50 (사용자 요청, 더 가까이서 YOLO)
CREEP_SPEED = 0.06           # m/s
FRONT_CLEAR = 0.20           # 라이다 기준 앞쪽 ±20° 에 이보다 가까운 물체가 있으면 직진 멈춤 (m)
FRONT_SELF = 0.06            # 이보다 가까운 값은 로봇 자신(팔 · 몸체)으로 보고 무시 (m)
DETECT_TIMEOUT = 5.0        # 한 방향에서 캔을 기다리는 시간 (s)
DETECT_TURNS = [0.35, -0.70, 0.35]   # 못 찾으면 이만큼(rad) 차례로 돌아보고, 마지막은 원위치
PICK_RETRIES = 1
ALIGN_RETRIES = 1
ARM_FRAME = "link1"
CAN_RADIUS = 0.033          # 검출점(캔 앞 표면) → 캔 중심
APPROACH_TIMEOUT = 40.0
# 2026-11-29 사용자 요청: YOLO 로 캔을 찾으면 '카메라 → 캔 앞면' 거리(뎁스, camera_check 화면에 나오는 값)가
# 이만큼 남을 때까지 다가간다 (예전: 캔 중심이 link1 앞 0.25 m)
CAM_STOP_DIST = 0.20         # m
CAM_STOP_TOL = 0.02          # m
APPROACH_YAW_TOL = math.radians(4.0)
APPROACH_YAW_RESUME = math.radians(8.0)
DET_MAX_AGE = 0.5           # 이보다 오래된 검출은 안 씀 (s)
BACKOFF_DIST = 0.30          # 후진 거리 (m)
BACKOFF_SPEED = 0.08         # m/s
REAR_CLEAR = 0.25            # 라이다 기준 뒤쪽 ±25° 에 이보다 가까운 물체가 있으면 멈춤 (m)
REAR_SELF = 0.15             # 이보다 가까운 값은 로봇 몸체로 보고 무시 (m)
SERVICE_TIMEOUT = {"/arm/look": 40, "/arm/stow": 40, "/grasp/pick": 60,
                   "/bin_aligner/align": 50, "/drop/place": 90}


def spin_until(node, future, timeout=None):
    """future 완료까지 대기. 짧게 끊어 돌려야 Ctrl+C가 바로 먹는다."""
    start = time.monotonic()
    while not future.done():
        rclpy.spin_once(node, timeout_sec=0.1)
        if timeout is not None and time.monotonic() - start > timeout:
            return False
    return True


def spin_for(node, sec):
    end = time.monotonic() + sec
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.05)


def yaw_quat(deg):
    y = math.radians(deg)
    return math.sin(y / 2), math.cos(y / 2)


class Mission(Node):
    def __init__(self, points):
        super().__init__("mission_node")
        self.points = points
        self.nav = ActionClient(self, NavigateToPose, "navigate_to_pose")
        self.cmd_pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.init_pub = self.create_publisher(PoseWithCovarianceStamped, "/initialpose", 10)
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(PoseWithCovarianceStamped, "amcl_pose", self.on_pose, qos)
        self.create_subscription(PointStamped, "/cola/target_point", self.on_target, 10)
        self.create_subscription(Odometry, "/odom", lambda m: setattr(self, "odom", m), 10)
        self.create_subscription(LaserScan, "/scan", lambda m: setattr(self, "scan", m), qos_profile_sensor_data)
        self.odom = None
        self.scan = None
        self.tf = Buffer()
        self.tfl = TransformListener(self.tf, None, spin_thread=True)   # TF 는 별도 노드 · 스레드에서
        self.srv_clients = {}
        self.position = None
        self.dets = []              # [(시각, (x, y, z))] 캔 중심, link1 기준
        self.goal_handle = None

    # ---------------------------------------------------------------- 공통
    def on_pose(self, msg):
        self.position = msg.pose.pose.position

    def on_target(self, msg):
        try:   # 손목 카메라라도 팔이 멈춰 있으면 link1 ↔ 카메라 TF 는 고정 → 최신 값 사용
            tf = self.tf.lookup_transform(ARM_FRAME, msg.header.frame_id, Time())
        except TransformException as e:
            self.get_logger().warn(f"TF 실패 ({msg.header.frame_id} -> {ARM_FRAME}): {e}",
                                   throttle_duration_sec=5.0)
            return
        pt = do_transform_point(msg, tf).point
        yaw = math.atan2(pt.y, pt.x)
        now = time.monotonic()
        self.dets = [d for d in self.dets if now - d[0] < 2.0]   # (시각, link1 기준 캔 중심, 카메라 거리)
        cam_d = msg.point.z if "optical" in msg.header.frame_id else math.sqrt(
            msg.point.x ** 2 + msg.point.y ** 2 + msg.point.z ** 2)   # 카메라 → 캔 앞면 거리
        self.dets.append((now, (pt.x + CAN_RADIUS * math.cos(yaw), pt.y + CAN_RADIUS * math.sin(yaw), pt.z),
                          cam_d))

    def fresh(self, max_age=DET_MAX_AGE):
        now = time.monotonic()
        return [d[1] for d in self.dets if now - d[0] <= max_age]

    def fresh_cam(self, max_age=DET_MAX_AGE):
        now = time.monotonic()
        return [d[2] for d in self.dets if now - d[0] <= max_age]

    def log(self, text):
        print(f"[{time.strftime('%H:%M:%S')}] {text}", flush=True)

    def stop_base(self):
        for _ in range(3):
            self.cmd_pub.publish(Twist())
            spin_for(self, 0.05)

    def call(self, name):
        """Trigger 서비스 호출 → (성공 여부, 메시지)."""
        if name not in self.srv_clients:
            self.srv_clients[name] = self.create_client(Trigger, name)
        cli = self.srv_clients[name]
        if not cli.wait_for_service(timeout_sec=3.0):
            return False, f"{name} 서비스가 없음 (노드 실행 여부 확인)"
        fut = cli.call_async(Trigger.Request())
        if not spin_until(self, fut, SERVICE_TIMEOUT.get(name, 60)):
            return False, f"{name} 응답 시간 초과"
        res = fut.result()
        return res.success, res.message

    # ---------------------------------------------------------------- Nav2
    def set_initial_pose(self, p):
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = "map"
        msg.pose.pose.position.x, msg.pose.pose.position.y = float(p["x"]), float(p["y"])
        msg.pose.pose.orientation.z, msg.pose.pose.orientation.w = yaw_quat(p.get("yaw", 0.0))
        cov = [0.0] * 36
        cov[0] = cov[7] = 0.25 ** 2
        cov[35] = math.radians(10) ** 2
        msg.pose.covariance = cov
        for _ in range(3):
            msg.header.stamp = self.get_clock().now().to_msg()
            self.init_pub.publish(msg)
            spin_for(self, 0.3)

    def nav_to(self, name):
        p = dict(self.points[name])
        back = STAGING_BACK.get(name, 0.0)
        if back:
            y = math.radians(p.get("yaw", 0.0))
            p["x"], p["y"] = p["x"] - back * math.cos(y), p["y"] - back * math.sin(y)
            self.log(f"  {name} 대기점 (웨이포인트 {back:.2f} m 뒤): x {p['x']:.2f}, y {p['y']:.2f}")
        for attempt in range(NAV_RETRIES + 1):
            if attempt:
                self.log("  다시 시도합니다.")
            goal = NavigateToPose.Goal()
            goal.pose.header.frame_id = "map"
            goal.pose.header.stamp = self.get_clock().now().to_msg()
            goal.pose.pose.position.x, goal.pose.pose.position.y = float(p["x"]), float(p["y"])
            goal.pose.pose.orientation.z, goal.pose.pose.orientation.w = yaw_quat(p.get("yaw", 0.0))
            accepted = self.nav.send_goal_async(goal)
            spin_until(self, accepted)
            self.goal_handle = accepted.result()
            if not self.goal_handle.accepted:
                self.log("  Nav2가 목표를 거부했습니다.")
                continue
            result = self.goal_handle.get_result_async()
            spin_until(self, result)
            self.goal_handle = None
            if result.result().status != GoalStatus.STATUS_SUCCEEDED:
                self.log(f"  도착 실패 (status={result.result().status})")
                continue
            spin_for(self, 1.0)          # Nav2 성공 보고를 그대로 믿지 않고 실제 위치(TF)로 확인
            # /amcl_pose 는 0.25 m 움직일 때마다만 갱신돼 멈춘 뒤엔 예전 위치일 수 있음 → TF map→base_footprint 사용
            pos = self.map_position()
            if pos is not None:
                d = math.hypot(pos[0] - p["x"], pos[1] - p["y"])
                if d > ARRIVAL_TOL:
                    self.log(f"  Nav2는 도착이라 했지만 목표에서 {d:.2f} m 떨어짐")
                    continue
            return True, f"{name} 도착"
        return False, f"{name}에 도착하지 못함"

    def map_position(self):
        try:
            t = self.tf.lookup_transform("map", "base_footprint", Time())
            return t.transform.translation.x, t.transform.translation.y
        except TransformException:
            return None

    def cancel_nav(self):
        if self.goal_handle is not None:
            spin_until(self, self.goal_handle.cancel_goal_async(), timeout=3.0)
            self.goal_handle = None

    def turn(self, angle, w=0.4):
        """제자리 회전 (시간 기준 — 캔을 다시 찾기 위한 대략적인 회전)."""
        cmd = Twist()
        cmd.angular.z = math.copysign(w, angle)
        end = time.monotonic() + abs(angle) / w
        while time.monotonic() < end:
            self.cmd_pub.publish(cmd)
            spin_for(self, 0.05)
        self.stop_base()
        spin_for(self, 0.5)

    # ---------------------------------------------------------------- 단계
    def step_init(self):
        # 초기 위치를 먼저 넣어야 Nav2 주행 부분(costmap)이 map→base TF 를 얻어 켜진다 (반대 순서면 서로 기다림)
        self.set_initial_pose(self.points["START"])
        t0 = time.monotonic()
        while self.position is None and time.monotonic() - t0 < 10.0:
            rclpy.spin_once(self, timeout_sec=0.1)
            if self.position is None and time.monotonic() - t0 > 3.0 and int(time.monotonic() - t0) % 3 == 0:
                self.set_initial_pose(self.points["START"])   # AMCL 이 늦게 뜬 경우 다시 보냄
        if self.position is None:
            return False, "AMCL 위치가 잡히지 않음 (라이다 · bringup 확인, RViz 2D Pose Estimate)"
        if not self.nav.wait_for_server(timeout_sec=60.0):
            return False, "Nav2(navigate_to_pose)가 60초 안에 안 켜짐 (nav2.log 확인)"
        # 액션 서버는 bt_navigator 가 켜지기 전에도 보이고, 그때 보낸 목표는 거부된다 → active 까지 대기
        cli = self.create_client(GetState, "/bt_navigator/get_state")
        t0 = time.monotonic()
        while time.monotonic() - t0 < 60.0:
            if cli.wait_for_service(timeout_sec=1.0):
                fut = cli.call_async(GetState.Request())
                if spin_until(self, fut, 2.0) and fut.result().current_state.label == "active":
                    return True, f"초기 위치 설정 · Nav2 준비 완료 ({time.monotonic() - t0:.0f} s 대기)"
            spin_for(self, 0.5)
        return False, "Nav2 주행 부분(bt_navigator)이 60초 안에 active 가 안 됨 (nav2.log 확인)"

    def step_detect(self):
        for turn in [0.0] + DETECT_TURNS:
            if turn:
                self.log(f"  캔이 안 보여서 {math.degrees(turn):+.0f}° 회전")
                self.turn(turn)
            t0 = time.monotonic()
            while time.monotonic() - t0 < DETECT_TIMEOUT:
                spin_for(self, 0.2)
                if len(self.fresh(1.0)) >= 5:      # 1초 안에 5번 이상 보이면 인식 성공
                    x, y, _ = median_point(self.fresh(1.0))
                    return True, f"캔 인식 (link1 앞 {x:.2f} m, 옆 {y:+.2f} m)"
        return False, "캔을 찾지 못함"

    def step_approach(self):
        """캔을 보면서 정면으로 돌고 → 카메라에서 캔까지 CAM_STOP_DIST(0.20 m) 남을 때까지 직진(가까우면 후진)."""
        end = time.monotonic() + APPROACH_TIMEOUT
        rotating, lost_since, good_since = True, None, None
        try:
            while time.monotonic() < end:
                spin_for(self, 0.1)
                pts, cams = self.fresh()[-3:], self.fresh_cam()[-3:]
                if not pts:
                    self.cmd_pub.publish(Twist())          # 안 보이면 멈추고 기다림
                    lost_since = lost_since or time.monotonic()
                    if time.monotonic() - lost_since > 3.0:
                        return False, "접근 중 캔을 놓침"
                    continue
                lost_since = None
                x, y = median_point(pts)[:2]
                cam_d = sorted(cams)[len(cams) // 2]
                yaw_err = math.atan2(y, x)                   # link1 기준 캔 방향 (0 = 정면)
                d_err = cam_d - CAM_STOP_DIST
                if rotating and abs(yaw_err) <= APPROACH_YAW_TOL:
                    rotating = False
                elif not rotating and abs(yaw_err) > APPROACH_YAW_RESUME:
                    rotating = True
                cmd = Twist()
                if rotating:
                    w = max(-0.3, min(0.3, 1.5 * yaw_err))
                    cmd.angular.z = math.copysign(max(0.05, abs(w)), w)
                    good_since = None
                elif abs(d_err) > CAM_STOP_TOL:
                    v = max(-0.04, min(0.05, 0.8 * d_err))
                    cmd.linear.x = math.copysign(max(0.01, abs(v)), v)
                    cmd.angular.z = max(-0.3, min(0.3, 1.5 * yaw_err))
                    good_since = None
                else:
                    good_since = good_since or time.monotonic()
                    if time.monotonic() - good_since > 0.5:       # 0.5초 유지되면 완료
                        return True, (f"접근 완료: 카메라 → 캔 {cam_d:.3f} m (목표 {CAM_STOP_DIST:.2f}), "
                                      f"캔 중심 link1 앞 {x:.3f} m, 옆 {y:+.3f} m")
                self.cmd_pub.publish(cmd)
            return False, "접근 시간 초과"
        finally:
            self.stop_base()

    def rear_min(self):
        """라이다 뒤쪽(180°±25°) 최소 거리, 몸체 반사 제외. 라이다가 없으면 None."""
        sc = self.scan
        if sc is None:
            return None
        best = float("inf")
        for i, r in enumerate(sc.ranges):
            a = math.atan2(math.sin(sc.angle_min + i * sc.angle_increment - math.pi),
                           math.cos(sc.angle_min + i * sc.angle_increment - math.pi))
            if abs(a) <= math.radians(25) and math.isfinite(r) and REAR_SELF < r < best:
                best = r
        return best

    def front_min(self):
        sc = self.scan
        if sc is None:
            return None
        best = float("inf")
        for i, r in enumerate(sc.ranges):
            a = math.atan2(math.sin(sc.angle_min + i * sc.angle_increment), math.cos(sc.angle_min + i * sc.angle_increment))
            if abs(a) <= math.radians(20) and math.isfinite(r) and FRONT_SELF < r < best:
                best = r
        return best

    def creep(self, dist):
        """앞쪽 라이다를 보면서 천천히 직진 (odom 거리). 앞에 물체가 가까우면 멈춤."""
        spin_for(self, 0.3)
        if self.odom is None:
            return "odom 없음 → 직진 생략"
        p0 = self.odom.pose.pose.position
        t0 = time.monotonic()
        cmd = Twist()
        cmd.linear.x = CREEP_SPEED
        try:
            while time.monotonic() - t0 < dist / CREEP_SPEED * 2 + 3:
                p = self.odom.pose.pose.position
                d = math.hypot(p.x - p0.x, p.y - p0.y)
                if d >= dist:
                    return f"{d:.2f} m 더 직진"
                fm = self.front_min()
                if fm is not None and fm < FRONT_CLEAR:
                    return f"앞 {fm:.2f} m 에 물체 → {d:.2f} m 에서 직진 멈춤"
                self.cmd_pub.publish(cmd)
                spin_for(self, 0.05)
            return "직진 시간 초과"
        finally:
            self.stop_base()

    def go_waypoint(self, name):
        ok, msg = self.nav_to(name)
        if ok and CREEP_AFTER.get(name):
            self.log(f"  {name} 대기점에서 앞쪽 라이다 확인하며 {CREEP_AFTER[name]:.2f} m 직진")
            msg = f"{msg}, {self.creep(CREEP_AFTER[name])}"
        return ok, msg

    def step_backoff(self):
        spin_for(self, 0.3)
        if self.odom is None:
            return False, "/odom 이 없음"
        p0 = self.odom.pose.pose.position
        t0 = time.monotonic()
        cmd = Twist()
        cmd.linear.x = -BACKOFF_SPEED
        try:
            while time.monotonic() - t0 < BACKOFF_DIST / BACKOFF_SPEED * 2 + 3:
                p = self.odom.pose.pose.position
                d = math.hypot(p.x - p0.x, p.y - p0.y)
                if d >= BACKOFF_DIST:
                    return True, f"{d:.2f} m 후진"
                rm = self.rear_min()
                if rm is not None and rm < REAR_CLEAR:
                    return True, f"뒤쪽 {rm:.2f} m 에 물체 → {d:.2f} m 에서 후진 멈춤"
                self.cmd_pub.publish(cmd)
                spin_for(self, 0.05)
            return True, "후진 시간 초과 (그대로 진행)"
        finally:
            self.stop_base()

    def step_pick(self):
        for attempt in range(PICK_RETRIES + 1):
            if attempt:
                self.log("  관측 자세로 돌아가 다시 인식 · 접근합니다.")
                for fn in (lambda: self.call("/arm/look"), self.step_detect, self.step_approach):
                    ok, msg = fn()
                    if not ok:
                        return False, msg
            spin_for(self, 1.0)          # 멈춘 뒤 검출이 안정되게
            ok, msg = self.call("/grasp/pick")
            if ok:
                return True, msg
            self.log(f"  집기 실패: {msg}")
        return False, "집기 재시도 모두 실패"

    def step_align(self):
        """라이다 쓰레기통 정렬, 실패하면 Nav2 로 BIN 에 다시 간 뒤 재시도."""
        for attempt in range(ALIGN_RETRIES + 1):
            if attempt:
                self.log("  BIN 으로 다시 이동 후 재정렬합니다.")
                ok, msg = self.nav_to("BIN")
                if not ok:
                    return False, msg
            ok, msg = self.call("/bin_aligner/align")
            if ok:
                return True, msg
            self.log(f"  정렬 실패: {msg}")
        return False, "정렬 재시도 모두 실패"

    def run_step(self, step):
        return {
            "init": self.step_init,
            "go_trash": lambda: self.go_waypoint("TRASH"),
            "look": lambda: self.call("/arm/look"),
            "detect": self.step_detect,
            "approach": self.step_approach,
            "pick": self.step_pick,
            "stow": lambda: self.call("/arm/stow"),
            "backoff": self.step_backoff,
            "go_bin": lambda: self.nav_to("BIN"),
            "align": self.step_align,
            "drop": lambda: self.call("/drop/place"),
            "go_start": lambda: self.nav_to("START"),
        }[step]()

    def safe_stop(self):
        """실패 · 중단 시: 이동 취소, 바퀴 정지, 팔 접기 시도."""
        self.cancel_nav()
        self.stop_base()
        ok, msg = self.call("/arm/stow")
        self.log(f"  안전 정지: 팔 접기 {'완료' if ok else '실패 — ' + msg}")


def load_points():
    if not os.path.exists(WAYPOINTS):
        return None, f"{WAYPOINTS} 가 없습니다. drive.py 로 h/t/b 를 눌러 START/TRASH/BIN 을 기록하세요."
    with open(WAYPOINTS, encoding="utf8") as f:
        pts = {p["name"]: p for p in (yaml.safe_load(f) or [])}
    return pts, ""


def main():
    args = sys.argv[1:]
    if args and args[0] in ("--list", "-l", "help", "-h"):
        print(__doc__)
        for s in dict.fromkeys(STEPS):
            print(f"  {s:9s} {STEP_INFO[s]}")
        return 0
    steps = args or STEPS
    unknown = [s for s in steps if s not in STEP_INFO]
    if unknown:
        print(f"없는 단계: {', '.join(unknown)}  (--list 로 확인)")
        return 2

    points, err = load_points()
    if points is None:
        print(err)
        return 2
    need = {"init": "START", "go_start": "START", "go_trash": "TRASH", "go_bin": "BIN", "align": "BIN"}
    missing = sorted({need[s] for s in steps if s in need} - set(points))
    if missing:
        print(f"{WAYPOINTS} 에 웨이포인트가 없습니다: {', '.join(missing)}")
        return 2

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = Mission(points)
    t_start = time.monotonic()
    code = 0
    try:
        for i, step in enumerate(steps, 1):
            node.log(f"[{i}/{len(steps)}] {step}: {STEP_INFO[step]}")
            t0 = time.monotonic()
            ok, msg = node.run_step(step)
            node.log(f"  {'성공' if ok else '실패'} ({time.monotonic() - t0:.1f} s) {msg}")
            if not ok:
                node.safe_stop()
                code = 1
                break
        else:
            node.log(f"시나리오 완료 ({time.monotonic() - t_start:.0f} s)")
    except KeyboardInterrupt:
        node.log("중단 요청 — 정지합니다.")
        node.safe_stop()
        code = 130
    finally:
        node.destroy_node()
        rclpy.shutdown()
    return code


if __name__ == "__main__":
    sys.exit(main())
