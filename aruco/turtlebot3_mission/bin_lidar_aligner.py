#!/usr/bin/env python3
"""쓰레기통 앞 미세 정렬 — 라이다만 사용 (ArUco · Pi 카메라 없음, Orin 에서 실행)

Nav2 로 BIN 웨이포인트(통 정면 약 0.4~0.6 m 앞, 통을 바라봄)에 도착한 뒤,
라이다(/scan)에서 원형 쓰레기통을 찾아 '통 중심이 로봇 정면 center_dist 거리'가 되게 맞춘다.
원통이라 방향(법선)이 없으므로 '정면으로 돌기 → 거리 맞추기' 만 하면 된다.

  python3 bin_lidar_aligner.py                                    # 서비스 대기
  ros2 service call /bin_aligner/align std_srvs/srv/Trigger       # 정렬 (끝날 때까지 블록)
  ros2 service call /bin_aligner/detect std_srvs/srv/Trigger      # 움직이지 않고 찾기만 (확인용)

출력: /bin/center (geometry_msgs/PoseStamped, base_link 기준 통 중심) — arm_server 가 놓을 위치로 사용
       /bin/marker  (RViz 표시용 원통)

통 찾기: 로봇 몸체 반사(라이다에서 min_range 이내)를 뺀 점 중 정면 ±search_deg, max_dist 이내 점을
         간격 cluster_gap 으로 묶고, 폭이 통 지름에 맞는 덩어리에 반지름 고정 원을 맞춰
         (잔차가 작고) 처음엔 정면에 가까운 것, 정렬 중엔 직전 위치에 가까운 것을 고른다.
주의: Nav2 목표가 끝난 뒤에만 호출 (cmd_vel 충돌). 통 주변 0.3 m 안에 다른 물체가 없게 둘 것.
"""
import math
import threading
import time

import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker


def clip(v, lim):
    return max(-lim, min(lim, v))


def floor_abs(v, lo, hi):
    """|v| 를 [lo, hi] 로 (0 이면 0). 마찰 때문에 너무 작은 속도는 안 움직임."""
    if v == 0.0:
        return 0.0
    return math.copysign(max(lo, min(hi, abs(v))), v)


def fit_circle_fixed_r(pts, r, iters=15):
    """반지름 r 고정 원 맞추기 (가우스-뉴턴). 시작점: 덩어리 중앙점에서 센서 반대쪽으로 r.
    pts 는 센서 원점 기준 [(x, y)]. → (cx, cy, rms 잔차)"""
    mx = sum(p[0] for p in pts) / len(pts)
    my = sum(p[1] for p in pts) / len(pts)
    d = math.hypot(mx, my) or 1e-6
    cx, cy = mx + mx / d * r * 0.7, my + my / d * r * 0.7
    for _ in range(iters):
        jtj = [[0.0, 0.0], [0.0, 0.0]]
        jtr = [0.0, 0.0]
        for x, y in pts:
            dx, dy = cx - x, cy - y
            dist = math.hypot(dx, dy) or 1e-9
            res = dist - r
            jx, jy = dx / dist, dy / dist
            jtj[0][0] += jx * jx
            jtj[0][1] += jx * jy
            jtj[1][1] += jy * jy
            jtr[0] += jx * res
            jtr[1] += jy * res
        jtj[1][0] = jtj[0][1]
        det = jtj[0][0] * jtj[1][1] - jtj[0][1] * jtj[1][0]
        if abs(det) < 1e-12:
            break
        sx = (jtj[1][1] * jtr[0] - jtj[0][1] * jtr[1]) / det
        sy = (-jtj[1][0] * jtr[0] + jtj[0][0] * jtr[1]) / det
        cx -= sx
        cy -= sy
        if math.hypot(sx, sy) < 1e-5:
            break
    rms = math.sqrt(sum((math.hypot(cx - x, cy - y) - r) ** 2 for x, y in pts) / len(pts))
    return cx, cy, rms


def line_rms(pts):
    """직선(총 최소제곱) 맞춤 잔차 — 평평한 벽 조각인지 확인용."""
    n = len(pts)
    mx = sum(p[0] for p in pts) / n
    my = sum(p[1] for p in pts) / n
    sxx = sum((p[0] - mx) ** 2 for p in pts)
    syy = sum((p[1] - my) ** 2 for p in pts)
    sxy = sum((p[0] - mx) * (p[1] - my) for p in pts)
    lam = (sxx + syy) / 2 - math.sqrt(((sxx - syy) / 2) ** 2 + sxy ** 2)   # 작은 고윳값
    return math.sqrt(max(lam, 0.0) / n)


def find_bins(points, radius, gap, min_pts, max_rms, step=0.0, depth_jump=0.06):
    """points: 각도 순서의 [(x, y)] (base_link). → 통 후보 [(cx, cy, rms, n)]

    조건: ① 보이는 폭이 지름에 맞음 ② 반지름 고정 원 잔차 작음 ③ 직선보다 원이 확실히 잘 맞음(곡면)
          ④ 양옆이 뒤로 떨어짐(앞으로 튀어나온 물체, 벽 조각이 아님) — 옆 점이 없거나 depth_jump 이상 멀다
    step: 이웃 점 사이 각도 간격(rad). 덩어리 양 끝 바로 옆 각도가 비었는지 판단할 때 사용
    """
    clusters, cur = [], []
    for p in points:
        if cur and math.hypot(p[0] - cur[-1][0], p[1] - cur[-1][1]) > gap:
            clusters.append(cur)
            cur = []
        cur.append(p)
    if cur:
        clusters.append(cur)
    out = []
    for i, c in enumerate(clusters):
        if len(c) < min_pts:
            continue
        width = math.hypot(c[0][0] - c[-1][0], c[0][1] - c[-1][1])
        if not (0.8 * radius <= width <= 2.3 * radius):
            continue
        # ④ 양옆: 이웃 덩어리 끝점이 각도상 가까우면(바로 옆) 이 덩어리보다 depth_jump 이상 뒤에 있어야 함
        ok = True
        for nb, end in ((clusters[i - 1][-1] if i > 0 else None, c[0]),
                        (clusters[i + 1][0] if i + 1 < len(clusters) else None, c[-1])):
            if nb is None:
                continue
            da = abs(math.atan2(nb[1], nb[0]) - math.atan2(end[1], end[0]))
            if step and da > 4 * step:        # 사이에 빈 각도가 있음 (반사 없음) → 뒤가 비었다고 봄
                continue
            if math.hypot(*nb) < math.hypot(*end) + depth_jump:
                ok = False
        if not ok:
            continue
        cx, cy, rms = fit_circle_fixed_r(c, radius)
        near = min(math.hypot(x, y) for x, y in c)
        if rms > max_rms or math.hypot(cx, cy) <= near:   # 중심은 점들보다 멀어야 함 (볼록한 면)
            continue
        if line_rms(c) < rms + 0.003:                     # ③ 평평함 → 벽 · 상자 면
            continue
        out.append((cx, cy, rms, len(c)))
    return out


class BinLidarAligner(Node):
    def __init__(self):
        super().__init__("bin_aligner")
        p = lambda n, v: self.declare_parameter(n, v).value  # noqa: E731
        self.base_frame = p("base_frame", "base_link")
        self.scan_topic = p("scan_topic", "/scan")
        self.radius = p("bin_radius", 0.095)          # 통 반지름 (m) — 지름 19 cm
        # base_link 원점 ~ 통 중심 목표 거리. 와플 앞면이 약 +0.09 m → 0.23 이면 통 표면이 앞면에서 약 4 cm
        # arm_server 놓기: 통 중심이 link1(base_link 뒤 0.092 m)에서 약 0.32 m → OMX 도달 범위(약 0.35 m) 안
        self.center_dist = p("center_dist", 0.23)
        self.min_range = p("min_range", 0.12)         # 라이다에서 이보다 가까운 점은 로봇 몸체로 보고 버림
        self.max_dist = p("max_dist", 1.2)            # base_link 에서 이 거리 안에서만 찾음
        self.search_deg = p("search_deg", 50.0)       # 정면 ± (도)
        self.cluster_gap = p("cluster_gap", 0.05)
        self.min_pts = p("min_points", 4)
        self.max_rms = p("max_rms", 0.02)
        self.track_jump = p("track_jump", 0.12)       # 정렬 중 직전 위치에서 이보다 멀리 튄 후보는 무시 (m)
        self.dist_tol = p("dist_tol", 0.01)
        self.yaw_tol = math.radians(p("yaw_tol_deg", 3.0))
        self.yaw_resume = math.radians(p("yaw_resume_deg", 8.0))
        self.hold_time = p("hold_time", 0.6)
        self.max_v, self.min_v = p("max_v", 0.05), p("min_v", 0.012)
        self.max_w, self.min_w = p("max_w", 0.3), p("min_w", 0.05)
        self.k_v, self.k_w = p("k_v", 0.8), p("k_w", 1.5)
        self.lost_timeout = p("lost_timeout", 2.0)
        self.total_timeout = p("total_timeout", 40.0)
        # base_link → base_scan (TF 가 없을 때 쓰는 와플파이 URDF 값)
        self.scan_offset = p("scan_offset_xy", [-0.024, 0.0])

        self.tf = Buffer()
        self.tfl = TransformListener(self.tf, self)
        cb = ReentrantCallbackGroup()
        self.cmd_pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.center_pub = self.create_publisher(PoseStamped, "/bin/center", 10)
        self.marker_pub = self.create_publisher(Marker, "/bin/marker", 10)
        self.create_subscription(LaserScan, self.scan_topic, self.on_scan, qos_profile_sensor_data, callback_group=cb)
        self.create_timer(0.05, self.control, callback_group=cb)
        srv_cb = MutuallyExclusiveCallbackGroup()
        self.create_service(Trigger, "/bin_aligner/align", self.srv_align, callback_group=srv_cb)
        self.create_service(Trigger, "/bin_aligner/detect", self.srv_detect, callback_group=srv_cb)

        self.lock = threading.Lock()
        self.bin = None            # (cx, cy, t, stamp) base_link 기준
        self.tracking = None       # 정렬 중 직전 위치 (cx, cy)
        self.active = False
        self.done = threading.Event()
        self.result = (False, "")
        self.get_logger().info(f"ready: 통 반지름 {self.radius} m, 목표 중심 거리 {self.center_dist} m")

    # ------------------------------------------------------------ 라이다
    def scan_pose(self, frame):
        try:
            t = self.tf.lookup_transform(self.base_frame, frame, Time(), timeout=Duration(seconds=0.05))
            q = t.transform.rotation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            return t.transform.translation.x, t.transform.translation.y, yaw
        except TransformException:
            return self.scan_offset[0], self.scan_offset[1], 0.0

    def on_scan(self, m):
        ox, oy, oyaw = self.scan_pose(m.header.frame_id)
        pts = []
        lim = math.radians(self.search_deg)
        for i, r in enumerate(m.ranges):
            if not math.isfinite(r) or r < max(self.min_range, m.range_min) or r > m.range_max:
                continue
            a = m.angle_min + i * m.angle_increment + oyaw
            x, y = ox + r * math.cos(a), oy + r * math.sin(a)
            if abs(math.atan2(y, x)) <= lim and math.hypot(x, y) <= self.max_dist:
                pts.append((math.atan2(y, x), x, y))
        pts.sort()
        cands = find_bins([(x, y) for _, x, y in pts], self.radius, self.cluster_gap, self.min_pts, self.max_rms,
                          step=m.angle_increment)
        with self.lock:
            ref = self.tracking
        if ref is not None:
            cands = [c for c in cands if math.hypot(c[0] - ref[0], c[1] - ref[1]) < self.track_jump]
            best = min(cands, key=lambda c: math.hypot(c[0] - ref[0], c[1] - ref[1]), default=None)
        else:   # 처음: 정면 방향에 가깝고 가까운 것
            best = min(cands, key=lambda c: abs(math.atan2(c[1], c[0])) + 0.5 * math.hypot(c[0], c[1]),
                       default=None)
        if best is None:
            return
        with self.lock:
            self.bin = (best[0], best[1], time.monotonic(), m.header.stamp)
            if self.active:
                self.tracking = (best[0], best[1])
        self.publish_bin(best[0], best[1], m.header.stamp)

    def publish_bin(self, cx, cy, stamp):
        ps = PoseStamped()
        ps.header.frame_id = self.base_frame
        ps.header.stamp = stamp
        ps.pose.position.x, ps.pose.position.y = cx, cy
        ps.pose.orientation.w = 1.0
        self.center_pub.publish(ps)
        mk = Marker()
        mk.header = ps.header
        mk.ns, mk.id, mk.type, mk.action = "bin", 0, Marker.CYLINDER, Marker.ADD
        mk.pose = ps.pose
        mk.pose.position.z = 0.10
        mk.scale.x = mk.scale.y = 2 * self.radius
        mk.scale.z = 0.20
        mk.color.r, mk.color.g, mk.color.b, mk.color.a = 0.1, 0.8, 0.3, 0.6
        mk.lifetime = Duration(seconds=0.5).to_msg()
        self.marker_pub.publish(mk)

    # ------------------------------------------------------------ 서비스
    def srv_detect(self, _req, res):
        t0 = time.monotonic()
        with self.lock:
            self.bin = None
        while time.monotonic() - t0 < 2.0:
            with self.lock:
                b = self.bin
            if b:
                d = math.hypot(b[0], b[1])
                res.success = True
                res.message = (f"통 발견: 중심 x {b[0]:.3f}, y {b[1]:.3f} m (base_link), 거리 {d:.3f} m, "
                               f"방향 {math.degrees(math.atan2(b[1], b[0])):+.1f}°")
                return res
            time.sleep(0.05)
        res.success, res.message = False, "라이다에서 통을 못 찾음 (정면 ±%.0f°, %.1f m 안)" % (self.search_deg, self.max_dist)
        return res

    def srv_align(self, _req, res):
        if self.active:
            res.success, res.message = False, "이미 정렬 중"
            return res
        with self.lock:
            self.bin = None
            self.tracking = None
        self.t0 = time.monotonic()
        self.t_good = None
        self.rotating = True
        self.done.clear()
        self.active = True
        self.get_logger().info("정렬 시작")
        self.done.wait(self.total_timeout + 2.0)
        res.success, res.message = self.result
        return res

    def finish(self, ok, msg):
        self.active = False
        self.cmd_pub.publish(Twist())
        self.result = (ok, msg)
        self.done.set()
        if ok:
            self.get_logger().info(msg)
        else:
            self.get_logger().error(msg)

    # ------------------------------------------------------------ 제어 (20 Hz)
    def control(self):
        if not self.active:
            return
        now = time.monotonic()
        if now - self.t0 > self.total_timeout:
            return self.finish(False, "정렬 시간 초과")
        with self.lock:
            b = self.bin
        if b is None or now - b[2] > 0.3:
            self.cmd_pub.publish(Twist())
            last = b[2] if b else self.t0
            if now - last > self.lost_timeout:
                return self.finish(False, "라이다에서 통을 못 찾음/놓침 (BIN 웨이포인트가 통 정면 0.4~0.6 m 인지 확인)")
            return
        cx, cy = b[0], b[1]
        yaw_err = math.atan2(cy, cx)
        d_err = math.hypot(cx, cy) - self.center_dist

        if self.rotating and abs(yaw_err) <= self.yaw_tol:
            self.rotating = False
        elif not self.rotating and abs(yaw_err) > self.yaw_resume:
            self.rotating = True

        cmd = Twist()
        if self.rotating:
            cmd.angular.z = floor_abs(clip(self.k_w * yaw_err, self.max_w), self.min_w, self.max_w)
            self.t_good = None
        elif abs(d_err) > self.dist_tol:
            cmd.linear.x = floor_abs(clip(self.k_v * d_err, self.max_v), self.min_v, self.max_v)
            cmd.angular.z = clip(self.k_w * yaw_err, self.max_w)
            self.t_good = None
        else:
            self.t_good = self.t_good or now
            if now - self.t_good >= self.hold_time:
                return self.finish(True, f"정렬 완료: 통 중심 {math.hypot(cx, cy):.3f} m, "
                                         f"방향 {math.degrees(yaw_err):+.1f}°")
        self.cmd_pub.publish(cmd)


def main():
    rclpy.init()
    node = BinLidarAligner()
    ex = MultiThreadedExecutor(num_threads=3)
    ex.add_node(node)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.cmd_pub.publish(Twist())
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
