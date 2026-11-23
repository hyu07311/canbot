"""SLAM 자율 탐색: ArUco 마커 = 맵의 끝 (Orin에서 slam_toolbox · marker_mapper 와 함께 실행)

  w : 탐색 시작 / 일시정지 후 다시 시작
  s : 일시정지 (정지)
  q : 지금 끝내기 (지도 · 마커 · 웨이포인트 저장 → 노래)

동작
  1. 라이다로 장애물을 피하며 천천히 돌아다닌다 (slam_nav2/scripts/auto_map.py 의 주행 규칙).
  2. 아직 안 간 마커가 보이면 멈추고, 마커를 비스듬히 보고 있으면 먼저 마커 정면 0.75 m 지점으로
     오도메트리로 이동해 마커를 바라본 뒤, bin_aligner 의 정렬 로직으로 마커 정면 standoff 까지 다가간다.
  3. 정렬이 끝난 곳 = '맵의 끝'. 3초 멈춰 marker_mapper 가 마커 지도 좌표를 기록하게 한 뒤,
     180° 돌아서 다시 탐색한다. (각 마커 앞 = 웨이포인트)
  4. 모든 마커(기본 ID 0~3)의 끝에 도달하면 (또는 q, 시간 제한) 정지 → 지도 · 마커 · 웨이포인트 저장 → 노래.

  python3 aruco_explore.py --ros-args -p map_name:=map -p time_limit:=900.0
노래 파일을 바꾸려면 SONG_FILE=/경로/노래.wav (paplay/aplay 로 재생, 스피커가 연결돼 있어야 소리가 남)
"""
import math
import os
import select
import shutil
import subprocess
import sys
import tempfile
import termios
import threading
import time
import tty
import wave

import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener
import tf2_geometry_msgs  # noqa: F401  (PoseStamped 변환 등록)

from bin_aligner import BinAligner
from marker_geom import quat_z_axis, wrap, yaw_of
from marker_mapper import MARKERS

SLAM_DIR = os.path.expanduser(os.environ.get("SLAM_NAV2", "~/slam_nav2"))
sys.path.insert(0, os.path.join(SLAM_DIR, "scripts"))
from auto_map import STALE_SEC, decide  # noqa: E402  (팀 SLAM 자율 주행 규칙 재사용)


# ---------------------------------------------------------------- 소리
def make_song(path, notes, bpm=150, rate=22050):
    """(음높이 Hz, 박자) 목록 → 16bit mono wav. 0 Hz = 쉼표."""
    frames = bytearray()
    beat = 60.0 / bpm
    for freq, beats in notes:
        n = int(rate * beat * beats)
        for k in range(n):
            t = k / rate
            env = min(1.0, k / (0.01 * rate)) * max(0.0, 1.0 - k / n) ** 0.6   # 짧은 어택, 서서히 감쇠
            v = 0.0 if freq <= 0 else env * (0.6 * math.sin(2 * math.pi * freq * t)
                                             + 0.25 * math.sin(4 * math.pi * freq * t))
            frames += int(max(-1, min(1, v)) * 20000).to_bytes(2, "little", signed=True)
    with wave.open(path, "wb") as w:
        w.setnchannels(1)
        w.setsampwidth(2)
        w.setframerate(rate)
        w.writeframes(bytes(frames))


C5, D5, E5, F5, G5, A5, B5, C6, E6, G6 = 523, 587, 659, 698, 784, 880, 988, 1047, 1319, 1568
FANFARE = [(C5, .5), (E5, .5), (G5, .5), (C6, 1), (0, .25), (G5, .5), (C6, 2), (0, .5),
           (A5, .5), (G5, .5), (F5, .5), (E5, .5), (D5, .5), (E5, .5), (G5, .5), (C6, .5),
           (E6, .75), (D5, .25), (C6, .5), (G6, .5), (C6, 2)]
CHIME = [(G5, .25), (C6, .5)]


def play(notes, wait=False):
    song = os.environ.get("SONG_FILE") if notes is FANFARE else None
    if not song:
        song = os.path.join(tempfile.gettempdir(), f"aruco_explore_{len(notes)}.wav")
        if not os.path.exists(song):
            make_song(song, notes)
    player = shutil.which("paplay") or shutil.which("aplay")
    sys.stdout.write("\a")                     # 터미널 벨도 함께
    sys.stdout.flush()
    if not player:
        return
    p = subprocess.Popen([player, song], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    if wait:
        try:
            p.wait(timeout=30)
        except subprocess.TimeoutExpired:
            p.kill()


# ---------------------------------------------------------------- 탐색 노드
class Explorer(Node):
    def __init__(self):
        super().__init__("aruco_explore")
        p = lambda n, v: self.declare_parameter(n, v).value  # noqa: E731
        self.map_name = p("map_name", "map")
        self.targets = [int(i) for i in str(p("targets", "0,1,2,3")).split(",") if i.strip()]
        self.trigger_dist = p("trigger_dist", 1.6)        # 이 거리 안에 마커가 보이면 접근 시작 (m)
        self.trigger_frames = p("trigger_frames", 5)      # 0.7초 안에 이만큼 보여야 함
        self.hold = p("hold", 3.0)                        # 끝 지점에서 멈춰 기록하는 시간 (s)
        self.max_attempts = p("max_attempts", 3)
        self.retry_cooldown = p("retry_cooldown", 15.0)   # 접근 실패한 마커를 다시 시도하기까지 (s)
        self.time_limit = p("time_limit", 900.0)          # 탐색 시간 제한 (s)
        self.turn_speed = p("turn_speed", 0.5)
        self.pre_dist = p("pre_dist", 0.75)              # 정렬 전에 갈 '마커 정면' 거리 (m)
        self.pre_view_deg = p("pre_view_deg", 20.0)      # 이보다 비스듬하면 정면 지점으로 먼저 이동
        self.pre_speed = p("pre_speed", 0.08)
        self.pre_lateral = p("pre_lateral", 0.06)        # 법선 직선에서 이만큼 벗어나도 정면 지점으로 먼저 이동
        self.tf = Buffer()
        TransformListener(self.tf, self)
        self.obs = {i: [] for i in self.targets}          # (시각, mx, my, nx, ny) odom 기준

        self.cmd = self.create_publisher(Twist, "/cmd_vel", 10)
        self.create_subscription(LaserScan, "scan_fixed", self.scan_cb, qos_profile_sensor_data)
        self.create_subscription(Odometry, "/odom", self.odom_cb, 20)
        self.seen = {i: [] for i in self.targets}         # 최근 인식 시각
        for i in self.targets:
            self.create_subscription(PoseStamped, f"/aruco/{MARKERS[i]['name']}_pose",
                                     lambda m, i=i: self.marker_cb(i, m), 10)
        self.save_cli = self.create_client(Trigger, "/marker_mapper/save")
        self.ranges, self.scan_t, self.yaw, self.pose = None, 0.0, None, None
        self.turn_dir = 0
        self.reached = []                                 # 도달한 마커 (순서)
        self.attempts = {i: 0 for i in self.targets}
        self.failed_at = {i: -1e9 for i in self.targets}
        self.lock = threading.Lock()

    def scan_cb(self, m):
        self.ranges, self.scan_t = list(m.ranges), time.monotonic()

    def odom_cb(self, m):
        self.yaw = yaw_of(m.pose.pose.orientation)
        self.pose = (m.pose.pose.position.x, m.pose.pose.position.y, self.yaw)

    def marker_cb(self, i, m):
        if m.pose.position.z <= self.trigger_dist:        # 카메라 광학 프레임 z = 앞쪽 거리
            with self.lock:
                self.seen[i].append(time.monotonic())
        m.header.stamp = Time().to_msg()
        try:
            po = self.tf.transform(m, "odom", timeout=Duration(seconds=0.05))
        except TransformException:
            return
        nx, ny, _ = quat_z_axis(po.pose.orientation)
        nn = math.hypot(nx, ny)
        if nn > 0.5:
            with self.lock:
                self.obs[i] = [o for o in self.obs[i] if time.monotonic() - o[0] < 1.0]
                self.obs[i].append((time.monotonic(), po.pose.position.x, po.pose.position.y, nx / nn, ny / nn))

    def marker_odom(self, i):
        """최근 1초 평균 마커 위치·법선 (odom). 측정이 5개 미만이면 None."""
        with self.lock:
            o = [x for x in self.obs[i] if time.monotonic() - x[0] < 1.0]
        if len(o) < 5:
            return None
        mx, my, nx, ny = (sum(x[k] for x in o) / len(o) for k in range(1, 5))
        nn = math.hypot(nx, ny)
        return mx, my, nx / nn, ny / nn

    def front_clear(self, deg=25):
        if self.ranges is None:
            return 0.0
        n = len(self.ranges)
        vals = [self.ranges[round(d * n / 360.0) % n] for d in range(-deg, deg + 1)]
        vals = [v for v in vals if math.isfinite(v)]
        return min(vals) if vals else 0.0

    def send(self, v=0.0, w=0.0):
        t = Twist()
        t.linear.x, t.angular.z = float(v), float(w)
        self.cmd.publish(t)

    def stop(self):
        for _ in range(3):
            self.send()
            time.sleep(0.03)

    def candidate(self):
        """접근할 마커: 아직 안 갔고, 최근 0.7초에 trigger_frames 이상 보인 것."""
        now = time.monotonic()
        with self.lock:
            for i in self.targets:
                self.seen[i] = [t for t in self.seen[i] if now - t < 0.7]
            for i in self.targets:
                if (i not in self.reached and len(self.seen[i]) >= self.trigger_frames
                        and self.attempts[i] < self.max_attempts
                        and now - self.failed_at[i] > self.retry_cooldown):
                    return i
        return None

    def explore_step(self):
        if self.ranges is None or time.monotonic() - self.scan_t > STALE_SEC:
            self.send()
            return
        v, w, self.turn_dir = decide(self.ranges, self.turn_dir)
        self.send(v, w)


class KeyReader:
    """터미널에서 키 하나씩 읽기 (엔터 없이)."""

    def __init__(self):
        self.tty = sys.stdin.isatty()
        if self.tty:
            self.old = termios.tcgetattr(sys.stdin)
            tty.setcbreak(sys.stdin.fileno())

    def get(self):
        if self.tty and select.select([sys.stdin], [], [], 0)[0]:
            return sys.stdin.read(1).lower()
        return None

    def restore(self):
        if self.tty:
            termios.tcsetattr(sys.stdin, termios.TCSADRAIN, self.old)


def log(text):
    print(f"[{time.strftime('%H:%M:%S')}] {text}", flush=True)


def run(node, aligners, keys):
    def sleep(sec, check_keys=True):
        """sec 동안 대기. q 를 누르면 True."""
        end = time.monotonic() + sec
        while time.monotonic() < end:
            k = keys.get() if check_keys else None
            if k == "q":
                return True
            if k == "s":
                return "pause"
            time.sleep(0.05)
        return False

    def turn(angle):
        """오도메트리로 제자리 회전. q/s 로 중단 가능."""
        while node.yaw is None:
            time.sleep(0.05)
        start, last, turned = node.yaw, node.yaw, 0.0
        t0 = time.monotonic()
        while abs(turned) < abs(angle) - math.radians(5) and time.monotonic() - t0 < 20:
            if keys.get() in ("q", "s"):
                break
            node.send(0.0, math.copysign(node.turn_speed, angle))
            time.sleep(0.05)
            turned += wrap(node.yaw - last)
            last = node.yaw
        node.stop()
        return wrap(node.yaw - start)

    log("준비 완료. [w] 탐색 시작   [s] 일시정지   [q] 끝내고 저장")
    if not keys.tty:
        log("터미널 입력이 아니라서 바로 시작합니다.")
    running = not keys.tty
    t_run = 0.0                       # 실제로 탐색한 누적 시간
    last = time.monotonic()
    while rclpy.ok():
        k = keys.get()
        if k == "q":
            break
        if k == "w" and not running:
            running = True
            log(f"탐색 시작 — 목표 마커 {node.targets}, 도달 {node.reached}")
        if k == "s" and running:
            running = False
            node.stop()
            log("일시정지 ([w] 로 다시 시작)")
        now = time.monotonic()
        if running:
            t_run += now - last
        last = now
        if not running:
            time.sleep(0.05)
            continue
        if t_run > node.time_limit:
            log(f"시간 제한 {node.time_limit:.0f} s 도달")
            break

        i = node.candidate()
        if i is None:
            node.explore_step()
            time.sleep(0.1)
            continue

        # ---- 마커 접근 (bin_aligner 정렬 로직)
        name = MARKERS[i]["name"]
        node.stop()
        node.attempts[i] += 1
        log(f"ID {i} ({name}) 발견 → 마커 앞으로 접근 ({node.attempts[i]}/{node.max_attempts}회째)")
        pre = pre_approach(node, i, keys)
        if pre in ("q", "s"):
            node.stop()
            if pre == "q":
                break
            running = False
            log("일시정지 ([w] 로 다시 시작)")
            continue
        if pre is not True:
            node.failed_at[i] = time.monotonic()
            log(f"  정면 이동 실패: {pre} → 돌아서 탐색 계속")
            turn(math.radians(90))
            continue
        al = aligners[i]
        al.start()
        stop_req = None
        while not al.done.is_set():
            k = keys.get()
            if k in ("q", "s"):
                stop_req = k
                al.finish(False, "사용자 중단")
                break
            time.sleep(0.05)
        node.stop()
        ok, msg = al.result
        if stop_req == "q":
            break
        if stop_req == "s":
            running = False
            log("일시정지 ([w] 로 다시 시작)")
            continue
        if not ok:
            node.failed_at[i] = time.monotonic()
            log(f"  접근 실패: {msg} → 돌아서 탐색 계속")
            turn(math.radians(90))
            continue

        # ---- 맵의 끝 도달
        log(f"  ★ 맵의 끝 도달: ID {i} ({name}) — {msg}. {node.hold:.0f}초 멈춰 기록합니다.")
        play(CHIME)
        r = sleep(node.hold)
        node.reached.append(i)
        left = [t for t in node.targets if t not in node.reached]
        log(f"  도달 {len(node.reached)}/{len(node.targets)}: {node.reached}" + (f", 남음 {left}" if left else ""))
        if r is True:
            break
        if not left:
            log("모든 마커(맵의 끝)에 도달했습니다.")
            break
        if r == "pause":
            running = False
            log("일시정지 ([w] 로 다시 시작)")
            continue
        log("  180° 돌아서 탐색 계속")
        turn(math.pi)
    node.stop()


def pre_approach(node, i, keys):
    """마커를 비스듬히 보면 마커 정면 pre_dist 지점으로 이동(오도메트리) 후 마커를 바라본다.
    True / 실패 사유 문자열 / 'q'·'s'(사용자 중단)."""
    m, t0 = None, time.monotonic()
    while m is None and time.monotonic() - t0 < 2.5:  # 멈춘 상태에서 측정 모으기
        time.sleep(0.5)
        m = node.marker_odom(i)
    if m is None or node.pose is None:
        return "마커 위치를 못 구함"
    mx, my, nx, ny = m

    def rotate_to(heading):
        t0 = time.monotonic()
        while time.monotonic() - t0 < 15:
            k = keys.get()
            if k in ("q", "s"):
                return k
            err = wrap(heading - node.pose[2])
            if abs(err) < math.radians(3):
                break
            node.send(0.0, max(-node.turn_speed, min(node.turn_speed, 1.5 * err)))
            time.sleep(0.05)
        node.stop()
        return True

    x, y, _ = node.pose
    dx, dy = x - mx, y - my
    dist = math.hypot(dx, dy)
    view = math.degrees(math.acos(max(-1.0, min(1.0, (dx * nx + dy * ny) / max(dist, 1e-6)))))
    lateral = abs(dx * ny - dy * nx)                  # 마커 법선 직선에서 좌우로 벗어난 거리
    if view > node.pre_view_deg or lateral > node.pre_lateral:
        px, py = mx + nx * node.pre_dist, my + ny * node.pre_dist
        log(f"  비스듬함({view:.0f}°, 좌우 {lateral:.2f} m) → 마커 정면 {node.pre_dist:.2f} m 지점으로 먼저 이동")
        r = rotate_to(math.atan2(py - y, px - x))
        if r is not True:
            return r
        t0 = time.monotonic()
        limit = 3 * math.hypot(px - x, py - y) / node.pre_speed + 10
        while True:
            k = keys.get()
            if k in ("q", "s"):
                node.stop()
                return k
            x, y, yaw = node.pose
            d = math.hypot(px - x, py - y)
            if d < 0.04:
                break
            if time.monotonic() - t0 > limit:
                node.stop()
                return "정면 지점 이동 시간 초과"
            if node.front_clear() < 0.25:
                node.stop()
                return "앞에 장애물"
            herr = wrap(math.atan2(py - y, px - x) - yaw)
            if abs(herr) > math.radians(60):          # 지나쳤거나 크게 틀어짐 → 그 자리에서 마무리
                break
            node.send(min(node.pre_speed, 0.6 * d + 0.02), 1.5 * herr)
            time.sleep(0.05)
        node.stop()
    x, y, _ = node.pose
    return rotate_to(math.atan2(my - y, mx - x))      # 마커 바라보기 → 이후 bin_aligner


def finish(node):
    log("탐색 종료 → 저장합니다.")
    if node.save_cli.wait_for_service(timeout_sec=3.0):
        fut = node.save_cli.call_async(Trigger.Request())
        t0 = time.monotonic()
        while not fut.done() and time.monotonic() - t0 < 10:
            time.sleep(0.05)
        if fut.done():
            log(f"  마커·웨이포인트: {fut.result().message}")
    else:
        log("  /marker_mapper/save 없음 (marker_mapper 실행 확인)")
    save_map = os.path.join(SLAM_DIR, "save_map.sh")
    r = subprocess.run([save_map, node.map_name], capture_output=True, text=True, timeout=60)
    log(f"  지도: {os.path.join(SLAM_DIR, 'maps', node.map_name)}.yaml "
        + ("저장 완료" if r.returncode == 0 else f"저장 실패\n{r.stdout[-500:]}{r.stderr[-500:]}"))
    wfile = os.path.join(SLAM_DIR, "waypoints.yaml")
    if os.path.exists(wfile):
        print(open(wfile, encoding="utf8").read(), flush=True)
    log("♪ 맵핑 끝!")
    play(FANFARE, wait=True)


def main():
    rclpy.init()
    node = Explorer()
    aligners = {}
    for i in node.targets:
        name = MARKERS[i]["name"]
        aligners[i] = BinAligner(f"explore_align_{name}", {
            "pose_topic": f"/aruco/{name}_pose", "service": f"/aruco_explore/align_{name}",
            "standoff": 0.35, "advance": 0.0, "max_v": 0.08, "total_timeout": 60.0,
            "lost_timeout": 3.0, "pos_tol": 0.04, "lat_tol": 0.05, "yaw_tol_deg": 5.0,
            "max_retries": 5})
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(node)
    for a in aligners.values():
        ex.add_node(a)
    threading.Thread(target=ex.spin, daemon=True).start()
    keys = KeyReader()
    try:
        run(node, aligners, keys)
        if rclpy.ok():                 # Ctrl+C 로 끊은 경우는 저장·노래 없이 종료 (marker_mapper 는 자체 저장)
            node.stop()
            finish(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        keys.restore()
        for a in aligners.values():
            a.active = False
        try:
            node.stop()
        except Exception:  # noqa: BLE001
            pass
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
