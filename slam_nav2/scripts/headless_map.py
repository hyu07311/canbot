#!/usr/bin/env python3
"""화면 · 인터넷 없이 키보드만으로 SLAM 자율 탐색 맵핑 (Orin, 부팅 시 systemd 로 자동 실행)

Orin 에 꽂힌 USB 키보드를 직접 읽는다 (터미널 · 로그인 불필요).

  w : (대기 중) 전체 시작 → 라파 카메라 · ArUco, 바퀴 · 팔 bringup, 라이다, SLAM, Nav2, 마커 기록,
      팔 기본 자세, 자율 탐색까지 차례로 켜고 바로 탐색 시작
      (탐색 중 일시정지 상태) 다시 출발
  s : 일시정지 (로봇 정지)
  q : 지금 끝내고 저장 → 전부 정상 종료 (팔은 접힌 자세로 옮긴 뒤 토크 꺼짐)
  x : 비상 중단 — 저장 없이 즉시 정지 후 전부 종료

지도에서 더 갈 곳(아는 곳과 모르는 곳의 경계)이 없으면 = 맵핑 완료 → 자동 저장 → 전부 종료 → 다시 대기.
ArUco 마커는 '맵의 끝' 표시 (그 앞까지 가서 위치를 기록하고, 그 뒤쪽은 탐색하지 않음).
결과: ~/slam_nav2/maps/map.yaml/.pgm, maps/map_markers.yaml, waypoints.yaml (이전 것은 .bak)
로그: ~/slam_nav2/logs/<날짜_시각>/ (headless.log = 진행 상황)

키보드 LED 로 상태 표시 (LED 가 있는 키보드만)
  Num 켜짐           대기 중 (w 누르면 시작)
  Num+Caps 빠른 깜빡  켜는 중
  Caps 켜짐          탐색 중
  Caps 느린 깜빡      일시정지
  Scroll 깜빡         저장 · 종료 중
  셋 다 켜짐 (10초)   완료 (저장 성공)
  셋 다 빠른 깜빡(10초) 오류 → 로그 확인
"""
import fcntl
import glob
import os
import select
import signal
import struct
import subprocess
import sys
import threading
import time

import rclpy
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

HOME = os.path.expanduser("~")
SLAM_DIR = os.path.join(HOME, "slam_nav2")
ARUCO_DIR = os.environ.get("ARUCO_DIR", os.path.join(HOME, "turtlebot", "aruco", "turtlebot3_aruco"))
PI = os.environ.get("PI_HOST", "turtlebot@192.168.10.1")
MAP_NAME = os.environ.get("MAP_NAME", "map")

LINK_IFACE = os.environ.get("ROS_LINK_IFACE", "enP8p1s0")
LINK_MODE = os.environ.get("ROS_LINK_MODE", "wired")   # env.sh 가 고른 DDS 모드 (wired / local)


def desktop_active():
    """x11/wayland 로그인 세션이 활성이면 True (그땐 키 입력이 데스크톱에도 같이 들어감)."""
    try:
        out = subprocess.run(["loginctl", "list-sessions", "--no-legend"], capture_output=True, text=True,
                             timeout=3).stdout
        for sid in (line.split()[0] for line in out.splitlines() if line.strip()):
            info = subprocess.run(["loginctl", "show-session", sid, "-p", "Type", "-p", "Active"],
                                  capture_output=True, text=True, timeout=3).stdout
            if "Active=yes" in info and ("Type=x11" in info or "Type=wayland" in info):
                return True
    except Exception:  # noqa: BLE001
        pass
    return False


def link_up():
    r = subprocess.run(["ip", "-4", "-o", "addr", "show", "dev", LINK_IFACE], capture_output=True, text=True)
    return "inet" in r.stdout


EV_SYN, EV_KEY, EV_LED = 0, 1, 0x11
KEYS = {17: "w", 31: "s", 16: "q", 45: "x"}
LED_NUM, LED_CAPS, LED_SCROLL = 0, 1, 2
EVENT = struct.Struct("llHHi")
EVIOCGRAB = 0x40044590

LOG_DIR = os.path.join(SLAM_DIR, "logs", time.strftime("%Y%m%d_%H%M%S"))
os.makedirs(LOG_DIR, exist_ok=True)
_logf = open(os.path.join(LOG_DIR, "headless.log"), "a", encoding="utf8")


def log(text):
    line = f"[{time.strftime('%H:%M:%S')}] {text}"
    print(line, flush=True)
    _logf.write(line + "\n")
    _logf.flush()


# ---------------------------------------------------------------- 키보드 (evdev 직접 읽기)
class Keyboards:
    def __init__(self):
        self.devs = {}           # 경로 → fd
        self.tty = sys.stdin.isatty()
        self.last_scan = 0.0

    def scan(self):
        """키보드 연결/분리 확인 (무선 동글을 나중에 꽂아도 인식)."""
        if time.monotonic() - self.last_scan < 3.0:
            return
        self.last_scan = time.monotonic()
        paths = set(glob.glob("/dev/input/by-id/*-event-kbd"))
        for p in list(self.devs):
            if p not in paths:
                os.close(self.devs.pop(p))
                log(f"키보드 분리: {os.path.basename(p)}")
        for p in paths - set(self.devs):
            try:
                fd = os.open(p, os.O_RDWR | os.O_NONBLOCK)
            except OSError as e:
                log(f"키보드 열기 실패 {os.path.basename(p)}: {e} (input 그룹 권한 확인)")
                continue
            if not desktop_active():                    # 모니터로 데스크톱 쓰는 중이면 키보드를 뺏지 않음
                try:
                    fcntl.ioctl(fd, EVIOCGRAB, 1)      # 다른 곳(로그인 화면 등)에 입력되지 않게
                except OSError:
                    pass
            self.devs[p] = fd
            log(f"키보드 연결: {os.path.basename(p)}")

    def read(self, timeout=0.1):
        self.scan()
        fds = list(self.devs.values()) + ([sys.stdin.fileno()] if self.tty else [])
        if not fds:
            time.sleep(timeout)
            return []
        r, _, _ = select.select(fds, [], [], timeout)
        keys = []
        for fd in r:
            if self.tty and fd == sys.stdin.fileno():        # 터미널에서 실행할 때 (엔터 필요)
                keys += [c for c in sys.stdin.readline().strip().lower() if c in "wsqx"]
                continue
            try:
                data = os.read(fd, EVENT.size * 64)
            except OSError:
                continue
            for k in range(0, len(data) - EVENT.size + 1, EVENT.size):
                _, _, typ, code, value = EVENT.unpack_from(data, k)
                if typ == EV_KEY and value == 1 and code in KEYS:
                    keys.append(KEYS[code])
        return keys

    def leds(self, num, caps, scroll):
        for fd in self.devs.values():
            try:
                for code, on in ((LED_NUM, num), (LED_CAPS, caps), (LED_SCROLL, scroll)):
                    os.write(fd, EVENT.pack(0, 0, EV_LED, code, int(on)))
                os.write(fd, EVENT.pack(0, 0, EV_SYN, 0, 0))
            except OSError:
                pass


class LedThread(threading.Thread):
    PATTERNS = {  # (켜짐 LED, 깜빡 주기 s 또는 0)
        "idle": ((1, 0, 0), 0), "starting": ((1, 1, 0), 0.25), "exploring": ((0, 1, 0), 0),
        "paused": ((0, 1, 0), 1.0), "stopping": ((0, 0, 1), 0.3), "done": ((1, 1, 1), 0),
        "error": ((1, 1, 1), 0.15)}

    def __init__(self, kb):
        super().__init__(daemon=True)
        self.kb, self.state, self.until, self.after = kb, "idle", None, "idle"

    def set(self, state, hold=None):
        self.state, self.until = state, (time.monotonic() + hold if hold else None)

    def run(self):
        while True:
            if self.until and time.monotonic() > self.until:
                self.state, self.until = self.after, None
            leds, period = self.PATTERNS[self.state]
            on = True if not period else int(time.monotonic() / period) % 2 == 0
            self.kb.leds(*(v if on else 0 for v in leds))
            time.sleep(0.1)


# ---------------------------------------------------------------- 프로세스 관리
class Proc:
    def __init__(self, name, cmd, cwd=None):
        self.name = name
        self.out = open(os.path.join(LOG_DIR, f"{name}.log"), "a")
        self.p = subprocess.Popen(cmd, cwd=cwd, stdin=subprocess.DEVNULL, stdout=self.out,
                                  stderr=subprocess.STDOUT, start_new_session=True)
        log(f"  {name} 시작 (pid {self.p.pid})")

    def alive(self):
        return self.p.poll() is None

    KNOWN_ERRORS = {
        "Not connected manipulator": "팔 모터가 안 잡힘 → 배터리 스위치 켜고 OpenCR RESET 누른 뒤 다시 w",
        "Not connected wheel": "바퀴 모터가 안 잡힘 → 배터리 스위치 켜고 OpenCR RESET 누른 뒤 다시 w",
        "Failed to open port": "OpenCR 포트 열기 실패 → OpenCR USB 연결 확인",
    }

    def known_error(self):
        """로그에서 원인이 뻔한 오류를 찾으면 사람이 읽을 안내문을 돌려준다."""
        try:
            with open(self.out.name, encoding="utf8", errors="replace") as f:
                text = f.read()
        except OSError:
            return None
        for pat, hint in self.KNOWN_ERRORS.items():
            if pat in text:
                return f"{self.name}: {hint}"
        return None

    def stop(self, timeout=15.0):
        if self.alive():
            for sig, t in ((signal.SIGINT, timeout), (signal.SIGTERM, 5.0), (signal.SIGKILL, 2.0)):
                try:
                    os.killpg(self.p.pid, sig)
                except ProcessLookupError:
                    break
                try:
                    self.p.wait(t)
                    break
                except subprocess.TimeoutExpired:
                    log(f"  {self.name}: {sig.name} 후에도 살아 있음")
        log(f"  {self.name} 종료 (code {self.p.returncode})")
        self.out.close()


def ssh_pi(cmd, timeout=20):
    r = subprocess.run(["ssh", "-o", "BatchMode=yes", "-o", "ConnectTimeout=5", PI, cmd],
                       capture_output=True, text=True, timeout=timeout)
    return r.returncode == 0, (r.stdout + r.stderr).strip()


class Watch:
    """토픽 수신 확인용 (bringup · 라이다 · SLAM 준비 대기)."""

    def __init__(self):
        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)   # 종료 신호는 직접 처리
        self.node = rclpy.create_node("headless_map")
        self.t = {}
        self.node.create_subscription(Odometry, "/odom", lambda _m: self.t.__setitem__("odom", time.monotonic()), 10)
        self.node.create_subscription(LaserScan, "/scan", lambda _m: self.t.__setitem__("scan", time.monotonic()),
                                      qos_profile_sensor_data)
        q = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.node.create_subscription(OccupancyGrid, "/map", lambda _m: self.t.__setitem__("map", time.monotonic()), q)
        self.key_pub = self.node.create_publisher(String, "/aruco_explore/key", 10)
        ex = SingleThreadedExecutor()
        ex.add_node(self.node)
        threading.Thread(target=ex.spin, daemon=True).start()

    def wait(self, name, timeout, since):
        t0 = time.monotonic()
        while time.monotonic() - t0 < timeout:
            if self.t.get(name, 0) > since:
                return True
            time.sleep(0.2)
        return False

    def key(self, k):
        self.key_pub.publish(String(data=k))


# ---------------------------------------------------------------- 메인
class Headless:
    def __init__(self):
        self.kb = Keyboards()
        self.led = LedThread(self.kb)
        self.led.start()
        self.watch = Watch()
        self.procs = []
        self.explorer = None
        self.paused = False

    def start_all(self):
        """전체 시작. 중간에 q/x 를 누르면 중단. 성공하면 True."""
        self.led.set("starting")
        t0 = time.monotonic()
        log("=== 시작 ===")

        def step_wait(name, timeout):
            end = time.monotonic() + timeout
            while time.monotonic() < end:
                if self.watch.wait(name, 0.3, t0):
                    return True
                for p in self.procs:
                    hint = p.known_error()
                    if hint:
                        raise RuntimeError(hint)
                if any(k in ("q", "x") for k in self.kb.read(0)):
                    raise KeyboardInterrupt
                if any(not p.alive() for p in self.procs):
                    dead = [p.name for p in self.procs if not p.alive()]
                    raise RuntimeError(f"{', '.join(dead)} 이(가) 종료됨 (로그 확인)")
            raise RuntimeError(f"/{name} 이(가) {timeout:.0f}초 안에 안 나옴")

        link_now = "wired" if link_up() else "local"
        if link_now != LINK_MODE:
            # 켜질 때와 케이블 상태가 다름 → DDS 설정을 다시 고르려고 종료 (systemd 가 5초 뒤 재시작)
            log(f"라파 유선 상태 바뀜 ({LINK_MODE} → {link_now}) → DDS 다시 설정하려고 재시작. 5~35초 뒤 w 를 다시 누르세요")
            raise SystemExit(3)
        if LINK_MODE != "wired":
            raise RuntimeError(f"라파 유선({LINK_IFACE}) 연결 없음 → 랜선 · 라파 전원 확인")
        log("1/7 라파: Pi 카메라 + ArUco 인식")
        ok, out = ssh_pi("~/turtlebot/pi_tools/start_camera.sh && sleep 4 && ~/turtlebot/pi_tools/start_aruco.sh", 40)
        log(f"  {out}")
        if not ok:
            raise RuntimeError("라파 접속/실행 실패 (유선 연결 · 라파 전원 확인)")
        log("2/7 바퀴 · 팔 bringup (OpenCR)")
        self.procs.append(Proc("bringup", ["bash", "-c", f"source {SLAM_DIR}/env.sh && exec ros2 launch "
                                           "turtlebot3_manipulation_bringup base.launch.py"]))
        step_wait("odom", 40)
        log("3/7 라이다 (LDS-03)")
        self.procs.append(Proc("lidar", [f"{SLAM_DIR}/lidar.sh"]))
        step_wait("scan", 30)
        log("4/7 SLAM (slam_toolbox)")
        self.procs.append(Proc("slam", [f"{SLAM_DIR}/slam.sh"]))
        step_wait("map", 40)
        log("5/7 Nav2 (맵핑용, 느린 속도)")
        self.procs.append(Proc("nav2", [f"{SLAM_DIR}/nav2_slam.sh"]))
        time.sleep(8)
        log("6/7 마커 기록 (marker_mapper, 지금 위치 = START)")
        self.procs.append(Proc("marker_mapper", ["bash", "-c", f"source {SLAM_DIR}/env.sh && exec python3 "
                                                 f"marker_mapper.py --ros-args -p map_name:={MAP_NAME}"],
                               cwd=ARUCO_DIR))
        time.sleep(3)
        log("7/7 팔 기본 자세 → 자율 탐색 시작")
        self.explorer = Proc("aruco_explore", ["bash", "-c", f"source {SLAM_DIR}/env.sh && exec python3 "
                                               f"aruco_explore.py --ros-args -p map_name:={MAP_NAME}"],
                             cwd=ARUCO_DIR)
        self.paused = False
        self.led.set("exploring")
        log(f"=== 탐색 중 ({time.monotonic() - t0:.0f} s 걸려 시작) — s 일시정지, q 끝내고 저장, x 비상 중단 ===")

    def stop_all(self, ok):
        self.led.set("stopping")
        log("=== 종료: 전부 정상 종료 (팔은 접힌 자세 → 토크 꺼짐) ===")
        if self.explorer:
            self.explorer.stop(timeout=60)
            self.explorer = None
        for p in reversed(self.procs):
            p.stop(timeout=25 if p.name == "bringup" else 15)
        self.procs = []
        good, out = ssh_pi("pkill -f '[a]ruco_node.py'; pkill -f '[c]amera_ros/camera_node'; true")
        log(f"  라파 카메라 · ArUco 종료 {'완료' if good else '실패: ' + out}")
        self.led.after = "idle"
        self.led.set("done" if ok else "error", hold=10)
        log("=== 대기 중: w 를 누르면 다시 시작 ===")

    def map_saved_since(self, t):
        f = os.path.join(SLAM_DIR, "maps", f"{MAP_NAME}.yaml")
        return os.path.exists(f) and os.path.getmtime(f) > t

    def run(self):
        log(f"대기 중: w 를 누르면 시작 (DDS {LINK_MODE}, 로그 {LOG_DIR})")
        while True:
            keys = self.kb.read(0.1)
            if self.explorer is None:
                if "w" in keys:
                    self.t_start = time.time()
                    try:
                        self.start_all()
                    except KeyboardInterrupt:
                        log("시작 중 중단 요청")
                        self.stop_all(False)
                    except Exception as e:  # noqa: BLE001
                        log(f"시작 실패: {e}")
                        self.stop_all(False)
                continue
            for k in keys:
                if k == "x":
                    log("x: 비상 중단 (저장 안 함)")
                    self.explorer.stop(timeout=3)
                    self.explorer = None
                    self.stop_all(False)
                    break
                if k in ("w", "s", "q"):
                    log({"w": "w: 다시 출발", "s": "s: 일시정지", "q": "q: 끝내고 저장"}[k])
                    self.watch.key(k)
                    if k == "s":
                        self.paused = True
                        self.led.set("paused")
                    elif k == "w":
                        self.paused = False
                        self.led.set("exploring")
                    else:
                        self.led.set("stopping")
            if self.explorer and not self.explorer.alive():
                ok = self.explorer.p.returncode == 0 and self.map_saved_since(self.t_start)
                log(f"탐색 끝 — 지도 저장 {'성공' if ok else '실패 (aruco_explore.log 확인)'}")
                self.stop_all(ok)


def main():
    h = Headless()

    def on_term(*_):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, on_term)
    try:
        h.run()
    except KeyboardInterrupt:
        log("headless_map 종료 요청")
        if h.explorer or h.procs:
            h.stop_all(False)
    return 0


if __name__ == "__main__":
    sys.exit(main())
