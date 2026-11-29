#!/usr/bin/env python3
"""키보드 운전 + 웨이포인트 기록 + 지도 저장 (맵핑 · 웨이포인트 찍기용, 이 터미널에서 실행)

  python3 ~/slam_nav2/scripts/drive.py            (map_drive.sh / nav_drive.sh 가 자동으로 실행)

운전 (누르면 그 속도로 계속 감 — 꾹 누를 필요 없음)
  w / x   : 전진 / 후진  (여러 번 눌러도 속도는 그대로 — 일정한 속도가 맵핑에 좋음)
  a / d   : 왼쪽 / 오른쪽 회전 (일정한 속도, 전진 중이면 곡선 주행)
  s, 스페이스 : 정지
  1 2 3   : 속도 단계 (느림 / 보통 / 빠름) — 기본 2
웨이포인트 (로봇을 원하는 위치 · 방향에 세운 뒤)
  h : START (출발점)    t : TRASH (쓰레기 집는 곳)    b : BIN (쓰레기통 앞)
  p : 지금 위치 보기
지도
  m : 지금까지의 지도를 maps/map.yaml 로 저장 (맵핑 중일 때)
  q : 끝내기 (정지)

웨이포인트는 지도(map) 좌표로 ~/slam_nav2/waypoints.yaml 에 저장된다 (같은 이름은 덮어씀, 이전 파일은 .bak).
맵핑 중에 찍어도 저장한 지도와 좌표가 같다.
TRASH: 캔이 팔 앞 약 0.3~0.6 m 에 보이도록, 캔을 바라보는 방향으로 세운다.
BIN  : 쓰레기통 정면 약 0.4~0.6 m 앞, 통을 바라보는 방향으로 세운다 (도착 후 라이다로 다가가 정렬).
"""
import math
import os
import select
import shutil
import subprocess
import sys
import termios
import time
import tty

import rclpy
import yaml
from geometry_msgs.msg import Twist
from rclpy.duration import Duration
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener

SLAM_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
WP_FILE = os.path.join(SLAM_DIR, "waypoints.yaml")
WP_KEYS = {"h": "START", "t": "TRASH", "b": "BIN"}

# 와플파이 최대 0.26 m/s, 1.82 rad/s. 팔이 위에 있어 급가속은 피함
# [2026-11-26] 누를 때마다 빨라지던 방식 → 단계별 고정 속도. 회전은 SLAM 이 약해서 느리게
LEVELS = {"1": (0.10, 0.35), "2": (0.15, 0.5), "3": (0.22, 0.7)}   # (직진 m/s, 회전 rad/s)
STEPS = 1                 # w/x/a/d 는 한 번 누르면 그 단계 속도로 고정 (여러 번 눌러도 그대로)
ACC_V, ACC_W = 0.5, 2.5   # 가속 제한 (m/s², rad/s²)
RATE = 20.0

HELP = ("w/x 전진·후진  a/d 회전  s·스페이스 정지  1/2/3 속도단계 | "
        "h START  t TRASH  b BIN  p 위치 | m 지도저장  q 끝")


def load_wp():
    if not os.path.exists(WP_FILE):
        return []
    with open(WP_FILE, encoding="utf8") as f:
        return yaml.safe_load(f) or []


def save_wp(name, x, y, yaw_deg):
    pts = [p for p in load_wp() if p.get("name") != name]
    pts.append({"name": name, "x": round(x, 3), "y": round(y, 3), "yaw": round(yaw_deg, 1)})
    order = {"START": 0, "TRASH": 1, "BIN": 2}
    pts.sort(key=lambda p: order.get(p.get("name"), 9))
    if os.path.exists(WP_FILE):
        shutil.copy(WP_FILE, WP_FILE + ".bak")
    with open(WP_FILE, "w", encoding="utf8") as f:
        f.write("# drive.py 로 기록 (map 좌표, yaw 는 도). START 출발점 / TRASH 쓰레기 집는 곳 / BIN 쓰레기통 앞\n")
        for p in pts:
            f.write("- {" + ", ".join(f"{k}: {v}" for k, v in p.items()) + "}\n")


def ramp(cur, target, step):
    return cur + max(-step, min(step, target - cur))


class Drive:
    def __init__(self):
        rclpy.init()
        self.node = rclpy.create_node("drive_teleop")
        self.pub = self.node.create_publisher(Twist, "/cmd_vel", 10)
        self.tf = Buffer()
        self.tfl = TransformListener(self.tf, self.node, spin_thread=True)
        self.level = "2"
        self.nv = 0          # 직진 단계 (-STEPS..STEPS)
        self.nw = 0
        self.v = self.w = 0.0
        self.msg = ""

    def pose(self):
        try:
            t = self.tf.lookup_transform("map", "base_footprint", Time(), timeout=Duration(seconds=0.5))
        except TransformException as e:
            return None, str(e).splitlines()[0]
        q = t.transform.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        return (t.transform.translation.x, t.transform.translation.y, math.degrees(yaw)), ""

    def key(self, k):
        if k == "w":
            self.nv = min(STEPS, max(1, self.nv + 1))
        elif k == "x":
            self.nv = max(-STEPS, min(-1, self.nv - 1))
        elif k == "a":
            self.nw = min(STEPS, max(1, self.nw + 1))
        elif k == "d":
            self.nw = max(-STEPS, min(-1, self.nw - 1))
        elif k in ("s", " "):
            self.nv = self.nw = 0
        elif k in LEVELS:
            self.level = k
            self.msg = f"속도 단계 {k} (직진 {LEVELS[k][0]:.2f} m/s, 회전 {LEVELS[k][1]:.2f} rad/s)"
        elif k in WP_KEYS:
            self.stop_now()
            p, err = self.pose()
            if p is None:
                self.msg = f"위치를 모름 (SLAM 또는 Nav2 가 켜져 있는지 확인): {err}"
            else:
                save_wp(WP_KEYS[k], *p)
                self.msg = f"{WP_KEYS[k]} 저장: x {p[0]:.2f}, y {p[1]:.2f}, 방향 {p[2]:.0f}°  → {WP_FILE}"
        elif k == "p":
            p, err = self.pose()
            self.msg = f"지금 위치: x {p[0]:.2f}, y {p[1]:.2f}, 방향 {p[2]:.0f}°" if p else f"위치를 모름: {err}"
        elif k == "m":
            self.stop_now()
            self.status("지도 저장 중 ...")
            r = subprocess.run([os.path.join(SLAM_DIR, "save_map.sh"), "map"], capture_output=True, text=True)
            ok = r.returncode == 0 and os.path.exists(os.path.join(SLAM_DIR, "maps", "map.yaml"))
            self.msg = "지도 저장 완료 → maps/map.yaml" if ok else "지도 저장 실패: " + (r.stdout + r.stderr)[-200:]

    def stop_now(self):
        self.nv = self.nw = 0
        self.v = self.w = 0.0
        for _ in range(3):
            self.pub.publish(Twist())

    def status(self, extra=None):
        line = (f"\r\033[K[단계 {self.level}] 직진 {self.v:+.2f} m/s  회전 {self.w:+.2f} rad/s   "
                f"{extra if extra is not None else self.msg}")
        sys.stdout.write(line[:200])
        sys.stdout.flush()

    def run(self):
        print(__doc__.split("웨이포인트는")[0])
        print(HELP)
        fd = sys.stdin.fileno()
        old = termios.tcgetattr(fd)
        tty.setcbreak(fd)
        try:
            dt = 1.0 / RATE
            while rclpy.ok():
                r, _, _ = select.select([sys.stdin], [], [], dt)
                if r:
                    k = sys.stdin.read(1).lower()
                    if k == "q":
                        break
                    self.key(k)
                vmax, wmax = LEVELS[self.level]
                self.v = ramp(self.v, vmax * self.nv / STEPS, ACC_V * dt)
                self.w = ramp(self.w, wmax * self.nw / STEPS, ACC_W * dt)
                cmd = Twist()
                cmd.linear.x, cmd.angular.z = self.v, self.w
                self.pub.publish(cmd)
                self.status()
        finally:
            termios.tcsetattr(fd, termios.TCSADRAIN, old)
            self.stop_now()
            time.sleep(0.2)
            print("\n정지 · 종료")
            self.node.destroy_node()
            rclpy.shutdown()


if __name__ == "__main__":
    try:
        Drive().run()
    except KeyboardInterrupt:
        pass
