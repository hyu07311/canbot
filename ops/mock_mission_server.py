#!/usr/bin/env python3
"""로봇 없이 웹 앱 · AI 에이전트를 개발하기 위한 가짜 미션 서버 (mission_server.py 와 같은 인터페이스)

  python3 ops/mock_mission_server.py                                   # 캔 2개, 실패 없음
  python3 ops/mock_mission_server.py --ros-args -p cans:=3 -p fail_rate:=0.2 -p speed:=4.0
  python3 ops/mock_mission_server.py --ros-args -p fail_steps:="['pick']"   # pick 은 첫 시도에 항상 실패

간단한 세계 상태를 흉내 낸다: 로봇 위치(START/TRASH/BIN), 팔 자세, 캔 수, 캔을 들고 있는지.
단계의 앞 조건이 안 맞으면 실기처럼 실패한다 (예: TRASH 가 아닌데 detect, 캔 없이 drop).
"""
import random
import sys
import time

import rclpy
from rclpy.executors import MultiThreadedExecutor

from mission_api import MissionApi

DURATION = {"init": 2, "go_trash": 8, "look": 3, "detect": 2, "approach": 5, "pick": 8, "stow": 3,
            "backoff": 3, "go_bin": 8, "align": 5, "drop": 6, "go_start": 8}   # 실기 대략값 (s)
POSES = {"START": (0.0, 0.0), "TRASH": (2.1, 0.9), "BIN": (0.4, 2.2)}


class MockMission(MissionApi):
    mode = "mock"

    def __init__(self):
        super().__init__("mock_mission_server")
        p = lambda n, v: self.declare_parameter(n, v).value  # noqa: E731
        self.cans = p("cans", 2)
        self.fail_rate = p("fail_rate", 0.0)
        self.fail_once = set(p("fail_steps", [""])) - {""}
        self.speed = p("speed", 2.0)          # 시간 배속
        self.rng = random.Random(p("seed", 0))
        self.where = None                     # 초기 위치 설정 전
        self.arm = "stow"
        self.detected = self.near_can = self.holding = False
        self.get_logger().info(f"mock ready — 캔 {self.cans}개, 실패율 {self.fail_rate}, 배속 {self.speed}")

    def pose(self):
        x, y = POSES.get(self.where, (0.0, 0.0))
        return {"x": x, "y": y, "at": self.where, "arm": self.arm, "holding": self.holding}

    def waypoints(self):
        return POSES

    def wait(self, step):
        end = time.monotonic() + DURATION[step] / self.speed
        while time.monotonic() < end:
            if self.estop.is_set():
                return False
            time.sleep(0.05)
        return True

    def execute(self, step):
        if self.where is None and step != "init":
            return False, "초기 위치가 없음 (init 먼저)"
        if not self.wait(step):
            return False, "비상 정지로 중단"
        if step in self.fail_once:
            self.fail_once.discard(step)
            return False, f"(mock) {step} 강제 실패 1회"
        if self.rng.random() < self.fail_rate:
            return False, f"(mock) {step} 무작위 실패"
        return getattr(self, f"do_{step}")()

    def moved(self, where):
        self.where, self.detected, self.near_can = where, False, False
        return True, f"{where} 도착"

    def do_init(self):
        self.where = "START"
        return True, "START 초기 위치 설정 · Nav2 준비 완료"

    def go(self, where):
        if self.arm != "stow":
            return False, "팔을 접지 않고 이동하려 함 (stow 먼저)"
        return self.moved(where)

    def do_go_trash(self):
        return self.go("TRASH")

    def do_go_bin(self):
        return self.go("BIN")

    def do_go_start(self):
        return self.go("START")

    def do_look(self):
        self.arm = "look"
        return True, "관측 자세"

    def do_detect(self):
        if self.arm != "look":
            return False, "카메라가 바닥을 보지 않음 (look 먼저)"
        if self.where != "TRASH" or self.cans <= 0:
            return False, "캔을 찾지 못함"
        self.detected = True
        return True, "캔 인식 (0.42 m 앞)"

    def do_approach(self):
        if not self.detected:
            return False, "인식된 캔이 없음 (detect 먼저)"
        self.near_can = True
        return True, "카메라 → 캔 0.20 m 까지 접근"

    def do_pick(self):
        if self.holding:
            return False, "이미 캔을 들고 있음"
        if not self.near_can:
            return False, "캔이 집기 범위 밖 (approach 먼저)"
        self.cans -= 1
        self.holding, self.detected, self.near_can = True, False, False
        self.arm = "look"
        return True, "집기 성공"

    def do_stow(self):
        self.arm = "stow"
        return True, "팔 접기 완료"

    def do_backoff(self):
        self.near_can = False
        return True, "0.30 m 후진"

    def do_align(self):
        if self.where != "BIN":
            return False, "쓰레기통이 라이다에 안 보임 (BIN 이 아님)"
        return True, "쓰레기통 정렬 완료"

    def do_drop(self):
        if not self.holding:
            return False, "들고 있는 캔이 없음"
        if self.where != "BIN":
            return False, "쓰레기통 앞이 아님"
        self.holding = False
        self.arm = "look"
        return True, "쓰레기통에 넣기 완료"

    def safe_stop(self):
        self.arm = "stow"


def main():
    rclpy.init(args=sys.argv)
    node = MockMission()
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(node)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
