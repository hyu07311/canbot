#!/usr/bin/env python3
"""실기용 미션 서버: mission_node.py 의 Mission 을 그대로 감싸 단계를 ROS 서비스로 노출한다 (Orin 에서 실행)

  python3 ops/mission_server.py

mission_node.py 의 단계 구현(재시도 · 센서 확인 포함)을 수정 없이 재사용하고,
비상 정지만 바깥에서 끼워 넣는다:
  - /cmd_vel   : 비상 정지 중에는 Mission 이 보내는 속도 명령을 0 으로 바꿔 보냄
  - Nav2       : 진행 중인 목표를 모두 취소하고, 이후 새 목표(재시도 포함)는 거부
  - 팔 서비스  : 비상 정지 중에는 새 호출을 거부 (이미 움직이는 팔 동작은 끝까지 감)
필요한 노드는 mission_node.py 와 같다 (~/slam_nav2/demo.sh).
"""
import os
import sys

import rclpy
from action_msgs.srv import CancelGoal
from geometry_msgs.msg import Twist
from rclpy.executors import MultiThreadedExecutor

from mission_api import MissionApi

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "aruco", "turtlebot3_mission"))
import mission_node  # noqa: E402  (로봇 쪽 패키지 nav2_msgs 등이 필요)


class EStopped(RuntimeError):
    pass


class GatedPublisher:
    """비상 정지 중에는 어떤 속도 명령이든 정지 명령으로 바꿔 보낸다."""

    def __init__(self, pub, estop):
        self.pub, self.estop = pub, estop

    def publish(self, msg):
        self.pub.publish(Twist() if self.estop.is_set() else msg)


class GatedNav:
    """비상 정지 중에는 Nav2 새 목표를 보내지 않는다 (nav_to 의 재시도 포함)."""

    def __init__(self, client, estop):
        self.client, self.estop = client, estop

    def send_goal_async(self, goal, *a, **kw):
        if self.estop.is_set():
            raise EStopped("비상 정지 — Nav2 목표 거부")
        return self.client.send_goal_async(goal, *a, **kw)

    def __getattr__(self, name):
        return getattr(self.client, name)


class GatedMission(mission_node.Mission):
    def __init__(self, points, estop):
        super().__init__(points)
        self.estop = estop
        self.cmd_pub = GatedPublisher(self.cmd_pub, estop)
        self.nav = GatedNav(self.nav, estop)

    def call(self, name):
        if self.estop.is_set():
            return False, f"비상 정지 — {name} 호출 안 함"
        return super().call(name)


class MissionServer(MissionApi):
    mode = "real"

    def __init__(self, points):
        super().__init__("mission_server")
        self.mission = GatedMission(points, self.estop)   # executor 에 넣지 않음: Mission 은 스스로 spin_once
        self.nav_cancel = self.create_client(CancelGoal, "/navigate_to_pose/_action/cancel_goal")

    def execute(self, step):
        try:
            return self.mission.run_step(step)
        except EStopped as e:
            return False, str(e)

    def on_stop(self):
        # 빈 요청(goal_id 0, stamp 0) = 모든 목표 취소. Mission 노드는 다른 스레드가 spin 중이라 여기서 별도 클라이언트로.
        if self.nav_cancel.service_is_ready():
            self.nav_cancel.call_async(CancelGoal.Request())

    def safe_stop(self):
        self.mission.safe_stop()

    def waypoints(self):
        return {n: (p["x"], p["y"]) for n, p in self.mission.points.items()}

    def pose(self):
        pos = self.mission.map_position()
        return {"x": round(pos[0], 2), "y": round(pos[1], 2)} if pos else None


def main():
    points, err = mission_node.load_points()
    if points is None:
        print(err)
        return 2
    rclpy.init(args=sys.argv)
    node = MissionServer(points)
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(node)
    try:
        ex.spin()
    except KeyboardInterrupt:
        node.estop.set()
        node.mission.safe_stop()
    finally:
        node.mission.destroy_node()
        node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
