"""미션 단계를 ROS 서비스로 노출하는 공통 노드 (웹 앱 · AI 에이전트가 rosbridge 로 사용)

  /mission/step/<단계>   std_srvs/Trigger   단계 하나 실행 (끝날 때까지 블록)
  /mission/run_all       std_srvs/Trigger   전체 시나리오 (실패 시 안전 정지)
  /mission/stop          std_srvs/Trigger   비상 정지: 바퀴 정지 · 이동 취소, 이후 모든 실행 거부
  /mission/resume        std_srvs/Trigger   비상 정지 해제
  /mission/status        std_msgs/String    JSON 상태 (2 Hz + 바뀔 때마다)

실제 실행은 하위 클래스가 execute(step) / on_stop() / safe_stop() 으로 구현한다
(mission_server.py = 실기, mock_mission_server.py = 로봇 없이 개발용).
"""
import ast
import json
import os
import threading
import time

from geometry_msgs.msg import Twist
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import Trigger

MISSION_NODE = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                            "..", "aruco", "turtlebot3_mission", "mission_node.py")
HISTORY_LEN = 100


def load_catalog(path=MISSION_NODE):
    """mission_node.py 의 STEPS · STEP_INFO 를 import 없이 읽는다.

    mission_node 는 nav2_msgs 등 로봇 쪽 패키지를 import 하므로 개발 PC 에서는 import 가 안 된다.
    단계 목록을 따로 복사하면 어긋나기 쉬워서, 소스에서 리터럴만 꺼내 쓴다.
    """
    with open(path, encoding="utf8") as f:
        tree = ast.parse(f.read())
    found = {}
    for node in tree.body:
        if isinstance(node, ast.Assign) and len(node.targets) == 1 \
                and getattr(node.targets[0], "id", None) in ("STEPS", "STEP_INFO"):
            found[node.targets[0].id] = ast.literal_eval(node.value)
    return found["STEPS"], found["STEP_INFO"]


class MissionApi(Node):
    mode = "base"

    def __init__(self, name):
        super().__init__(name)
        self.scenario, self.step_info = load_catalog()
        self.steps = list(dict.fromkeys(self.scenario))   # stow · backoff 중복 제거
        cb = ReentrantCallbackGroup()
        self.status_pub = self.create_publisher(String, "/mission/status", 10)
        self.cmd_pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.run_lock = threading.Lock()     # 한 번에 한 동작만
        self.state_lock = threading.Lock()
        self.estop = threading.Event()
        self.current = None                  # 실행 중인 단계
        self.started = None
        self.history = []

        for step in self.steps:
            self.create_service(Trigger, f"/mission/step/{step}",
                                lambda rq, rs, s=step: self.srv_run(rs, [s]), callback_group=cb)
        self.create_service(Trigger, "/mission/run_all",
                            lambda rq, rs: self.srv_run(rs, self.scenario, safe_stop=True), callback_group=cb)
        self.create_service(Trigger, "/mission/stop", self.srv_stop, callback_group=cb)
        self.create_service(Trigger, "/mission/resume", self.srv_resume, callback_group=cb)
        self.create_timer(0.5, self.publish_status, callback_group=cb)

    # ------------------------------------------------------------ 하위 클래스가 구현
    def execute(self, step):
        """단계 실행 → (성공 여부, 메시지)."""
        raise NotImplementedError

    def on_stop(self):
        """비상 정지 시 추가 동작 (이동 취소 등). 다른 스레드에서 불린다."""

    def safe_stop(self):
        """run_all 실패 시 정리 동작 (팔 접기 등)."""

    def pose(self):
        return None

    def waypoints(self):
        """{이름: (x, y)} — 앱 미니맵용."""
        return None

    # ------------------------------------------------------------ 서비스
    def srv_run(self, res, steps, safe_stop=False):
        if self.estop.is_set():
            res.success, res.message = False, "비상 정지 상태 — /mission/resume 후 다시 시도"
            return res
        if not self.run_lock.acquire(blocking=False):
            res.success, res.message = False, f"다른 동작 실행 중 ({self.current})"
            return res
        try:
            t_all = time.monotonic()
            for i, step in enumerate(steps, 1):
                if self.estop.is_set():
                    res.success, res.message = False, f"비상 정지로 중단 ({step} 전)"
                    return res
                ok, msg = self._run_one(step)
                if not ok:
                    if safe_stop and not self.estop.is_set():
                        self.safe_stop()
                    res.success = False
                    res.message = f"{step} 실패: {msg}" if len(steps) > 1 else msg
                    return res
            res.success = True
            res.message = (f"시나리오 완료 ({time.monotonic() - t_all:.0f} s)" if len(steps) > 1 else msg)
            return res
        finally:
            self.run_lock.release()
            self.publish_status()

    def _run_one(self, step):
        with self.state_lock:
            self.current, self.started = step, time.time()
        self.get_logger().info(f"[{step}] {self.step_info[step]}")
        self.publish_status()
        t0 = time.monotonic()
        try:
            ok, msg = self.execute(step)
        except Exception as e:   # noqa: BLE001 — 예외도 실패 결과로 앱 · 에이전트에 돌려준다
            ok, msg = False, f"예외: {e!r}"
        if self.estop.is_set() and ok:
            ok, msg = False, "비상 정지됨"
        dt = time.monotonic() - t0
        self.get_logger().info(f"[{step}] {'성공' if ok else '실패'} ({dt:.1f} s) {msg}")
        with self.state_lock:
            self.history.append({"step": step, "ok": ok, "msg": msg, "sec": round(dt, 1), "t": time.time()})
            del self.history[:-HISTORY_LEN]
            self.current = self.started = None
        return ok, msg

    def srv_stop(self, req, res):
        self.estop.set()
        for _ in range(3):
            self.cmd_pub.publish(Twist())
        try:
            self.on_stop()
        except Exception as e:   # noqa: BLE001
            self.get_logger().error(f"on_stop 실패: {e!r}")
        self.get_logger().warn("비상 정지")
        self.publish_status()
        res.success, res.message = True, "비상 정지 — 바퀴 정지 · 이동 취소"
        return res

    def srv_resume(self, req, res):
        self.estop.clear()
        self.publish_status()
        res.success, res.message = True, "비상 정지 해제"
        return res

    # ------------------------------------------------------------ 상태
    def status(self):
        with self.state_lock:
            state = "estop" if self.estop.is_set() else ("running" if self.current else "idle")
            return {
                "mode": self.mode,
                "state": state,
                "step": self.current,
                "step_elapsed": round(time.time() - self.started, 1) if self.started else None,
                "pose": self.pose(),
                "waypoints": self.waypoints(),
                "steps": [{"name": s, "info": self.step_info[s]} for s in self.steps],
                "scenario": self.scenario,
                "history": list(self.history),
            }

    def publish_status(self):
        self.status_pub.publish(String(data=json.dumps(self.status(), ensure_ascii=False)))
