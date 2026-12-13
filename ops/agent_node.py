#!/usr/bin/env python3
"""자연어 명령을 미션 단계 호출로 바꾸는 AI 에이전트 노드 (Claude API tool use)

  export ANTHROPIC_API_KEY=...        # 또는 `ant auth login`
  python3 ops/agent_node.py                                   # 이동 단계는 사람 승인 후 실행
  python3 ops/agent_node.py --ros-args -p approval:=none      # 승인 없이 (mock 테스트용)

토픽 (웹 앱이 rosbridge 로 사용):
  /agent/command   std_msgs/String  자연어 명령 ("reset" = 대화 초기화)
  /agent/event     std_msgs/String  JSON 진행 상황 {type: user|text|tool|result|approval_request|...}
  /agent/approval  std_msgs/String  JSON {"id": ..., "approve": true|false}
  /agent/cancel    std_msgs/String  현재 명령 중단 (비상 정지 버튼이 함께 보냄)

에이전트가 할 수 있는 일은 두 도구뿐이다: get_status(상태 조회), run_step(미션 단계 하나 실행).
단계 구현 · 센서 확인 · 재시도는 검증된 mission_node.py 가 하고, 에이전트는 순서와 실패 대응만 정한다.
"""
import json
import os
import sys
import threading
import uuid

import anthropic
import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import Trigger

from mission_api import load_catalog

MODEL = "claude-opus-5-5"
MAX_TOOL_CALLS = 40          # 명령 하나에 허용하는 최대 도구 호출 수
MAX_HISTORY = 60             # 대화가 이보다 길어지면 새 대화로 시작
STEP_TIMEOUT = 180.0         # s (가장 긴 단계: drop 90 s + 여유)
APPROVAL_TIMEOUT = 120.0     # s
MOVE_STEPS = {"go_trash", "go_bin", "go_start", "approach", "backoff", "align"}   # 바퀴가 움직이는 단계


def build_system(scenario, info):
    steps = "\n".join(f"- {s}: {info[s]}" for s in dict.fromkeys(scenario))
    return f"""너는 캔 수거 모바일 매니퓰레이터(TurtleBot3 + OpenManipulator-X)의 운영 에이전트다.
운영자의 자연어 명령을 미션 단계 호출 순서로 바꿔 실행하고, 결과를 한국어로 짧게 보고한다.

## 로봇과 환경
- 지도에 웨이포인트 3곳: START(출발점), TRASH(캔이 놓인 곳), BIN(쓰레기통 앞).
- 각 단계는 내부에서 센서 확인과 1회 재시도를 이미 한다. 너는 단계의 순서와 실패 시 대응만 정한다.

## 단계 (run_step 의 step 값)
{steps}

## 표준 시나리오 (캔 1개)
{" → ".join(scenario)}
캔을 여러 개 옮길 때는 init 을 처음 한 번만 하고, go_trash ~ backoff(쓰레기통 뒤) 구간을 캔 수만큼 반복한 뒤 go_start 한다.

## 규칙
- 처음에는 get_status 로 현재 상태(위치, 팔, 캔 보유 여부, 최근 기록)를 확인하고 거기서부터 이어서 한다.
  이미 한 단계를 처음부터 다시 하지 않는다. 초기 위치가 없으면 init 부터 한다.
- Nav2 이동(go_*) 전에는 반드시 팔을 접고(stow), 받침이나 쓰레기통에 붙어 있으면 먼저 backoff 한다.
- 실패하면 메시지를 읽고 원인에 맞게 한 번만 복구를 시도한다 (예: detect 실패 → look 후 다시 detect,
  pick 실패 → detect · approach 후 다시 pick). 같은 단계가 두 번 연속 실패하면 멈추고 운영자에게 원인과 다음 선택지를 보고한다.
- 운영자가 거절했거나 비상 정지 메시지가 오면 즉시 멈추고 보고한다. 다시 시도하지 않는다.
- 명령이 로봇 능력 밖이거나 모호하면 실행하지 말고 짧게 되묻는다.
- run_step 의 reason 에는 그 단계를 왜 하는지 운영자가 승인 화면에서 읽을 한 줄을 쓴다.
- 최종 보고는 2~3문장: 한 일, 결과, 남은 문제."""


class AgentNode(Node):
    def __init__(self):
        super().__init__("mission_agent")
        self.approval_mode = self.declare_parameter("approval", "moves").value   # none | moves | all
        self.effort = self.declare_parameter("effort", "medium").value
        self.model = self.declare_parameter("model", MODEL).value
        # 거절 시 다른 모델로 재시도(서버 측 fallback, 베타). 학교 게이트웨이 등 프록시(ANTHROPIC_BASE_URL)는
        # 베타 헤더를 넘기지 않을 수 있어서 그때는 기본으로 끈다.
        self.fallback = self.declare_parameter("fallback", not os.environ.get("ANTHROPIC_BASE_URL")).value
        scenario, info = load_catalog()
        self.steps = list(dict.fromkeys(scenario))
        self.system = build_system(scenario, info)
        self.tools = [
            {
                "name": "get_status",
                "description": "로봇의 현재 상태를 조회한다: 실행 상태(idle/running/estop), 위치, 팔 자세, "
                               "캔 보유 여부, 최근 단계 기록. 명령을 시작할 때와, 실패 원인을 판단하기 전에 호출한다.",
                "strict": True,
                "input_schema": {"type": "object", "properties": {}, "required": [], "additionalProperties": False},
            },
            {
                "name": "run_step",
                "description": "미션 단계 하나를 실행하고 끝날 때까지 기다려 성공 여부와 메시지를 돌려준다. "
                               "로봇을 실제로 움직이므로 시스템 프롬프트의 순서 규칙을 지켜 호출한다.",
                "strict": True,
                "input_schema": {
                    "type": "object",
                    "properties": {
                        "step": {"type": "string", "enum": self.steps, "description": "실행할 단계"},
                        "reason": {"type": "string", "description": "이 단계를 하는 이유 (운영자에게 보이는 한 줄)"},
                    },
                    "required": ["step", "reason"],
                    "additionalProperties": False,
                },
            },
        ]
        self.client = anthropic.Anthropic()
        self.messages = []
        self.status = None
        self.busy = threading.Lock()
        self.cancel = threading.Event()
        self.pending = {}            # 승인 대기: id -> [Event, 결과]

        cb = ReentrantCallbackGroup()
        self.event_pub = self.create_publisher(String, "/agent/event", 10)
        self.create_subscription(String, "/agent/command", self.on_command, 10, callback_group=cb)
        self.create_subscription(String, "/agent/approval", self.on_approval, 10, callback_group=cb)
        self.create_subscription(String, "/agent/cancel", lambda m: self.cancel.set(), 10, callback_group=cb)
        self.create_subscription(String, "/mission/status", self.on_status, 10, callback_group=cb)
        self.step_clients = {s: self.create_client(Trigger, f"/mission/step/{s}", callback_group=cb)
                             for s in self.steps}
        self.get_logger().info(f"agent ready (model {self.model}, fallback {self.fallback}, 승인 모드 {self.approval_mode}, "
                               f"API {os.environ.get('ANTHROPIC_BASE_URL', 'api.anthropic.com')})")

    # ------------------------------------------------------------ ROS 입출력
    def emit(self, type_, **kw):
        self.event_pub.publish(String(data=json.dumps({"type": type_, **kw}, ensure_ascii=False)))
        self.get_logger().info(f"{type_}: {kw}")

    def on_status(self, msg):
        self.status = json.loads(msg.data)

    def on_approval(self, msg):
        try:
            data = json.loads(msg.data)
            ev = self.pending.get(data["id"])
        except (ValueError, KeyError, TypeError):
            return
        if ev:
            ev[1] = bool(data.get("approve"))
            ev[0].set()

    def on_command(self, msg):
        text = msg.data.strip()
        if not text:
            return
        if not self.busy.acquire(blocking=False):
            self.emit("error", text="이전 명령을 실행 중입니다. 끝나거나 비상 정지 후 다시 보내세요.")
            return
        if text == "reset":
            self.messages = []
            self.busy.release()
            self.emit("done", text="대화를 초기화했습니다.")
            return
        self.cancel.clear()
        threading.Thread(target=self.run_command, args=(text,), daemon=True).start()

    def call_step(self, step):
        cli = self.step_clients[step]
        if not cli.wait_for_service(timeout_sec=3.0):
            return False, "미션 서버가 없음 (mission_server.py 또는 mock 실행 확인)"
        done = threading.Event()
        fut = cli.call_async(Trigger.Request())
        fut.add_done_callback(lambda f: done.set())
        if not done.wait(STEP_TIMEOUT):
            return False, f"{step} 응답 시간 초과"
        res = fut.result()
        return res.success, res.message

    def ask_approval(self, step, reason):
        if self.approval_mode == "none" or (self.approval_mode == "moves" and step not in MOVE_STEPS):
            return True
        rid = uuid.uuid4().hex[:8]
        ev = [threading.Event(), False]
        self.pending[rid] = ev
        self.emit("approval_request", id=rid, name=step, reason=reason)
        ev[0].wait(APPROVAL_TIMEOUT)
        self.pending.pop(rid, None)
        self.emit("approval_closed", id=rid)
        return ev[1] and not self.cancel.is_set()

    # ------------------------------------------------------------ 도구
    def run_tool(self, name, args):
        """도구 실행 → (결과 문자열, 오류 여부)."""
        if name == "get_status":
            if self.status is None:
                return "상태를 아직 받지 못함 (/mission/status 없음 — 미션 서버 실행 확인)", True
            s = {k: self.status[k] for k in ("mode", "state", "step", "pose")}
            s["recent"] = [{k: h[k] for k in ("step", "ok", "msg")} for h in self.status["history"][-8:]]
            return json.dumps(s, ensure_ascii=False), False
        if name == "run_step":
            step, reason = args.get("step"), args.get("reason", "")
            if step not in self.step_clients:
                return f"없는 단계: {step}", True
            if self.cancel.is_set():
                return "운영자가 중단(비상 정지)함 — 더 실행하지 말 것", True
            self.emit("tool", name=step, reason=reason)
            if not self.ask_approval(step, reason):
                self.emit("result", ok=False, message="운영자 거절 / 승인 시간 초과")
                return "운영자가 이 단계를 거절했거나 승인 시간이 지남 — 멈추고 보고할 것", True
            ok, message = self.call_step(step)
            self.emit("result", ok=ok, message=message)
            return json.dumps({"success": ok, "message": message}, ensure_ascii=False), not ok
        return f"없는 도구: {name}", True

    # ------------------------------------------------------------ 에이전트 루프
    def run_command(self, text):
        self.usage = {"requests": 0, "input": 0, "output": 0, "cache_read": 0, "cache_write": 0}
        try:
            self.emit("user", text=text)
            if len(self.messages) > MAX_HISTORY:
                self.messages = []
            self.messages.append({"role": "user", "content": text})
            self.loop()
        except anthropic.AuthenticationError:
            self.emit("error", text="Claude API 인증 실패 — ANTHROPIC_API_KEY 또는 `ant auth login` 확인")
        except anthropic.RateLimitError:
            self.emit("error", text="API 사용량 한도 — 잠시 후 다시 시도")
        except anthropic.APIStatusError as e:
            self.emit("error", text=f"API 오류 {e.status_code}: {e.message}")
        except anthropic.APIConnectionError:
            self.emit("error", text="API 연결 실패 — 인터넷 연결 확인")
        finally:
            # 도구 결과 없이 끝난 tool_use 가 남으면 다음 요청이 400 이 되므로 대화를 비운다
            if self.messages and self.messages[-1]["role"] == "assistant" and any(
                    getattr(b, "type", None) == "tool_use" for b in self.messages[-1]["content"]):
                self.messages = []
            self.emit("usage", **self.usage)   # 명령 하나의 API 사용량 (비용 추적용)
            self.busy.release()

    def loop(self):
        calls = 0
        while True:
            extra = {"betas": ["server-side-fallback-2026-07-01"], "fallbacks": "default"} if self.fallback else {}
            response = self.client.beta.messages.create(
                model=self.model,
                max_tokens=16000,
                system=self.system,
                tools=self.tools,
                messages=self.messages,
                output_config={"effort": self.effort},
                cache_control={"type": "ephemeral"},
                **extra,
            )
            u = response.usage
            self.usage["requests"] += 1
            self.usage["input"] += u.input_tokens or 0
            self.usage["output"] += u.output_tokens or 0
            self.usage["cache_read"] += getattr(u, "cache_read_input_tokens", 0) or 0
            self.usage["cache_write"] += getattr(u, "cache_creation_input_tokens", 0) or 0
            if response.stop_reason == "refusal":
                self.messages.pop()   # 거절된 턴은 대화에서 뺀다
                self.emit("error", text="모델이 요청을 거절했습니다.")
                return
            self.messages.append({"role": "assistant", "content": response.content})
            for b in response.content:
                if b.type == "text" and b.text.strip():
                    self.emit("text", text=b.text)
            tool_uses = [b for b in response.content if b.type == "tool_use"]
            if not tool_uses:
                if response.stop_reason == "max_tokens":
                    self.emit("error", text="응답이 길이 제한에서 잘렸습니다.")
                self.emit("done", text="명령 처리 끝")
                return
            results = []
            for tu in tool_uses:
                calls += 1
                if calls > MAX_TOOL_CALLS:
                    content, err = f"도구 호출 한도({MAX_TOOL_CALLS}) 초과 — 멈추고 보고할 것", True
                else:
                    content, err = self.run_tool(tu.name, tu.input)
                results.append({"type": "tool_result", "tool_use_id": tu.id, "content": content, "is_error": err})
            self.messages.append({"role": "user", "content": results})
            if calls > MAX_TOOL_CALLS + 5:   # 한도를 알려도 계속 부르면 강제로 끝낸다
                self.messages = []
                self.emit("error", text="도구 호출이 너무 많아 강제로 멈췄습니다.")
                return


def main():
    rclpy.init(args=sys.argv)
    node = AgentNode()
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
