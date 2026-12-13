# ops — 데스크톱 앱 + AI 에이전트

미션 노드(`aruco/turtlebot3_mission/mission_node.py`)의 단계를 ROS 서비스로 노출하고,
rosbridge 를 통해 **데스크톱 앱**에서 **자연어로 지시**하면 AI 에이전트(Claude API)가 단계를 골라 실행한다.

![데스크톱 앱 — 자연어 지시, 단계 진행 카드, 이동 승인, 상태 · 미니맵 (mock)](images/robot_app.png)

```
 데스크톱 앱 (desktop/) ─WebSocket─  rosbridge  ──┬── mission_server.py ── mission_node.Mission (실기)
                                              │   또는 mock_mission_server.py (로봇 없이)
                                              └── agent_node.py ── Claude API (tool use)
```

## 구성

| 파일 | 역할 |
|---|---|
| `mission_api.py` | 공통 노드: `/mission/step/<단계>`, `/mission/run_all`, `/mission/stop`, `/mission/resume` (std_srvs/Trigger), `/mission/status` (JSON) |
| `mission_server.py` | 실기: `mission_node.Mission` 을 **수정 없이** 감싸고 비상 정지만 끼워 넣음 (속도 명령 차단 · Nav2 목표 취소/거부 · 팔 서비스 호출 거부) |
| `mock_mission_server.py` | 로봇 없이 개발: 위치 · 팔 · 캔 수 · 보유 여부를 흉내 내고 앞 조건이 안 맞으면 실패 (실패율 · 강제 실패 파라미터) |
| `agent_node.py` | 자연어 → 단계 순서. 도구는 `get_status`, `run_step` 두 개뿐. 바퀴가 움직이는 단계는 앱에서 사람 승인 |
| `desktop/robot_app.py` | 사용자용 앱 (PySide6): 채팅으로 지시, 단계 진행 카드, 이동 승인, 상태 · 미니맵, 비상 정지, 트레이 알림. ROS 없이 rosbridge 로만 통신 |
| `web/` | 개발자용 웹 콘솔: 단계를 하나씩 직접 실행 · 실행 기록 (roslibjs) |

단계 목록은 `mission_node.py` 의 `STEPS` · `STEP_INFO` 를 소스에서 읽어 쓴다 (복사본 없음, nav2 없는 PC 에서도 동작).

## 실행

```bash
sudo apt install ros-humble-rosbridge-server
pip install anthropic PySide6         # 에이전트 · 앱
ant auth login                        # 또는 export ANTHROPIC_API_KEY=...

# 로봇 없이
ops/run_mock.sh agent                 # rosbridge + mock + 에이전트 (+ 웹 콘솔 http://localhost:8000)
python3 ops/desktop/robot_app.py      # 앱 (다른 터미널)

# 실기 (Orin, ~/slam_nav2/demo.sh 로 Nav2 · 팔 · 카메라를 켠 뒤)
ros2 launch rosbridge_server rosbridge_websocket_launch.xml
python3 ops/mission_server.py
python3 ops/agent_node.py             # 승인 모드: -p approval:=none|moves|all
# 노트북: python3 ops/desktop/robot_app.py ws://<orin-ip>:9090   (pip install PySide6 만 필요)
```

Anthropic 호환 게이트웨이(예: 학교 API 게이트웨이)를 쓸 때는 **에이전트 프로세스에만** 환경변수를 준다
(셸 전체에 export 하면 Claude Code 같은 다른 도구도 그 게이트웨이로 바뀐다). 이때 fallback 은 자동으로 꺼진다.

```bash
ANTHROPIC_BASE_URL=https://<gateway>/claude ANTHROPIC_AUTH_TOKEN=<key> \
  python3 ops/agent_node.py --ros-args -p model:=<게이트웨이 모델 이름>
```

mock 옵션: `-p cans:=3 -p fail_rate:=0.2 -p fail_steps:="['pick']" -p speed:=4.0`

## 안전 설계

- 에이전트는 검증된 단계만 호출할 수 있다 (단계 이름은 enum, 임의 속도 명령 불가).
- 이동 단계(`go_*`, `approach`, `backoff`, `align`)는 기본으로 사람 승인 후 실행.
- 비상 정지: 콘솔이 `/cmd_vel` 0 을 직접 보내고 + `/mission/stop` → 이후 `resume` 전까지 모든 실행 거부, 에이전트 명령 중단.
- 한 번에 한 동작만 (동시 호출은 거부), 명령당 도구 호출 수 제한.
- 실기에서는 이미 시작된 팔 동작은 끝까지 간다 (MoveIt/궤적 취소는 아직 미구현).
