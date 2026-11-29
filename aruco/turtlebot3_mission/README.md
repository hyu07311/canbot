# 시연 시나리오 상위 노드 (mission) · 팔 서비스 · 라이다 쓰레기통 정렬

출발 → 쓰레기 줍기 → 쓰레기통에 버리기 → 복귀 전체를 순서대로 실행한다. 모두 **Orin** 에서 실행.
**2026-11-26: 라즈베리파이 고장 → ArUco 를 쓰지 않는다.** 캔 쪽은 D435i + YOLO 로 다가가고, 쓰레기통 쪽은 라이다로 맞춘다.

## 1. 구성

```
mission_node.py ─┬─ Nav2 navigate_to_pose ─────────────── 이동 (START / TRASH / BIN)
                 ├─ /cola/target_point (YOLO) + /cmd_vel ── 캔으로 미세 접근 (omx_cola_grasp.approach)
                 ├─ /arm/look, /arm/stow ──┐
                 ├─ /grasp/pick ───────────┼── arm_server.py ─┬─ MoveIt /move_action
                 ├─ /drop/place ───────────┘        ↑         ├─ /gripper_controller/gripper_cmd
                 │                             /bin/center    └─ grasp_node (입력만 remap)
                 └─ /bin_aligner/align ──────── bin_lidar_aligner.py (/scan 에서 원형 통 찾기)
```

| 파일 | 역할 |
|---|---|
| `mission_node.py` | 시나리오 순서 실행, 단계별 재시도, 실패 시 안전 정지 |
| `arm_server.py` | 팔 서비스 4개 (관측 자세 · 접기 · 집기 · 놓기). 관측 = `home`, 접기 = `ready`. 관측 · 접기 · 놓기는 **팔 컨트롤러로 직접 이동** (접은 자세가 URDF 관절 한계 밖이라 MoveIt 이 거부), 도착 판정 0.06 rad (캔 무게 처짐은 0.12 까지 허용) |
| `bin_lidar_aligner.py` | **라이다로 원형 쓰레기통(지름 19 cm) 찾기 → 정면으로 돌기 → 통 중심 0.23 m 까지 접근**, 통 중심을 `/bin/center` 로 발행 |
| `omx_ik.py` | OpenMANIPULATOR-X 해석적 IK (놓기 동작용) |

한 번에 실행: **`~/slam_nav2/demo.sh`** (bringup · MoveIt · D435i · YOLO · grasp_node · 라이다 · Nav2 · arm_server · bin_lidar_aligner → Enter → mission_node)

## 2. 시나리오

| 단계 | 내용 | 실패 시 |
|---|---|---|
| `init` | START 위치로 AMCL 초기화, Nav2 준비 확인 | 중단 |
| `go_trash` | Nav2 → TRASH **0.45 m 뒤 대기점** (웨이포인트가 받침 바로 앞이라 Nav2 가 0.4 m 앞에서 멈춤) → 앞쪽 라이다 보며 **0.5 m 직진** (0.20 m 안에 물체면 멈춤) | 1회 재시도, TF 위치로 도착 재확인 (0.4 m) |
| `look` | 팔 관측 자세 (D435i가 앞쪽 바닥을 봄) | 중단 |
| `detect` | YOLO(`Coca-Cola`, 점수 0.25 이상) 검출이 1초에 5번 이상 들어올 때까지 대기 | 제자리 +20° → −20° 돌아보며 재시도 |
| `approach` | 캔을 보며 정면으로 회전 → **카메라 → 캔 앞면 0.20 m (±2 cm)** 까지 직진 (가까우면 후진) | 3초 넘게 안 보이면 실패 |
| `pick` | `/grasp/pick` | 관측 자세 → 재인식 → 재접근 → 1회 재시도 |
| `stow` | 팔 접기 | 중단 |
| `backoff` | 0.3 m 후진 (뒤쪽 라이다 확인) — 물체에 붙은 채 Nav2 를 시작하면 중단됨 | 그대로 진행 |
| `go_bin` | Nav2 → BIN 0.45 m 뒤 대기점 | 1회 재시도 |
| `align` | `/bin_aligner/align` (라이다 통 정렬) | BIN 재이동 후 1회 재시도 |
| `drop` | `/drop/place` (통 위 → 놓는 높이 → 그리퍼 열기 → 복귀) | 중단 |
| `stow`, `backoff`, `go_start` | 팔 접기, 후진, 출발점 복귀 | 중단 |

어느 단계든 실패하거나 Ctrl+C를 누르면 **Nav2 이동 취소 → 바퀴 정지 → 팔 접기** 후 종료한다.

## 3. 준비

### 3.1 지도 · 웨이포인트 ([`slam_nav2`](../../slam_nav2/README.md))
`~/slam_nav2/map_drive.sh` 로 키보드 운전하며 맵핑하고, 로봇을 세운 채 `h` / `t` / `b` 를 눌러 기록한다.
```yaml
# ~/slam_nav2/waypoints.yaml (drive.py 가 씀, yaw 는 도)
- {name: START, x: 0.0, y: 0.0, yaw: 0.0}
- {name: TRASH, x: 3.2, y: 0.4, yaw: 0.0}     # 캔이 팔 앞 0.3~0.6 m 에 보이고 캔을 바라봄
- {name: BIN,   x: 5.1, y: -0.6, yaw: 90.0}   # 쓰레기통 정면 0.4~0.6 m 앞, 통을 바라봄
```

### 3.1-1 라이다 쓰레기통 정렬 (`bin_lidar_aligner.py`)
- 찾는 조건: 정면 ±50°, 1.2 m 안 / 보이는 폭이 지름에 맞음 / 반지름 9.5 cm 원에 잘 맞고 직선(벽)보다 확실히 휨 /
  양옆이 뒤로 떨어짐(앞으로 튀어나온 물체). 라이다에서 12 cm 안의 점은 로봇 몸체 반사로 보고 버린다.
- 확인만 (안 움직임): `ros2 service call /bin_aligner/detect std_srvs/srv/Trigger` → 통 중심 좌표 · 거리 · 방향
- RViz: `/bin/marker` (찾은 통 원통 표시)
- 파라미터: `bin_radius` 0.095, `center_dist` 0.23 (통 중심까지 목표 거리, 통 표면이 와플 앞면에서 약 4 cm), `search_deg`, `max_dist`
- 시뮬레이션: 통 인식 (잡음 1 cm, 벽 · 몸체 반사 포함) 프레임당 94 %, 벽만 있을 때 오인식 0/30, 벽에 붙은 통 29/30 /
  정렬 (통 0.35~0.65 m, 좌우 ±15 cm, 30회) 30/30, 최대 12 s, 거리 오차 8 mm 이내, 각도 0.4°

### 3.2 grasp_node 연동 (팀원 코드 — 실행 인자와 2줄만 추가)
1. 입력 토픽을 바꿔서 YOLO가 직접 집기를 시작하지 않게 한다 (arm_server가 안정된 목표 1개만 넘김)
   ```bash
   ros2 run omx_cola_grasp grasp_node --ros-args -r /cola/target_point:=/grasp/target -p execute:=true
   ```
2. 집기 순서(열기 → 접근 → 집기 → 닫기 → 들기)가 끝나는 곳에서 결과 발행
   ```python
   from std_msgs.msg import Bool
   self.result_pub = self.create_publisher(Bool, '/grasp/result', 10)   # __init__
   self.result_pub.publish(Bool(data=success))                          # 집기 끝
   ```
   2를 아직 못 했으면 `arm_server` 를 `-p grasp_result_topic:=""` 로 실행 → '팔이 움직였다 멈춤'으로 완료를 추정.

### 3.3 arm_server 파라미터 (⚠ 실기에서 확인)
| 이름 | 기본값 | 확인 방법 |
|---|---|---|
| `look_pose` | `[0.0, -1.57, 1.37, 0.26]` (= `home`, pick_place 관찰 자세) | 캔이 앞 0.3~0.6 m 에서 D435i 에 보이는지 |
| `stow_pose` | `[0.0, -2.08, 1.52, 0.63]` (= `ready`, 접은 자세) | 주행 중 흔들림 · 라이다를 가리지 않는지 |
| `gripper_open` | `0.010` | 그리퍼 열림 위치. **새 팔(2026-11-26)은 + = 열림, − = 닫힘** (이전 팔과 반대) |
| `gripper_empty_below` | `-0.0132` | 닫은 뒤 이보다 작으면 빈손. 실측: 빈손 끝까지 −0.0147, 캔 잡음 +0.0051 |
| `drop_height` | `0.30` m | 놓을 때 그리퍼 중심 높이 (바닥 기준) — 아래 4장 |
| `bin_height`, `bin_radius` | `0.20`, `0.095` m | MoveIt 장면에 넣는 쓰레기통 크기 |
| `group`, `/move_action`, `gripper_action` | `arm`, …, `/gripper_controller/gripper_cmd` | 설치된 MoveIt 설정 이름 |
| `joint_states_topic` | `/joint_states` | 팀 가이드 9장처럼 팔 쪽 이름을 분리했다면 수정 |

## 4. 놓기 동작과 도달 범위 (중요)

### 놓는 높이 0.30 m
캔(높이 약 12 cm)을 옆에서 가운데를 잡으면 캔 아래 끝이 그리퍼 중심보다 약 6 cm 아래로 내려온다.
통 입구 20 cm + 캔 절반 6 cm + 여유 4 cm → **그리퍼 중심 0.30 m**. 통 위로 갈 때는 5 cm 더 띄운 경유점을 지난다.
MoveIt 계획 장면에 쓰레기통 원통을 넣어 팔이 테두리에 부딪히지 않게 계획한다.

### 팔이 닿는 거리 → 라이다 정렬 목표 `center_dist` 0.23 m
OMX는 이 높이에서 joint1 축으로부터 약 0.35 m(통 위 경유점 높이 0.35 m 에서는 0.31 m)까지 닿는다.
turtlebot3_manipulation 마운트(`link1` = `base_link` + (−0.092, 0, 0.091))에서 `omx_ik.py` 로 계산:

| `center_dist` (base_link → 통 중심) | link1 에서 수평 | 놓는 높이 0.30 m | 경유 높이 0.35 m |
|---|---|---|---|
| 0.20 m | 0.292 m | 가능 | 가능 |
| **0.23 m (기본)** | 0.322 m | 가능 | 가능 |
| 0.25 m | 0.342 m | 가능 | **불가** |

라이다는 통이 가까워도 계속 보이므로(라이다에서 약 0.16 m) 예전 ArUco 방식처럼 '안 보이는 구간 직진(advance)'이 필요 없다.
`arm_server` 는 마지막으로 찾은 통 위치(`/bin/center`)를 `odom` 기준으로 기억해 둔 값으로 놓는다.

> 범위 밖이면 `/drop/place` 가 "link1에서 수평 X m, 최대 약 Y m → center_dist 를 Z m 이상 줄이세요" 라고 알려 준다.

## 5. 실행

```bash
~/slam_nav2/demo.sh                      # 전부 켜고 Enter → 전체 시나리오
~/slam_nav2/demo.sh go_bin align drop stow   # 일부만 (리허설)

# 따로 켤 때 (각각 터미널)
ros2 launch omx_cola_grasp system.launch.py mission:=true rviz:=false   # bringup · MoveIt · D435i · YOLO · grasp_node
~/slam_nav2/lidar.sh
~/slam_nav2/nav2.sh                                                      # 지도 ~/slam_nav2/maps/map.yaml
python3 ~/turtlebot/aruco/turtlebot3_mission/arm_server.py
python3 ~/turtlebot/aruco/turtlebot3_mission/bin_lidar_aligner.py
python3 ~/turtlebot/aruco/turtlebot3_mission/mission_node.py --list
```

## 6. 리허설 순서 (단계를 끊어서)

| 순서 | 명령 | 확인 |
|---|---|---|
| 1 | `arm_server` 만 띄우고 `ros2 service call /arm/look std_srvs/srv/Trigger` | 관측 · 접기 자세, D435i 시야 |
| 2 | `mission_node.py look detect pick stow` (캔을 팔 앞에 직접 둠) | 집기 · 빈손 판정 |
| 2-1 | `mission_node.py look detect approach pick stow` (캔을 앞 0.5 m 쯤에 둠) | 캔을 보며 다가간 뒤 집기 |
| 3 | 통을 정면 0.5 m 에 두고 `ros2 service call /bin_aligner/detect std_srvs/srv/Trigger` → `/bin_aligner/align` | 통 인식 · 정렬 |
| 3-1 | `mission_node.py go_bin align` | Nav2 도착 → 라이다 정렬 |
| 4 | 캔을 손으로 쥐여 주고 `mission_node.py drop stow` | 놓는 높이 · 통 충돌 |
| 5 | `mission_node.py` | 전체 |

## 7. 검증

ROS 실기 실행 전, 로직만 검증한 결과.

| 대상 | 방법 | 결과 |
|---|---|---|
| `omx_ik.py` | FK(0) = URDF 치수 합 / 12주차 시뮬레이션 목표 4개 / 무작위 FK→IK 왕복 | (0.286, 0, 0.2045) 일치 / 3개 도달 · 0.45 m 거부 (12주차와 동일) / 12,988개 오차 1e-16 m |
| `bin_lidar_aligner.py` | 위 3.1-1 참고 | 통 인식 94 %/프레임 · 오인식 0, 정렬 30/30 |
| (예전) `bin_aligner.py` (advance 0.12 포함) | 실제 `control_step()` 을 차동 구동 모델에 연결, 초기 오차 45조건, 측정 잡음 4 mm, 오도메트리 1% 오차, 0.17 m 이내 마커 안 보임 | 45/45 성공, 최대 23 s, 최종 오차 앞뒤 12 mm · 좌우 15 mm · 2.7° |
| (예전) `stand_aligner.py` | 같은 차동 구동 시뮬레이션, Nav2 도착 오차 무작위 40회 | ±5 cm → 39/40, ±10 cm → 36/40 이 집기 범위 안 |
| `mission_node.py` | ROS를 모의 객체로 바꿔 단계 순서 확인 | 정상 11단계 / 집기 실패 → 재인식 후 재시도 / 정렬 2회 실패 → 정지 · 팔 접기 / 일부 단계 실행 / 잘못된 단계 거부 |

`arm_server.py` 는 MoveIt · 그리퍼 · TF 와 직접 붙는 코드라 실기에서 처음 확인해야 한다 (문법 검사만 통과).
