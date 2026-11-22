# Pick & Place — 손목 D435i + YOLO + OpenMANIPULATOR-X

TurtleBot3 Waffle Pi에 장착한 OpenMANIPULATOR-X로 **캔을 인식해 집고, 옆 받침대에 세워 놓는** 과정입니다.
측정부터 실행까지 명령 한 줄로 자동 실행되고, **인터넷 없이** 동작합니다. (2026-11-22 실물 4회 연속 성공)

- Jetson Orin Nano (JetPack 6.2.1) · ROS 2 Humble · MoveIt 2 · YOLO26n (TensorRT) · RealSense D435i (손목 장착)
- 패키지: [`omx_cola_grasp/`](omx_cola_grasp/) — 상세 설명·파라미터·보정 방법은 [패키지 README](omx_cola_grasp/README.md)
- 전체 구성·보드 역할(Orin · OpenCR · 라즈베리파이)은 [저장소 README](../README.md)

## 동작

```
① 관찰(home)        ② 받침대 관찰         ③ 집기                        ④ 운반·놓기                    ⑤ 종료
캔 앞면·윗면 측정 → 흰 원통 받침대      → 열고 7cm 앞 → 캔 위치         → 그 자리에서 위로 올림        → 준비 자세
(YOLO + 뎁스)       중심·높이 측정       → 실제 도착 확인 → 살살 쥐기     → 받침대 위 → 수직으로 내려놓기  → 바로 토크 OFF
                    (뎁스 + 원 맞춤)       (빈손이면 중단)                 → 열기 → 뒤로 → home
```

## 실행 순서

| 터미널 | 역할 | 실행 순서 | 계속 켜둠 |
|---|---|---|---|
| 1 | 전체 시스템 (하드웨어·MoveIt·D435i·검출기·카메라 TF·grasp_node·RViz) | 1번째 | O |
| 2 | 노드 확인 → 집기·놓기 실행 → 전원 끄기 | 터미널 1에 `모델 로드`, `You can start planning now!` 가 뜬 뒤 | X (작업할 때만) |
| 3 | (필요할 때만) 카메라 보정 | 터미널 1이 뜬 뒤 | X |

### 최초 1회만 (새 PC / 소스를 새로 받았을 때)

```bash
source /opt/ros/humble/setup.bash
# 패키지를 작업 공간에 두기 (이 폴더의 omx_cola_grasp)
cp -r omx_cola_grasp ~/turtlebot3_ws/src/
# 로보티즈 turtlebot3_manipulation (humble) 드라이버 종료 동작 수정: 끌 때 바로 토크 OFF
cd ~/turtlebot3_ws/src/turtlebot3_manipulation
patch -p1 < ~/turtlebot3_ws/src/omx_cola_grasp/patches/turtlebot3_manipulation_hardware_shutdown.patch
# 빌드
cd ~/turtlebot3_ws
colcon build --symlink-install --packages-select turtlebot3_manipulation_hardware omx_cola_grasp
source install/setup.bash
# YOLO 오프라인 설정 (인터넷 접속 안 함)
YOLO_OFFLINE=1 python3 -c "from ultralytics import settings; settings.update({'sync': False})"
```

### 터미널 1 — 전체 시스템

```bash
# 켜기 전: 12V 배터리 ON -> OpenCR RESET 버튼 (안 하면 "Not connected manipulator")
# 켜는 순간 팔이 대기 자세로 올라감 -> 팔 주변 비우기
source /opt/ros/humble/setup.bash
cd ~/turtlebot3_ws
source install/setup.bash
ros2 launch omx_cola_grasp system.launch.py    # RViz 없이: rviz:=false / 켜둔 채로 유지
```

### 터미널 2 — 집기 → 받침대에 놓기 → 전원 끄기 (터미널 1이 다 뜬 뒤)

```bash
source /opt/ros/humble/setup.bash
cd ~/turtlebot3_ws
source install/setup.bash

# 1) 노드가 각각 1개씩인지 확인 (2개면 터미널 1 끄고 stop_all.sh 후 다시)
ros2 node list | grep -E "^/cola_grasp$|^/move_group$"

# 2) 측정 + 계산만 (팔은 관찰 자세로만 움직임)
ros2 run omx_cola_grasp pick_place

# 3) 실제 집기 -> 놓기 -> 준비 자세 -> 전원 끄기
ros2 run omx_cola_grasp pick_place --execute --off
#    캔 높이가 다르면: --can-height 0.135  (단위 m)

# 작업 없이 끌 때: 준비 자세 -> 바로 토크 OFF
ros2 run omx_cola_grasp arm_off
```

### 터미널 3 — 카메라 보정 (필요할 때만, 터미널 1이 뜬 뒤)

```bash
source /opt/ros/humble/setup.bash
cd ~/turtlebot3_ws
source install/setup.bash

# 각도: ArUco ID 0 마커(omx_cola_grasp/markers/aruco_4x4_50_id0_60mm_A4.png)를 팔 앞 30~45cm에 고정, 마커가 보이는 자세에서
ros2 run omx_cola_grasp handeye_calib --ros-args -p marker_size:=0.060 -p cyl_radius:=0.0

# 위치: 마커를 약 30cm에 두고
ros2 run omx_cola_grasp touch_calib measure
ros2 run omx_cola_grasp arm_off
# 손으로 손끝(두 손가락 끝 가운데)을 마커 중앙에 대고 잡은 채로
ros2 run omx_cola_grasp touch_calib touch --save
```

### 종료
1. 터미널 2에서 `ros2 run omx_cola_grasp arm_off` (`--off` 로 실행했으면 생략)
2. 터미널 1에서 Ctrl+C
3. 남은 프로세스가 있으면 `bash ~/turtlebot3_ws/src/omx_cola_grasp/tools/stop_all.sh`

### 주의
- `pick_place` 는 받침대를 **로봇 기준 오른쪽 약 50° 방향**에서 찾음. 다른 쪽에 두면 `--place-look j1 j2 j3 j4` 로 변경 (기본 `-0.9 -1.57 1.37 0.45`).
- 보정 결과는 `launch/grasp.launch.py` 의 `cam_*` 기본값에 반영해야 적용됨.
- 작업하지 않을 때는 항상 `arm_off` 로 토크를 꺼 둘 것 (2번 어깨 모터 과부하 경험 있음).

## 구성

| 파일 | 역할 |
|---|---|
| `cola_detector_node.py` | YOLO 검출 (`cup,bottle`, 가장 가까운 것, 뎁스 하위 15%) → `/cola/live_point` |
| `grasp_node.py` | 해석적 IK + MoveIt 충돌 검사·실행. 집기 → 운반 → 놓기 → home, 빈손 감지, 실제 도착 대기 |
| `pick_place.py` | 캔·받침대 측정 → grasp_node 파라미터 자동 설정 → 계산 → 실행 |
| `robot_tools.py` | 팔 이동, OpenCR 직접 읽기, 장면 측정(캔·받침대), 원 맞춤 |
| `arm_tools.py` | `arm_pose` / `arm_off` / `arm_status` |
| `handeye_calib.py` | ArUco(ID 0) 핸드아이 보정 — 카메라 각도 |
| `touch_calib.py` | 손끝 터치 보정 — 카메라 위치 |
| `camera_markers.py` | RViz에 D435i + 로보티즈 마운트(`stand_rs-d435_s01.stl`) 표시 |
| `launch/system.launch.py` | 전체 실행 |
| `patches/` | 로보티즈 드라이버 종료 동작 수정 (바로 토크 OFF) |
| `markers/` | 보정용 ArUco 마커 (DICT_4X4_50, ID 0, 60 mm, A4) |

## 실물에서 알아낸 것 (중요)

| 항목 | 내용 |
|---|---|
| 그리퍼 방향 | **−0.010 = 열림, + = 닫힘** (URDF 설명과 반대). 빈손으로 끝까지 닫히면 0.0154 |
| 컨트롤러 완료 ≠ 모터 도착 | 컨트롤러는 계획 시간이 지나면 성공을 반환 → 그대로 닫으면 **가는 도중에 그리퍼가 닫힘**. 실제 관절값으로 도착 확인 |
| 손목 카메라 위치 | 로보티즈 값 `0.070 0 0.052` → 보정 후 **x 0.053, y 0.012, z 0.046, 아래로 7.15°** (핸드아이로 각도, 손끝 터치로 위치) |
| 투명 페트병 | 뎁스가 병 너머 배경을 잼 + 그리퍼보다 굵음 → **빈 캔(13.5 cm)** 사용 |
| 2번(어깨) 모터 | 무거운 캔을 들고 팔을 뻗는 동작 반복 → 과부하(LED 깜빡임). 빈 캔, 느린 속도(30%), 옆 받침대 방식 |
| 종료 | 로보티즈 드라이버는 끌 때 팔을 접으며 3초 버팀 → 수정: **준비 자세로 옮긴 뒤 바로 토크 OFF** |
| 놓기 | 집은 높이로 옆으로 돌면 캔 바닥이 받침대 모서리에 걸림 → **먼저 위로 올리고 이동, 수직으로 내려놓기** |
| 인식 | 기본 COCO 모델은 캔을 cup 0.1~0.3 으로 봄 → 기준 0.25, 측정 시 여러 프레임 재시도. 커스텀 모델 적용 예정 |

## 남은 일
- [ ] 커스텀 `best.pt` → TensorRT 변환 후 교체
- [ ] 2번 모터 전류 감시·자동 정지
- [ ] 캔 높이 자동 측정 (지금 `--can-height 0.135`)
- [ ] Nav2 이동 + 집기·놓기 + 쓰레기통 정렬(`aruco/`) 통합

참고: 마운트 STL은 ROBOTIS e-Manual(OpenMANIPULATOR-X Perceptions)에 링크된 Thingiverse 파일, ArUco 인식 코드는 이 저장소 `aruco/turtlebot3_aruco` 에서 보정용 부분만 가져왔습니다.
