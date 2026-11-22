# Pick & Place — 손목 D435i + YOLO + OpenMANIPULATOR-X

TurtleBot3 Waffle Pi에 장착한 OpenMANIPULATOR-X로 **캔을 인식해 집고, 옆 받침대에 세워 놓는** 과정입니다.
측정부터 실행까지 명령 한 줄로 자동 실행되고, **인터넷 없이** 동작합니다. (2026-11-22 실물 4회 연속 성공)

- Jetson Orin Nano (JetPack 6.2.1) · ROS 2 Humble · MoveIt 2 · YOLO26n (TensorRT) · RealSense D435i (손목 장착)
- 패키지: [`omx_cola_grasp/`](omx_cola_grasp/) — 상세 설명·파라미터·보정 방법은 [패키지 README](omx_cola_grasp/README.md)

## 동작

```
① 관찰(home)        ② 받침대 관찰         ③ 집기                        ④ 운반·놓기                    ⑤ 종료
캔 앞면·윗면 측정 → 흰 원통 받침대      → 열고 7cm 앞 → 캔 위치         → 그 자리에서 위로 올림        → 준비 자세
(YOLO + 뎁스)       중심·높이 측정       → 실제 도착 확인 → 살살 쥐기     → 받침대 위 → 수직으로 내려놓기  → 바로 토크 OFF
                    (뎁스 + 원 맞춤)       (빈손이면 중단)                 → 열기 → 뒤로 → home
```

## 실행

```bash
source ~/turtlebot3_ws/install/setup.bash
ros2 launch omx_cola_grasp system.launch.py           # 하드웨어·MoveIt·D435i·검출기·카메라TF·grasp_node·RViz
ros2 run omx_cola_grasp pick_place                    # 측정 + 계산만
ros2 run omx_cola_grasp pick_place --execute --off    # 집기 → 놓기 → 준비 자세 → 전원 끄기
ros2 run omx_cola_grasp arm_off                       # 작업 안 할 때: 준비 자세 → 바로 토크 OFF
bash omx_cola_grasp/tools/stop_all.sh                 # 남은 ROS 프로세스 정리
```

설치: `omx_cola_grasp/` 를 `~/turtlebot3_ws/src/` 에 두고 `colcon build --symlink-install`.
로보티즈 `turtlebot3_manipulation`(humble) 소스에 [`patches/turtlebot3_manipulation_hardware_shutdown.patch`](omx_cola_grasp/patches/) 적용 필요.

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
