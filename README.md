# TurtleBot3 쓰레기 수거 로봇

ROBOTIS **TurtleBot3 Waffle Pi + OpenMANIPULATOR-X**에 **Jetson Orin Nano**를 더해, 미리 만든 지도 위에서 쓰레기(콜라캔)를
YOLO로 찾아 집은 뒤 정해 둔 쓰레기통 위치로 가서 버리는 시연 프로젝트입니다.

> **2026-11-26 변경: 라즈베리파이 고장 → ArUco 기능 제거.** Orin 하나로 전부 처리합니다.
> 맵핑은 라이다만(키보드 운전), 웨이포인트(START / TRASH / BIN)는 로봇을 그 자리에 세우고 키로 기록,
> 쓰레기통 앞 정렬은 Pi 카메라 마커 대신 **라이다로 원형 통을 찾아** 맞춥니다. ArUco 관련 코드·문서는 참고용으로만 남겨 둡니다.

- 학부 수업 · 3인 팀 · 2026.09 ~
- Ubuntu 22.04 · ROS 2 Humble · slam_toolbox · Nav2 · MoveIt 2 · YOLO26n (TensorRT) · OpenCV ArUco

## 시연 시나리오

시연 장소는 **SLAM으로 미리 지도를 만들어 두고**, 시연 때는 그 지도로 자율주행합니다.

```
① 출발         ② 이동            ③ 줍기                              ④ 이동            ⑤ 버리기                  ⑥ 복귀
START 에서  →  Nav2 → TRASH  →  D435i + YOLO 로 캔 인식            →  Nav2 → BIN    →  라이다로 원형 통 정렬   →  Nav2 → START
AMCL 초기화                      캔을 보며 천천히 접근 → OMX 로 집기                       → 팔을 통 위로 → 놓기
```

| 단계 | 실행 | 설명 |
|---|---|---|
| 맵핑 (한 번) | `~/slam_nav2/map_drive.sh` | 라이다 SLAM + RViz 지도 실시간 + 키보드 운전, `m`/종료 시 지도 저장 |
| 웨이포인트 (한 번) | 맵핑 중 또는 `~/slam_nav2/nav_drive.sh` | 로봇을 세우고 `h` START · `t` TRASH(집는 곳) · `b` BIN(통 앞) |
| 시연 | `~/slam_nav2/demo.sh` | 전부 켜고 Enter → 시나리오 (`mission_node.py`) |

## 기반 하드웨어 (ROBOTIS)

기본 구성은 ROBOTIS e-Manual의 TurtleBot3 Manipulation(TurtleBot3 + OpenMANIPULATOR-X)을 따르고, 여기에 Orin과 D435i를 추가했습니다.

| 문서 | 링크 |
|---|---|
| TurtleBot3 | https://emanual.robotis.com/docs/en/platform/turtlebot3/overview/ |
| TurtleBot3 Manipulation (OMX 장착) | https://emanual.robotis.com/docs/en/platform/turtlebot3/manipulation/ |
| OpenMANIPULATOR-X | https://emanual.robotis.com/docs/en/platform/openmanipulator_x/overview/ |
| OMX + RealSense D435 (마운트 STL) | https://emanual.robotis.com/docs/en/platform/openmanipulator_x/ros_perceptions/ |

| 항목 | 내용 |
|---|---|
| 플랫폼 | TurtleBot3 Waffle Pi |
| 매니퓰레이터 | OpenMANIPULATOR-X (4축 + 그리퍼) |
| 라이다 | LDS-03 (터틀봇 기본) → **SLAM · Nav2** |
| 뎁스 카메라 | Intel RealSense D435i, **OMX 손목에 장착**(로보티즈 마운트) → **YOLO 인식 · 거리** |
| ~~Pi 카메라~~ | ~~Raspberry Pi Camera v2.1 → ArUco 인식~~ (라즈베리파이 고장으로 사용 안 함) |

## 보드 구성과 역할

| 보드 | 역할 | 연결 |
|---|---|---|
| **Jetson Orin Nano** (메인, JetPack 6.2.1) | SLAM · Nav2 · YOLO(D435i) · 매니퓰레이터 조작(MoveIt 2) · 쓰레기통 정렬(라이다) · 시나리오 진행 | OpenCR(USB) · LDS-03(USB) · D435i(USB) |
| **OpenCR** | 매니퓰레이터 조작 보조 — Orin의 명령을 다이나믹셀 모터(팔·그리퍼, 바퀴)로 전달 | Orin과 USB |
| ~~Raspberry Pi 4~~ | ~~Pi 카메라 + ArUco 인식~~ — **고장으로 제외** (2026-11-26) | |

```
              [Jetson Orin Nano]  SLAM · Nav2 · YOLO · MoveIt · 라이다 통 정렬 · 시나리오
                /       |       \
             USB       USB       USB          (ROS 2, Cyclone DDS — Orin 안에서만, ROS_DOMAIN_ID=30)
              /         |         \
        [OpenCR]    [LDS-03]    [D435i]
           |         라이다     손목 카메라
 다이나믹셀 (팔·그리퍼·바퀴)

인터넷 · SSH: Orin Wi-Fi (스마트폰 핫스팟). RViz 는 Orin 에 연결한 모니터에서 실행
```

## ArUco 마커 (사용 안 함 — 라즈베리파이 고장, 참고용)

`DICT_4X4_50`, 인쇄물·생성 코드는 [`aruco/turtlebot3_aruco`](aruco/turtlebot3_aruco/README.md).

| ID | 위치 | 크기 | 용도 |
|---|---|---|---|
| 0 | 원형 쓰레기통 (지름 19 cm, 높이 20 cm) | 60 mm (원통 곡면 보정) | 쓰레기통 앞 정렬 → 투입 |
| 1, 2 | 주요 포인트 (평면) | 80 mm | 이동 중 위치 정확도 보정 |
| 3 | 콜라캔 거치대 (평면) | 80 mm | 거치대 접근 정확도 보정 |

## 저장소 구성

| 폴더 | 내용 | 상태 |
|---|---|---|
| [`slam_nav2/`](slam_nav2/README.md) | SLAM(slam_toolbox) · 지도 저장 · Nav2 · 웨이포인트 주행 스크립트 | PC에서 검증, Orin 설치 완료 · 시연 장소 맵핑 전 |
| [`pick&place/`](pick%26place/README.md) | D435i + YOLO 캔 인식 → 집기 → 받침대에 놓기 (`omx_cola_grasp` 패키지), 손목 카메라 보정 | **실기 4회 연속 성공**, 오프라인 동작 |
| [`aruco/turtlebot3_aruco/`](aruco/turtlebot3_aruco/README.md) | ArUco 인식 노드(원통 곡면 보정), 쓰레기통 정렬 노드, 인쇄용 마커 | 시뮬레이션 검증, 실기 전 |
| [`aruco/turtlebot3_mission/`](aruco/turtlebot3_mission/README.md) | 시연 시나리오 상위 노드(`mission_node`), 팔 서비스(`arm_server`), OMX IK | 로직 검증, 실기 전 |
| [`pi_to_orin/`](pi_to_orin/) | TurtleBot3 + OMX + Orin 통합 세팅 가이드 (PDF) | |

## 오프라인 동작

시연장에는 인터넷이 없다고 가정한다. 모든 노드는 로컬 모델·설정만 사용 (YOLO `YOLO_OFFLINE=1`).
라즈베리파이를 쓰지 않으므로 보드 간 시간 맞추기는 필요 없다 (예전 설정: [`aruco/pi_tools/time_sync`](aruco/pi_tools/time_sync)).

## 진행 상황

- [x] Jetson Orin Nano 환경 구축 (NVMe 부팅, ROS 2 Humble, MoveIt 2)
- [x] YOLO26n TensorRT FP16 변환 (추론 37.8 ms → 10.9 ms)
- [x] OpenCR ↔ Orin 연결, 팔·바퀴 구동 (`turtlebot3_manipulation`)
- [x] 손목 D435i 보정 (핸드아이 + 손끝 터치) · 집기 → 놓기 실기 성공 (`pick&place`)
- [x] SLAM · Nav2 스크립트 PC 검증, Orin 설치 (`slam_nav2`)
- [x] ArUco 인식 노드 · 쓰레기통 정렬 노드 (시뮬레이션 45/45 수렴) · 인쇄물
- [x] 시나리오 상위 노드 · 팔 서비스 코드 (로직 검증)
- [x] LDS-03 Orin USB 연결, `coin_d4_driver` 빌드, OpenCR bringup + 라이다 + slam_toolbox 조합 확인 (`/map` 생성)
- [x] 라파 유선 고정 IP(192.168.10.1) · Orin(192.168.10.2) Cyclone DDS 연동 (라파 → Orin 토픽 수신 확인)
- [x] `aruco_node.py` 라파용 수정 · 라파에 코드 배치 (`~/turtlebot/aruco`)
- [x] 라파에 `camera_ros` · OpenCV · scipy · cv_bridge 설치
- [x] Pi 카메라 전체 화각 모드 · 캘리브레이션 (fx 525, `aruco/pi_tools`)
- [x] 라파에서 ArUco 인식 실행 → Orin에서 `/aruco/*` 수신 (ID 0, 약 25 Hz, 약 50 cm에서 52.9 cm · 흔들림 ±0.5 mm)
- [ ] 줄자로 정확한 거리 비교 (쓰레기통에 감은 ID 0, 평면 ID 1~3)
- [ ] 시연 장소 SLAM 맵핑(`slam_aruco.sh`) → 지도 저장(`save_all.sh`) → Nav2 주행(`nav2_aruco.sh`)
- [x] 캔 거치대(ID 3) 정렬 노드 `stand_aligner` · 시나리오 'approach' 단계 (시뮬레이션 검증, 실기 전)
- [x] ArUco 위치 보정 코드 (맵핑 중 마커 기록 → `waypoints.yaml` 자동 생성, 주행 중 AMCL 보정)
- [ ] 주요 포인트(ID 1·2) 위치 보정 · 캔 거치대 정렬 실기
- [ ] 쓰레기통 정렬 · 투입 실기, 전체 시나리오 리허설
- [x] (2026-11-26) 라즈베리파이 고장 → ArUco 제거: 키보드 맵핑 `map_drive.sh`, 웨이포인트 키 기록 `drive.py`,
      라이다 쓰레기통 정렬 `bin_lidar_aligner.py` (시뮬레이션 30/30), YOLO 미세 접근 `mission_node`, 시연 `demo.sh`
- [ ] 시연 장소 맵핑 · 웨이포인트 기록 (`map_drive.sh`)
- [ ] 라이다 통 인식 실기 확인 (`ros2 service call /bin_aligner/detect std_srvs/srv/Trigger`) → 정렬 · 투입 → 전체 리허설
