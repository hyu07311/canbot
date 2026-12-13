# canbot — 쓰레기(캔) 수거 모바일 매니퓰레이터

**TurtleBot3 Waffle Pi + OpenMANIPULATOR-X + Jetson Orin Nano** 로, 미리 만든 지도 위를 자율주행해
쓰레기(콜라캔)를 YOLO 로 찾아 집고, 쓰레기통을 라이다로 찾아 버린 뒤 출발점으로 돌아오는 모바일 매니퓰레이터.

`ROS 2 Humble` · `Nav2` · `slam_toolbox` · `MoveIt 2` · `YOLO26n + TensorRT` · `Python` — 학부 수업 3인 팀 (2026.09 ~ 12)

```
START ─Nav2─▶ TRASH ─YOLO 접근─▶ 집기 ─Nav2─▶ BIN ─라이다 정렬─▶ 놓기 ─Nav2─▶ START
```

<p align="center"><img src="docs/architecture/hero.png" width="100%" alt="canbot pick and place"></p>

| 14 steps | mAP50 0.939 | 3.4 × |
|:---:|:---:|:---:|
| 집기 · 놓기 · 복귀 시나리오, 실기 완주 | 코카콜라 캔 YOLO26n | TensorRT FP16 추론 (36.3 → 10.8 ms) |

## System Architecture

<p align="center"><img src="docs/architecture/system.svg" width="100%" alt="canbot system architecture"></p>

<sub><b>Figure 1.</b> 주행 · 인식 · 팔 · 정렬은 각각 독립 노드이고, 시퀀서(<code>mission_node</code>) 하나가 이를 14단계로 묶는다. 시연 뒤에는 같은 단계를 서비스로 감싸 LLM 에이전트가 호출하게 했다. 파란 모서리는 본인 구현.</sub>

## 결과 — 실제 로봇으로 전체 시나리오 완주 (2026-12-01)

| 단계 (최종 실기) | 결과 |
|---|---|
| TRASH 대기점 → 0.5 m 직진 | 라이다가 받침을 보고 0.48 m 에서 안전 정지 |
| YOLO `Coca-Cola` 인식 → 접근 | 카메라 → 캔 0.216 m, 캔 중심 팔 밑동 앞 0.303 m (정면 오차 2 mm) |
| 집기 · 후진 · 쓰레기통 이동 | 성공 |
| 라이다 쓰레기통 정렬 | 통 중심 0.238 m (목표 0.23), 방향 −0.2° |
| **놓기** | **성공** |
| 팔 접기 · 후진 → 출발점 복귀 | 팔 접기 · 후진 성공, 복귀 주행 중 시연 종료 (Ctrl+C → 안전 정지 정상) |

![demo map](slam_nav2/maps/demo_map_20261126/map_waypoints.png)

## 내 역할 (황유)

- **시나리오 통합** — 주행 · 인식 · 팔 · 정렬 노드를 하나의 14단계 시나리오로 묶는 `mission_node.py`,
  팔 동작을 서비스 4개로 감싼 `arm_server.py`
- **OpenMANIPULATOR-X 해석적 역기구학** `omx_ik.py` (놓기 동작용)
- 시연 뒤, 별도 레포 [omy-motion-planner](https://github.com/hyu07311/omy-motion-planner) 에서 직접 만든 C++ 모션 플래닝 라이브러리로
  이 로봇의 IK · 놓기 동작을 [교차 검증](#검증)
- 시연 뒤 확장: 자연어로 지시하는 **데스크톱 앱 + AI 에이전트** ([`ops/`](ops/README.md)) — 아래 [자연어 운영](#자연어-운영--데스크톱-앱--ai-에이전트-시연-뒤) 참고

## 시스템 구조

<p align="center"><img src="docs/architecture/mission.svg" width="72%" alt="canbot 14-step mission"></p>

<sub><b>Figure 2.</b> 14단계와 재시도. 칸 색은 그 단계가 쓰는 하위 시스템(회색 Nav2 · 초록 YOLO · 주황 팔 · 파랑 LiDAR)이다.</sub>

**시나리오 14단계** (`mission_node.py --list`, 일부 단계만 골라 실행 가능):
`init` → `go_trash` → `look` → `detect` → `approach` → `pick` → `stow` → `backoff` → `go_bin` → `align` → `drop` → `stow` → `backoff` → `go_start`

| 실패 대응 | |
|---|---|
| `detect` | 제자리 +20° → −20° 돌아보며 재시도 |
| `pick` | 관측 자세 → 재인식 → 재접근 → 1회 재시도, 그리퍼가 끝까지 닫히면 빈손 판정 |
| `align` | BIN 으로 다시 이동 후 1회 재시도 |
| 어느 단계든 실패 · Ctrl+C | Nav2 이동 취소 → 바퀴 정지 → 팔 접기 후 종료 |

단계별 설명: [`aruco/turtlebot3_mission/`](aruco/turtlebot3_mission/README.md) (폴더 이름은 예전 ArUco 방식에서 남은 것, 시나리오 코드는 여기 있음)

## 설계에서 내린 결정

| 문제 | 결정 | 근거 / 결과 |
|---|---|---|
| 라즈베리파이 고장으로 ArUco 마커 정렬을 못 씀 (최종 실기 5일 전) | 쓰레기통을 **라이다 원 피팅**으로 찾아 정렬 | 카메라 없이 통이 가까워도 계속 보임. 시뮬레이션 정렬 30/30, 실기 통 중심 오차 8 mm |
| Nav2 가 웨이포인트 (물체 바로 앞) 0.4 m 앞에서 멈춤 | 0.45 m 뒤 **대기점**까지만 Nav2, 나머지는 앞쪽 라이다 보며 직진 | 실기 0.48 m 에서 안전 정지 |
| 팔 접은 자세가 URDF 관절 한계 밖 → MoveIt 이 그 자세에서 출발하는 계획을 거부 | 관측 · 접기 · 놓기는 **팔 컨트롤러로 직접 이동**, 집기만 MoveIt | 놓기 경로를 [따로 검증](#검증) — 직접 이동으로도 통에 닿지 않음 |
| 캔을 들면 팔이 무게로 1~2° 처져 도착 판정 실패 | 도착 허용 0.03 → 0.06 rad (0.12 까지 경고 후 진행) | 놓기 실기 성공 |
| 새 하드웨어 교체 후 OpenCR 응답 27 ms | 다이나믹셀 **Return Delay 250 → 0** | 응답 0.8 ms |
| COCO 기본 모델에 캔 클래스가 없어 `cup` · `bottle` 로 대신 인식 | 코카콜라 전용 **YOLO26n 학습 → TensorRT FP16** | 테스트 mAP50 0.939, 추론 36.3 → 10.8 ms ([`yolo_coke/`](yolo_coke/README.md)) |
| LDS-03 은 메시지마다 측정 개수가 달라 slam_toolbox 가 스캔을 버림 (`/map` 이 안 나옴) | `/scan` → 1° 간격 360 점 `/scan_fixed` 로 다시 샘플링 | SLAM 정상 동작 (Nav2 는 raw `/scan`) |

## 검증

| 대상 | 방법 | 결과 |
|---|---|---|
| 전체 시나리오 | 하드웨어 없는 시뮬레이션 (가짜 팔 · 지도 기반 가상 라이다 · 가짜 캔 검출, `slam_nav2/sim/sim_demo.sh`) | 14단계 통과, 실기 전 버그 6개 발견 · 수정 |
| `bin_lidar_aligner.py` | 차동 구동 시뮬레이션, 잡음 · 벽 · 몸체 반사 포함 | 정렬 30/30, 벽만 있을 때 오인식 0/30 |
| `omx_ik.py` (mission) | 무작위 FK → IK 왕복 12,988 개 | 오차 1e-16 m |
| **IK 교차 검증** (시연 뒤) | 이 레포의 해석적 IK 두 벌을 URDF 기반 C++ FK 로 채점, 2000 개 목표 ([결과](https://github.com/hyu07311/omy-motion-planner/blob/main/motion_cpp_results/omx_ik/FINDINGS.md)) | mission `omx_ik.py`: URDF 와 1e-13 mm 안으로 일치.<br>`pick&place/.../omx_ik.py`: joint1 축 오프셋 12 mm 를 팔 반경으로 계산 → 위치 오차 0.024·sin(\|yaw\|/2) (yaw 70° 에서 약 14 mm). 캔을 정면에 두고 집어 yaw 가 작고, 놓기 오차는 통 반지름 95 mm 안이라 시연에서는 드러나지 않음 (분석 결과, 실기 미확인). 기존 단위 테스트는 같은 모델의 FK ↔ IK 왕복만 봐서 못 잡음 |
| **놓기 경로** (시연 뒤) | `arm_server` 놓기 계산을 그대로 재현, 통 위치 314 가지 (정렬 ±15° · 0.18~0.30 m 까지), 쥔 캔 포함 충돌 검사 ([결과](https://github.com/hyu07311/omy-motion-planner/blob/main/motion_cpp_results/tb3_drop/FINDINGS.md)) | 직접 이동 경로가 통에 닿는 경우 0 → 계획기 추가 불필요. URDF 메쉬상 접은 자세에서 link5 가 link2 에 10.9 mm 겹침 (실기 미확인) |

<p align="center"><img src="docs/architecture/ik_error.png" width="72%" alt="IK cross-validation error"></p>

<sub><b>Figure 3.</b> URDF 기준 C++ FK로 다시 채점한 IK 위치 오차 — grasp IK는 0.024·sin(|yaw|/2) 식을 그대로 따르고, mission IK(본인 작성)는 0.</sub>

## 자연어 운영 — 데스크톱 앱 + AI 에이전트 (시연 뒤)

`mission_node.py` 의 14단계를 수정 없이 ROS 서비스로 감싸고, rosbridge 로 연결한 데스크톱 앱(PySide6)에서
"캔 전부 치워줘" 처럼 말로 지시하면 LLM 에이전트(Claude, tool use)가 단계 순서와 실패 대응을 정한다.
에이전트가 쓸 수 있는 도구는 상태 조회 · 검증된 단계 실행 두 개뿐이고, 바퀴가 움직이는 단계는 앱에서 사람이 승인하며,
비상 정지 시 속도 명령 차단 · Nav2 목표 취소 후 재시도를 막는다.

mock 미션 서버로 8개 시나리오 자동 평가: **7/8 통과** (정상 · 집기 실패 복구 · 캔 없음 · 중간 이어하기 · 승인 거절 ·
비상 정지 · 능력 밖 명령). 실패 1건은 "캔 전부" 에서 개수를 모를 때의 종료 조건이 프롬프트에 없어 2개 수거 후 되물은 경우
([결과표](ops/eval/RESULTS.md)). 실기에서는 아직 안 돌려 봄.

## 실행

| 단계 | 명령 | 설명 |
|---|---|---|
| 맵핑 (한 번) | `~/slam_nav2/map_drive.sh` | 라이다 SLAM + 키보드 운전, `m` / 종료 시 지도 저장 |
| 웨이포인트 (한 번) | 맵핑 중 또는 `~/slam_nav2/nav_drive.sh` | 로봇을 세우고 `h` START · `t` TRASH · `b` BIN |
| **시연** | **`~/nav2_start`** (= `slam_nav2/nav2_start`, 홈에 복사) | 배터리 · 모터 인식 확인 → `demo.sh` → Enter → 시나리오 |
| 일부 단계만 | `~/slam_nav2/demo.sh go_bin align drop stow` | 리허설 |
| 주행만 / 시뮬레이션 | `~/nav2_start drive` / `~/nav2_start sim` | 팔 · 카메라 없이 / 하드웨어 없이 전체 점검 |
| 카메라 점검 | `~/slam_nav2/camera_check.sh [look]` | D435i + YOLO 박스 + 뎁스 + 라이다 정면 거리 |

시연장에는 인터넷이 없다고 가정 — 모든 노드는 로컬 모델 · 설정만 사용 (YOLO `YOLO_OFFLINE=1`).
배터리는 충전 후 (약 12.2 V) 사용 권장 — 11.8 V 이하에서 모터 시작 순간 통신이 끊긴 적 있음.

## 하드웨어

ROBOTIS [TurtleBot3 Manipulation](https://emanual.robotis.com/docs/en/platform/turtlebot3/manipulation/) 구성에 Orin 과 D435i 를 더함.

| 항목 | 내용 |
|---|---|
| 플랫폼 | TurtleBot3 Waffle Pi |
| 매니퓰레이터 | OpenMANIPULATOR-X (4축 + 그리퍼) |
| 메인 보드 | Jetson Orin Nano Super (JetPack 6.2.1) — SLAM · Nav2 · YOLO · MoveIt · 정렬 · 시나리오 전부 |
| 모터 제어 | OpenCR — Orin 명령을 다이나믹셀 (팔 · 그리퍼 · 바퀴) 로 |
| 라이다 | LDS-03 → SLAM · Nav2 · 쓰레기통 정렬 |
| 뎁스 카메라 | Intel RealSense D435i, OMX 손목 장착 ([로보티즈 마운트](https://emanual.robotis.com/docs/en/platform/openmanipulator_x/ros_perceptions/)) → YOLO 인식 · 거리 |

새 하드웨어 (Orin · OpenCR · 팔 교체) 설정 정리: [`patches/README_new_arm.md`](pick%26place/omx_cola_grasp/patches/README_new_arm.md)

## 저장소 구성

| 폴더 | 내용 |
|---|---|
| [`ops/`](ops/README.md) | (시연 뒤) 데스크톱 앱 · AI 에이전트 · 미션 서비스 래퍼 · mock · 시나리오 평가 |
| [`aruco/turtlebot3_mission/`](aruco/turtlebot3_mission/README.md) | **시나리오** (`mission_node`), 팔 서비스 (`arm_server`), 라이다 쓰레기통 정렬 (`bin_lidar_aligner`), OMX IK |
| [`slam_nav2/`](slam_nav2/README.md) | 맵핑 · Nav2 · 웨이포인트 · 시연 시작 (`demo.sh`, `nav2_start`) · 카메라 점검 · 시뮬레이션 (`sim/`) · 시연 지도 (`maps/`) |
| [`pick&place/`](pick%26place/README.md) | D435i + YOLO 캔 인식 → 집기 → 놓기 (`omx_cola_grasp`), 손목 카메라 보정 |
| [`yolo_coke/`](yolo_coke/README.md) | 코카콜라 캔 YOLO26n 학습 · TensorRT 변환 (그래프, 가중치, 로그) |
| [`aruco/turtlebot3_aruco/`](aruco/turtlebot3_aruco/README.md) | (사용 안 함) ArUco 인식 · 마커 정렬 — 라즈베리파이 고장 전 방식, 참고용 |
| [`pi_to_orin/`](pi_to_orin/) | TurtleBot3 + OMX + Orin 통합 세팅 가이드 (PDF) |
| [`docs/HISTORY.md`](docs/HISTORY.md) | 날짜순 진행 기록, 예전 ArUco 마커 배치 |
