# aruco — ArUco 마커 인식 · 쓰레기통 정렬 · 시연 시나리오

전체 프로젝트 개요·하드웨어·보드 역할은 [저장소 README](../README.md) 참고.

## 이 폴더에서 하는 일

- **라즈베리파이**: Pi 카메라 영상으로 ArUco 마커를 인식해 `/aruco/*` 발행 (라파의 역할은 이것만)
- **Orin**: 인식 결과로 쓰레기통 앞 정렬(`bin_aligner`), 캔 거치대 앞 정렬(`stand_aligner`), 마커로 위치 보정(`marker_mapper` · `aruco_localizer`), 시연 시나리오 진행(`mission_node`), 팔 서비스(`arm_server`)

| 마커 ID | 위치 | 크기 | 용도 |
|---|---|---|---|
| 0 | 원형 쓰레기통 | 60 mm (원통 곡면 보정) | 쓰레기통 앞 정렬 → 투입 |
| 1, 2 | 주요 포인트 | 80 mm | 이동 중 위치 정확도 보정 |
| 3 | 콜라캔 거치대 | 80 mm | 거치대 접근 정확도 보정 |

집는 순간 손목의 D435i 시야는 그리퍼와 캔에 가려지기 때문에, 마커 인식은 몸체에 고정된 Pi 카메라로 따로 합니다.

## 구조

| 폴더 | 내용 | 상태 |
|---|---|---|
| [`turtlebot3_aruco`](turtlebot3_aruco/README.md) | 마커 인식 노드(원통 곡면 보정, 라파에서 실행), 쓰레기통 · 캔 거치대 정렬 노드(+직진, Orin), 인쇄물 | 코드 작성 · 시뮬레이션 검증, 실기 테스트 전 |
| [`turtlebot3_mission`](turtlebot3_mission/README.md) | `mission_node` (12단계 · 재시도 · 안전 정지), `arm_server` (MoveIt · 그리퍼 · grasp_node 연동), OMX IK | 코드 작성 · 로직 검증, 실기 테스트 전 |

## 진행 상황

- [x] ArUco 마커 인식 노드 · 인쇄물
- [x] 쓰레기통 정렬 노드 (시뮬레이션 45/45 수렴)
- [x] 전체 시나리오 상위 노드 · 팔 서비스 코드 (로직 검증)
- [x] 라파 ↔ Orin 유선 연동 (192.168.10.1 ↔ 192.168.10.2, Cyclone DDS)
- [x] Pi 카메라 캘리브레이션 · 라파에서 마커 인식 확인 (`pi_tools/start_camera.sh` → `pi_tools/start_aruco.sh`)
- [x] `aruco_node.py` 라파용으로 수정 (raw 영상 직접 인식, ID 3 = 캔 거치대 `/aruco/stand_pose`)
- [x] 캔 거치대(ID 3) 정렬 노드 `stand_aligner` + `mission_node` 'approach' 단계 (시뮬레이션 ±5 cm 39/40, ±10 cm 36/40)
- [x] 마커로 위치 보정 코드: 맵핑 중 마커 지도 좌표 기록 · 웨이포인트 자동 생성(`marker_mapper`), 주행 중 AMCL 보정(`aruco_localizer`), `mission_node` 마커 지점 보정
- [x] SLAM 자율 탐색 `aruco_explore` (`w` 시작, frontier 를 Nav2 로 탐색 → 지도가 다 그려지면 자동 저장·종료, 마커 = 맵의 끝(접근 후 그 뒤쪽 탐색 안 함), 팔 기본 자세)
- [x] 화면 · 인터넷 없이 키보드만 맵핑 (`slam_nav2/headless_map.sh`, systemd 부팅 대기)
- [ ] 시연 장소 맵핑 (`~/slam_nav2/slam_aruco.sh`) · 위치 보정 실기 확인
- [ ] 캔 거치대 정렬 실기 테스트 (`can_offset` 실측)
- [ ] 쓰레기통 정렬 실기 테스트 · 놓기
- [ ] 집기는 [`pick&place`](../pick%26place/README.md) 결과(그리퍼 방향·도착 확인·카메라 보정)에 맞춰 `arm_server` 연동
- [ ] 복도 리허설
