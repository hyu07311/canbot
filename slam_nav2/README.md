# slam_nav2 — TurtleBot3 SLAM + Nav2 실행 묶음 (ROS 2 Humble)

PC에서 TurtleBot3(waffle_pi, LDS-03)로 검증한 SLAM·Nav2·웨이포인트 주행 파일을 Orin에서 바로 쓰도록 모았다.
이전 지도와 웨이포인트는 넣지 않았다. Orin에서 새로 맵핑해서 시작한다.

**이 로봇의 구성** ([저장소 README](../README.md)): OpenCR(바퀴·팔)와 LDS-03 라이다는 **Orin에 USB로 연결**된다.
라즈베리파이는 고장으로 빠졌다 (2026-11-26) → ArUco 를 쓰는 파일(`slam_aruco.sh`, `nav2_aruco.sh`, `save_all.sh`,
`headless_map.sh`)은 쓰지 않는다. 시연 장소는 미리 맵핑해 두고 시연 때는 Nav2만 쓴다.

## 시뮬레이션 (하드웨어 없이 시연 전체 점검)

`~/slam_nav2/sim/sim_demo.sh` — demo.sh 와 같은 구성(Nav2 · MoveIt · grasp_node · arm_server · bin_lidar_aligner · mission_node 는 실제 코드)을
가짜 하드웨어(`use_fake_hardware`) + 가상 세계(`sim/sim_world.py`: 저장한 지도로 라이다 광선 계산, TRASH 앞 캔 · BIN 앞 쓰레기통, 가짜 캔 검출)로 실행.
`AUTO=1` 이면 Enter 없이 바로 시작. 2026-11-29: 실제 지도 · 웨이포인트로 14단계 전부 통과 (121 s).

## ★ 지금 쓰는 순서 (라이다만, Orin 하나)

| 순서 | 명령 (Orin 모니터의 데스크톱 터미널에서) | 하는 일 |
|---|---|---|
| 1. 맵핑 | `~/slam_nav2/map_drive.sh` | bringup + 라이다 + SLAM + **RViz 지도 실시간** + 이 터미널에서 키보드 운전. 끝(`q`)에 지도 저장 여부를 물음 |
| 2. 웨이포인트 | 맵핑 중 그대로, 또는 `~/slam_nav2/nav_drive.sh` (저장한 지도 + AMCL) | 로봇을 세우고 `h` START · `t` TRASH · `b` BIN → `waypoints.yaml` |
| 3. 시연 | `~/slam_nav2/demo.sh` | 전부 켜고 Enter → 시나리오 ([mission](../aruco/turtlebot3_mission/README.md)) |

켜기 전에 **배터리 ON → OpenCR RESET** (안 하면 `Not connected manipulator`). bringup 이 켜지면 OpenCR 이 팔을
대기 자세로 들어 올리고, 끌 때(`q` · Ctrl+C) 팔을 접은 자세로 옮긴 뒤 토크를 끈다 — 팔 주변을 비워 둘 것.
로그: `logs/<날짜_시각>_map|nav|demo/` (bringup · lidar · slam · nav2 ...).

`drive.py` 키 (꾹 누를 필요 없이 누르면 그 속도로 계속 감)

| 키 | 동작 |
|---|---|
| `w` / `x` | 전진 / 후진 (한 번 더 = 한 단계 빠르게, 3단계에 최고 속도) |
| `a` / `d` | 왼쪽 / 오른쪽 회전 (전진 중이면 곡선) |
| `s`, 스페이스 | 정지 |
| `1` `2` `3` | 최고 속도 0.10 / 0.18 / **0.26 m/s** (기본 3 = 와플파이 최대) |
| `h` `t` `b` | 지금 위치·방향을 START / TRASH / BIN 으로 저장 (같은 이름은 덮어씀, 이전 파일 `.bak`) |
| `p` | 지금 위치 보기 |
| `m` | 지금까지의 지도를 `maps/map.yaml` 로 저장 |
| `q` | 끝 |

- 빨리 맵핑하는 요령: 직선은 `3` 단계로 빠르게, **회전은 천천히**(SLAM 이 회전에 약함). 한 바퀴 돌아 출발점으로 돌아오면(루프) 지도가 반듯해진다.
- **TRASH**: 캔이 팔 앞 약 0.3~0.6 m 에 보이고 캔을 바라보는 방향. **BIN**: 쓰레기통 정면 약 0.4~0.6 m 앞, 통을 바라보는 방향
  (도착 후 라이다로 통을 찾아 다가간다. 통 양옆 0.3 m 안에 다른 물건을 두지 말 것).
- 맵핑 중에 찍은 웨이포인트도 저장한 지도와 좌표가 같다. 맵핑을 다시 하면 웨이포인트도 다시 찍는다.
- DDS 는 Orin 안에서만 통신한다 (`config/cyclonedds_local.xml`) → RViz 는 Orin 에 모니터를 연결해서 본다.

## 폴더 구성

| 경로 | 내용 |
|---|---|
| `map_drive.sh` · `nav_drive.sh` · `demo.sh` | ★ 맵핑 · 웨이포인트 찍기 · 시연 (위 표), 공용 함수 `common_run.sh` |
| `scripts/drive.py` | ★ 키보드 운전 + 웨이포인트 기록 + 지도 저장 |
| `env.sh` | ROS 환경, `ROS_DOMAIN_ID=30`, `TURTLEBOT3_MODEL`, `LDS_MODEL` (로봇이 바뀌면 여기만 수정) |
| `install_deps.sh` | slam_toolbox, Nav2, teleop 등 apt 설치 (처음 1회) |
| `slam.sh` | `scan_fix.py` + slam_toolbox 동시 실행 (맵핑) |
| `slam_aruco.sh [이름]` | `slam.sh` + Nav2(맵핑용) + 마커 기록 + 자율 탐색 (`w` 시작, 지도가 다 그려지면 자동 저장 · 종료) |
| `nav2_slam.sh` | 맵핑 중 Nav2 (SLAM 이 지도 제공, AMCL 없음, `config/nav2_explore_params.yaml` 느린 속도) |
| `headless_map.sh` · `install_headless.sh` | **화면 · 인터넷 없이 키보드만** 맵핑 (부팅 시 자동 대기, `w` 로 전부 켜고 탐색) — 시연 장소 맵핑은 이것으로 |
| `save_all.sh [이름]` | 지도 + 마커 지도 좌표(`maps/<이름>_markers.yaml`) + `waypoints.yaml` 한 번에 저장 |
| `nav2_aruco.sh [지도.yaml]` | Nav2 + ArUco 위치 보정(`aruco_localizer`) |
| `save_map.sh [이름]` | 지도를 `maps/<이름>.yaml`로 저장 (기본 `map`) |
| `nav2.sh [지도.yaml]` | Nav2 실행 (기본 `maps/map.yaml`) |
| `lidar.sh` | LDS-03 라이다 실행 (Orin USB, `config/lidar_lds03.yaml`) |
| `motor_on.sh` | 모터 토크 켜기 |
| `scripts/scan_fix.py` | `/scan` → `/scan_fixed` (360개, 1도 간격) 보정 |
| `scripts/auto_map.py [초]` | 라이다 기반 저속 자율 맵핑 주행 (기본 180초) |
| `scripts/goto_pin.py x,y[,yaw]` | 좌표로 Nav2 목표 전송 |
| `scripts/waypoint_nav.py` | 웨이포인트 저장·표시·순서 주행 (`waypoints.yaml`에 저장) |
| `config/slam_params.yaml` | slam_toolbox online_async 기본값 + `scan_topic: /scan_fixed` |
| `config/lidar_lds03.yaml` | coin_d4_driver 설정 (포트를 USB 고유 경로로, udev 별칭 불필요) |
| `config/nav2_params.yaml` | turtlebot3_navigation2 humble `waffle_pi.yaml` 원본 (Nav2는 `/scan` 사용) |
| `rviz/slam.rviz` | 맵핑용 RViz |
| `rviz/nav_waypoints.rviz` | Nav2 + 웨이포인트 표시용 RViz |
| `maps/` | 저장한 지도가 들어갈 곳 (비어 있음) |

## 0. 처음 한 번

```bash
cp -r slam_nav2 ~/            # 반드시 ~/slam_nav2 위치에 둔다
cd ~/slam_nav2
./install_deps.sh
echo 'source ~/slam_nav2/env.sh' >> ~/.bashrc
```

- Orin은 **JetPack 6 (Ubuntu 22.04)**이어야 ROS 2 Humble을 apt로 설치할 수 있다. JetPack 5(20.04)는 Docker나 소스 빌드가 필요하다.
- 로봇 bringup은 Orin에서 돌린다. OpenMANIPULATOR-X가 달린 로봇이라 OpenCR이 매니퓰레이션 펌웨어로 동작하므로
  `turtlebot3_bringup robot.launch.py` 대신 **`turtlebot3_manipulation_bringup base.launch.py`**(바퀴·팔, `/odom`·`/cmd_vel`)와
  **LDS-03 드라이버**를 따로 띄운다. `~/turtlebot3_ws`에 `turtlebot3_manipulation`(humble)과
  `coin_d4_driver`(https://github.com/ROBOTIS-GIT/coin_d4_driver)를 빌드해 둔다. `env.sh`는 이 워크스페이스가 있으면 자동으로 source한다.
  (Orin 확인 완료 2026-11-22: `coin_d4_driver` 빌드, `/scan` 10 Hz, bringup + 라이다 + slam.sh 로 `map→odom→base_footprint`, `base_scan` TF 와 `/map` 생성 확인)

## 1. 맵핑 (SLAM)

터미널마다 `source ~/slam_nav2/env.sh`가 된 상태여야 한다 (`.bashrc`에 넣었으면 자동).

| 터미널 | 명령 |
|---|---|
| 1 | `ros2 launch turtlebot3_manipulation_bringup base.launch.py` (OpenCR: 바퀴·팔) |
| 1' | `~/slam_nav2/lidar.sh` (LDS-03, Orin USB) |
| 2 | `~/slam_nav2/slam.sh` |
| 3 | `rviz2 -d ~/slam_nav2/rviz/slam.rviz` (화면이 있을 때) |
| 4 | `python3 ~/slam_nav2/scripts/auto_map.py 180` 또는 `ros2 run turtlebot3_teleop teleop_keyboard` |
| 4 | 다 그렸으면 `~/slam_nav2/save_map.sh` → `maps/map.yaml`, `maps/map.pgm` |

그 뒤 `slam.sh`를 Ctrl+C로 끈다.

## 1-1. 자율 탐색 맵핑 — 지도가 다 그려지면 자동 종료, ArUco 마커 = 맵의 끝 (시연 장소)

거치대(ID 3)와 마커(ID 0 쓰레기통, ID 1·2)를 **모두 붙인 상태**로 맵핑한다.

1. 출발점에서 시작하면 팔을 **기본 자세(home)** 로 옮기고, 90°씩 멈추며 제자리 한 바퀴 돌아 주변을 본다.
2. 지도에서 **아는 곳과 모르는 곳의 경계(frontier)** 를 찾아 **Nav2 로 하나씩 찾아간다** (맵핑용 느린 속도 0.12 m/s).
3. 가는 중 아직 안 간 마커가 1.6 m 안에 보이면 멈추고 → 마커 정면으로 이동 → `bin_aligner` 정렬로 0.35 m 앞까지 접근.
   그곳 = **맵의 끝**: 3초 멈춰 마커 지도 좌표 기록, **마커 바로 뒤쪽(폭 2 m, 4 m 깊이)은 더 탐색하지 않음**, 돌아서 계속.
4. **갈 수 있는 경계가 더 없으면 = 맵핑 완료.** 아직 못 본 마커가 있으면 최대 5분 동안 지도 곳곳에서 둘러보며 찾고,
   그다음 지도 · 마커 · 웨이포인트를 자동 저장하고 끝난다. (마커는 끝 표시일 뿐, 맵핑 완료 조건이 아님)

| 키 | 동작 |
|---|---|
| `w` | 탐색 시작 / 다시 시작 |
| `s` | 일시정지 |
| `q` | 지금 끝내고 저장 |
| Ctrl+C | 지도 저장 없이 중단 (마커 · 웨이포인트만 자동 저장) |

| 웨이포인트 | 마커 | 위치 |
|---|---|---|
| `START` | - | `slam_aruco.sh` 를 켠 자리 |
| `P1`, `P2` | ID 1, 2 | 마커 정면 0.60 m, 마커를 바라봄 |
| `TRASH` | ID 3 거치대 | 마커 정면 0.55 m (`stand_aligner` 가 마무리 정렬) |
| `BIN` | ID 0 쓰레기통 | 통 표면 정면 0.55 m |

순서는 발견한 순서이고, 특정 마커를 끝으로 정하지 않는다.

| 어디서 | 명령 |
|---|---|
| 라파 | `~/turtlebot/pi_tools/start_camera.sh` → `~/turtlebot/pi_tools/start_aruco.sh` |
| Orin 1 | `ros2 launch turtlebot3_manipulation_bringup base.launch.py` |
| Orin 2 | `~/slam_nav2/lidar.sh` |
| Orin 3 | **로봇을 출발점에 두고** `~/slam_nav2/slam_aruco.sh` → `w` |
| Orin 4 | `rviz2 -d ~/slam_nav2/rviz/slam.rviz` (주황 화살표 = 기록된 마커) |

- 결과: `maps/map.yaml/.pgm`, `maps/map_markers.yaml`, `waypoints.yaml` (기존 파일은 `.bak`).
- 탐색 시간 제한 900 s (`aruco_explore.py` 파라미터 `time_limit`). 접근에 3번 실패한 마커는 건너뛴다.
- 못 찾은 마커가 있으면 로그에 `미기록: ...` 으로 나온다. 그 마커는 웨이포인트가 없으니 위치를 확인하고 다시 맵핑하거나 `MANUAL=1` 로 기록.
- 직접 운전하며 기록만: `MANUAL=1 ~/slam_nav2/slam_aruco.sh` → teleop → `~/slam_nav2/save_all.sh` (마커 앞에서 2~3초 멈출 것).
- 팔 자세는 `aruco_explore.py` 파라미터 `arm_pose` (home / ready / 빈 값 = 안 움직임).

## 1-2. 화면 · 인터넷 없이 키보드만으로 맵핑 (시연 장소용)

모니터 · 인터넷 없이 **Orin 에 꽂은 USB 키보드**만으로 위 1-1 과정을 전부 한다. 터미널 · 로그인이 필요 없다.

**처음 한 번 (화면 · 인터넷 있을 때)**: `sudo ~/slam_nav2/install_headless.sh` → 이후 Orin 을 켜면 자동으로 키보드 대기.

| 키 | 동작 |
|---|---|
| `w` | (대기 중) **전부 시작**: 라파 카메라 · ArUco(SSH) → 바퀴 · 팔 bringup → 라이다 → SLAM → Nav2 → 마커 기록 → 팔 기본 자세 → 자율 탐색 (약 40~70초) · (일시정지 중) 다시 출발 |
| `s` | 일시정지 |
| `q` | 지금 끝내고 저장 → 전부 정상 종료 |
| `x` | 비상 중단: 저장 없이 즉시 정지 → 전부 종료 |

- 순서: 라파 · OpenCR 배터리 켜기 → OpenCR RESET → Orin 켜기 (부팅 1~2분) → **로봇을 출발점에 두고** `w`.
- **지도가 다 그려지면** 자동 저장 → 전부 종료 (팔은 접힌 자세로 옮긴 뒤 토크 꺼짐) → 다시 대기. 다시 `w` 를 누르면 새로 맵핑 (이전 결과는 `.bak`).
- 키보드 LED (있는 키보드만): Num = 대기, Num+Caps 빠른 깜빡 = 켜는 중, Caps = 탐색 중, Caps 느린 깜빡 = 일시정지, Scroll 깜빡 = 저장 · 종료 중, 셋 다 켜짐 = 완료, 셋 다 빠른 깜빡 = 오류.
- 로그: `~/slam_nav2/logs/<날짜_시각>/headless.log` (진행), 프로세스별 `*.log`. 나중에 화면을 연결해 확인.
- 서비스가 키보드를 독점하므로, 화면을 연결해 키보드로 작업할 때는 `sudo systemctl stop headless-map` (끄기: `sudo systemctl disable --now headless-map`).
- 화면이 있을 때 터미널에서 직접: `~/slam_nav2/headless_map.sh` (키 입력 후 엔터).
- 인터넷 불필요: 라파와는 유선(192.168.10.1 ↔ .2), 시간은 Orin chrony 로 동기화.

## 2. 자율주행 (Nav2)

ArUco 위치 보정까지 쓰려면 터미널 2 를 `~/slam_nav2/nav2_aruco.sh` 로 실행한다 (Nav2 + `aruco_localizer`).
로봇이 멈춰 있을 때 마커가 보이면 AMCL 위치와 비교해 3 cm / 2° 넘게 다르면 `/initialpose` 로 바로잡는다.
`mission_node` 는 마커 웨이포인트에 도착할 때마다 `/aruco_localizer/correct` 로 보정한다.


| 터미널 | 명령 |
|---|---|
| 1 | bringup + LDS-03 (맵핑 때와 같음, 켜 둔 상태 유지) |
| 2 | `~/slam_nav2/nav2.sh` (다른 지도: `~/slam_nav2/nav2.sh ~/slam_nav2/maps/이름.yaml`) |
| 3 | `rviz2 -d ~/slam_nav2/rviz/nav_waypoints.rviz` → **2D Pose Estimate**로 초기 위치 지정 |
| 4 | `python3 ~/slam_nav2/scripts/waypoint_nav.py markers` (RViz에 웨이포인트 표시) |
| 5 | 아래 주행 명령 |

```bash
python3 ~/slam_nav2/scripts/goto_pin.py 1.5,0.3 2.0,-1.0,90   # 좌표로 바로 이동
python3 ~/slam_nav2/scripts/waypoint_nav.py record            # RViz Publish Point로 클릭해 저장
python3 ~/slam_nav2/scripts/waypoint_nav.py list
python3 ~/slam_nav2/scripts/waypoint_nav.py run               # 저장 순서대로 전부
python3 ~/slam_nav2/scripts/waypoint_nav.py run W2 W1         # 지정한 것만
```

도착 방향(yaw, 도)은 `~/slam_nav2/waypoints.yaml`에서 직접 고친다.

## 주의 사항 (PC에서 겪은 문제)

- **SLAM은 반드시 `/scan_fixed`로 돌린다.** LDS-03은 메시지마다 측정 개수가 달라서 raw `/scan`을 쓰면 slam_toolbox가 스캔을 버리고 `/map`이 안 나온다. `slam.sh`가 알아서 처리한다. Nav2는 raw `/scan` 그대로 쓴다.
- **`LDS_MODEL=LDS-03`**: 틀리면 bringup이 `ld08_driver not found`로 죽는다. (`robot.launch.py` 사용 시. 이 로봇은 `coin_d4_driver` 를 직접 띄움)
- **SLAM은 1개만 실행**하고, 맵핑 후 Nav2를 켜기 전에 끈다.
- **auto_map·Nav2 주행 중에는 teleop을 끈다.** teleop은 키를 안 눌러도 0 속도를 계속 보낸다.
- **로봇이 안 움직이고 "Failed to make progress"만 반복** → 모터 토크 확인. `motor_on.sh` 는 `turtlebot3_bringup` 의 `/motor_power` 서비스용이고, 이 로봇(`turtlebot3_manipulation`)은 bringup 을 다시 켜면 토크가 켜진다 (배터리 전압 저하도 확인).
- **bringup을 재시작하면 Nav2도 재시작한다.** 남아 있던 Nav2가 움직이지 않고 거짓으로 "Goal succeeded"를 보고한 적이 있다. `waypoint_nav.py`는 AMCL 위치로 도착을 다시 확인한다(0.40 m).
- 장애물 회피 중 복구 동작이 너무 잦으면 `config/nav2_params.yaml`의 `required_movement_radius`를 0.5 → 0.15로 낮춰 시험해 볼 것 (미검증 제안).
- 로봇이나 라이다가 바뀌면 `env.sh`의 모델 값, `nav2_params.yaml`의 `robot_radius`(0.22)를 바꾼다. 측정 개수가 일정한 라이다라면 `slam_params.yaml`의 `scan_topic`을 `/scan`으로 바꾸고 `scan_fix.py` 없이 써도 된다.
