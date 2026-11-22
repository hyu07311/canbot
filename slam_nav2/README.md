# slam_nav2 — TurtleBot3 SLAM + Nav2 실행 묶음 (ROS 2 Humble)

PC에서 TurtleBot3(waffle_pi, LDS-03)로 검증한 SLAM·Nav2·웨이포인트 주행 파일을 Orin에서 바로 쓰도록 모았다.
이전 지도와 웨이포인트는 넣지 않았다. Orin에서 새로 맵핑해서 시작한다.

**이 로봇의 구성** ([저장소 README](../README.md)): OpenCR(바퀴·팔)와 LDS-03 라이다는 **Orin에 USB로 연결**되고,
라즈베리파이는 Pi 카메라 + ArUco 인식만 한다. 시연 장소는 미리 맵핑해 두고 시연 때는 Nav2만 쓴다.

## 폴더 구성

| 경로 | 내용 |
|---|---|
| `env.sh` | ROS 환경, `ROS_DOMAIN_ID=30`, `TURTLEBOT3_MODEL`, `LDS_MODEL` (로봇이 바뀌면 여기만 수정) |
| `install_deps.sh` | slam_toolbox, Nav2, teleop 등 apt 설치 (처음 1회) |
| `slam.sh` | `scan_fix.py` + slam_toolbox 동시 실행 (맵핑) |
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

## 2. 자율주행 (Nav2)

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
