# omx_cola_grasp

TurtleBot3 Waffle Pi + OpenMANIPULATOR-X + **손목 장착** D435i 로 캔 집기 → 옆 받침대에 놓기 (ROS 2 Humble, Jetson Orin Nano).
**인터넷 없이 이 패키지 + 작업 공간 코드만으로 동작.** (YOLO 오프라인, 모델·메시·마커·패치 모두 로컬)

## 1. 실행 순서 (오프라인)

```bash
# 터미널 1: 전부 실행 (하드웨어·MoveIt·D435i·검출기·카메라 TF·grasp_node·RViz)
#   켜기 전: 12V 배터리 ON -> OpenCR RESET (팔이 인식 안 되면 "Not connected manipulator")
#   켤 때 OpenCR 펌웨어가 팔을 대기 자세로 들어 올림 -> 팔 주변 비우기
source ~/turtlebot3_ws/install/setup.bash
ros2 launch omx_cola_grasp system.launch.py            # rviz:=false 로 RViz 생략

# 터미널 2: 노드 확인 (각각 1개여야 함 — 남은 노드가 목표를 받아 팔을 움직인 적 있음)
ros2 node list | grep -E "^/cola_grasp$|^/move_group$"

# 집기 -> 받침대에 놓기
ros2 run omx_cola_grasp pick_place                     # 측정 + 계산만 (관찰 자세로만 이동)
ros2 run omx_cola_grasp pick_place --execute           # 실제 실행
ros2 run omx_cola_grasp pick_place --execute --off     # 끝나면 준비 자세 -> 전원 끄기

# 끝낼 때 (작업 안 할 때는 항상 토크 OFF)
ros2 run omx_cola_grasp arm_off                        # 준비 자세로 천천히 -> 바로 토크 OFF -> 확인
# 그다음 터미널 1 Ctrl+C. 남은 프로세스가 있으면:
bash ~/omx_backup/omx_cola_grasp/tools/stop_all.sh
```

| 명령 | 기능 |
|---|---|
| `arm_pose home` / `arm_pose ready` / `arm_pose j1 j2 j3 j4 --time 6` | 자세 이동 (천천히, 실제 도착까지 대기) |
| `arm_off` | 준비 자세(토크 꺼도 그대로 기대는 접힌 자세) → 바로 토크 OFF |
| `arm_status` | (하드웨어 꺼진 상태) 토크·관절·배터리 읽기 |
| `pick_place [--execute] [--off] [--can-height 0.135]` | 캔·받침대 측정 → 파라미터 설정 → 계산 → 실행 |
| `handeye_calib` | ArUco 핸드아이 보정 (팔만 움직임) → 카메라 **각도** |
| `touch_calib measure` → `arm_off` → `touch_calib touch --save` | 손끝 터치 보정 → 카메라 **위치** |

### pick_place 가 하는 일
1. 노드 중복 확인 → `home` 자세에서 캔 측정: 앞면(검출 15개 중앙값), 윗면 높이 → 바닥 = 윗면 − 캔 높이
2. 받침대 관찰 자세(기본 오른쪽 약 50°)에서 **흰 원통 받침대** 측정: 윗면 흰 점 → 원 맞춤으로 중심, 중앙값으로 높이
3. grasp_node 파라미터 설정: 집는 높이(캔 중심 +1.3 cm), `place_yaw_deg / place_radius / place_dz`
4. 계산만(`planned`) 통과 → `--execute` 면 실행 → `placed`

동작 순서 (grasp_node): 그리퍼 열기 → 캔 7 cm 앞 → 캔 위치 → **실제 도착 확인** → 닫기(닿은 위치 +2 mm만 조임, **빈손이면 중단**) → 5 cm 들기 → **그 자리에서 운반 높이(놓을 자리 + `place_approach` 8 cm)까지 위로** → 높이 유지한 채 받침대 위 → **수직으로 내려놓기**(받침대 위 0.5 cm) → 열기 → 뒤로 → home

실패 처리: 측정·계산 단계 실패 → home 자세, 전원 유지(바로 재시도). 실행 단계 실패 + `--off` → 준비 자세 → 전원 끔.
인식: 기본 COCO 모델은 캔을 cup 0.1~0.3 으로 봄 → 검출기 `conf_threshold` 0.25, 측정은 0.12 + 최대 10프레임 재시도. 검은 펩시캔보다 빨간 콜라캔이 잘 잡힘.

## 2. 구조
```
D435i(손목) 컬러 + 정렬 뎁스(480x270, 근거리 약 12 cm까지)
  └─ cola_detector (YOLO, target_class "cup,bottle", 가장 가까운 것, 뎁스 하위 15% = 투명/가장자리 배경 회피)
       └─ /cola/live_point  (검출만으로는 팔이 안 움직임)
pick_place ─ 측정·계산 ─ /cola/target_point ─ grasp_node (해석적 IK + MoveIt 충돌검사·실행) ─ /cola/grasp_status
TF: link5 ─(손목 카메라 보정값)─ d435i_link ─(realsense)─ d435i_color_optical_frame
```

## 3. 실물에서 확인한 값 (2026-11-22)
| 항목 | 값 |
|---|---|
| 그리퍼 방향 | **−0.010 = 열림, + = 닫힘** (URDF 설명과 반대). 빈손으로 끝까지 닫히면 **0.0154** |
| 손목 카메라 (`link5 → d435i_link`) | x 0.053, y 0.012, z 0.046 m, pitch 0.1248 rad(7.15°) — `config/camera_calibration.json` |
| 원래 로보티즈 값 | `0.070 0 0.052 0 0 0` (open_manipulator_perceptions/ar_pose.launch) |
| 준비 자세 | (0, −2.08, 1.52, 0.63) rad — 토크 꺼도 그대로 |
| home 자세 | (0, −1.57, 1.37, 0.26) rad |
| 그리퍼 모터 전류 제한 | 드라이버 GOAL_CURRENT 80 (약 215 mA) |
| 컨트롤러 완료 ≠ 모터 도착 | 프로파일 속도 때문에 늦게 도착 → `reach_tolerance` 0.05 rad까지 대기 |
| 물체 | 빈 캔(13.5 cm). 300 ml 페트병은 그리퍼보다 굵어 불가, 무거운 캔은 2번 모터 과부하 |

### 2번(어깨) 모터 과부하 주의
- 무거운 캔을 들고 팔을 뻗는 동작 반복 → LED 깜빡임, 팔이 내려 찍힘. **전원 껐다 켜면 해제.**
- 받침대 높이 차이가 커서 책상 바닥에 놓으려면 팔을 끝까지 뻗어야 함 → **옆에 받침대를 두는 방식** 권장.

## 4. 로보티즈 드라이버 로컬 수정 (필수)
`patches/turtlebot3_manipulation_hardware_shutdown.patch` — 종료 시 팔을 움직이거나 붙잡지 않고 **바로 토크 OFF**
(원래: 접는 자세로 이동 + 3초 대기). 원본: `patches/opencr.cpp.orig`
```bash
cd ~/turtlebot3_ws/src/turtlebot3_manipulation && patch -p1 < ~/omx_backup/omx_cola_grasp/patches/turtlebot3_manipulation_hardware_shutdown.patch
cd ~/turtlebot3_ws && colcon build --symlink-install --packages-select turtlebot3_manipulation_hardware
```
(이미 적용되어 있음. 다시 받은 소스에만 적용)

## 5. 카메라 보정 (오프라인)
마커: `markers/aruco_4x4_50_id0_60mm_A4.png` (A4 100% 인쇄, 50 mm 기준선 확인). ArUco 코드는 hyu07311/turtlebot3 turtlebot3_aruco 에서 보정용만 가져옴.
1. **각도**: 마커를 팔 앞 30~45 cm에 고정 → 마커가 보이는 자세에서 `ros2 run omx_cola_grasp handeye_calib --ros-args -p marker_size:=0.060 -p cyl_radius:=0.0`
   (팔만 15자세 천천히 이동. 위치값은 회전 폭이 작아 부정확 → **각도만** 사용)
2. **위치**: 마커를 팔이 닿는 곳(약 30 cm)에 → `touch_calib measure` → `arm_off` → 손끝(두 손가락 끝 가운데)을 마커 중앙에 대고 `touch_calib touch --save`
3. 결과를 `launch/grasp.launch.py` 의 `cam_*` 기본값(또는 실행 인자)에 반영

## 6. 파라미터 (config/grasp_params.yaml 주요 값)
| 이름 | 값 | 설명 |
|---|---|---|
| `gripper_open / gripper_close` | −0.010 / 0.019 | 실물 방향 |
| `grip_squeeze` | 0.002 | 닿은 위치에서 더 조이는 양 |
| `gripper_empty_pos / tol` | 0.0154 / 0.0015 | 빈손 판정 |
| `grasp_depth_offset` | 0.033 | 손가락 끝을 캔 중심보다 더 깊이 |
| `grasp_z_offset` | 0.02 | (pick_place 가 캔 높이로 자동 설정) |
| `lift_height` | 0.05 | |
| `reach_tolerance / lift_tolerance` | 0.05 / 0.15 rad | 실제 도착 판정 (들 때는 처짐 허용) |
| `place_*` | | pick_place 가 자동 설정 |
| `velocity_scaling` | 0.3 | MoveIt 속도 30% |

## 7. 남은 일
- [ ] 커스텀 `best.pt` → TensorRT (`yolo export model=best.pt format=engine half=True`) 후 `model_path`, `target_class` 교체
- [ ] 2번 모터 전류 감시·자동 정지
- [ ] 캔 높이 자동 측정 (지금 `--can-height`)
- [ ] mission_node (Nav2 이동 + 집기·놓기) 실물 테스트
