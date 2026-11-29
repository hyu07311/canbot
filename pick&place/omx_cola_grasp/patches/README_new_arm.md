# 새 하드웨어(2026-11-26) 설정 — 새 Orin · 새 OpenCR · 다른 팀이 조립한 팔

## 1. 모터 설정 (한 번만, U2D2 로 직접)
- 모터 7개(바퀴 ID 1·2 = XM430-W210, 팔 ID 11~15 = XM430-W350, 1 Mbps)의 **Return Delay Time(주소 9) 250 → 0**.
  공장값 250(500 µs)이면 OpenCR 응답이 약 27 ms 로 느려져(정상 1 ms) 팔이 떨리고 드라이버가 죽는다.
- U2D2 사용 시: broadcastPing 은 실패하므로 ID 를 하나씩 ping. OpenCR 이 같은 버스에 붙어 있으면 읽은 값이 섞인다.
  U2D2 를 뺀 뒤 OpenCR 이 멈추면 RESET.

## 2. OpenCR 펌웨어
- 공장 출하 OpenCR 은 터틀봇 펌웨어가 없음 → `turtlebot3_manipulation` (ROS2, V230127R1) 업로드.
- 업로더 `opencr_ld_shell_arm` 은 32비트용이라 Orin(aarch64)에서 안 돈다 →
  ROBOTIS-GIT/OpenCR `arduino/opencr_develop/opencr_ld_shell` 소스를 `gcc -o opencr_ld_shell main.c opencr_ld.c serial_posix.c msg/msg.c` 로 빌드해
  `./opencr_ld_shell /dev/ttyACM0 115200 turtlebot3_manipulation.opencr 1`.

## 3. 드라이버 패치 `turtlebot3_manipulation_hardware_new_arm.patch`
`cd ~/turtlebot3_ws/src/turtlebot3_manipulation/turtlebot3_manipulation_hardware && git apply -p1 이파일` (또는 patch -p1) 후 colcon build.
- `opencr.cpp`: 관절 조립 오프셋(`~/.ros/omx_joint_offsets.yaml`) 읽기/쓰기 반영 + 종료 시 바로 토크 OFF(예전 shutdown 패치 포함)
- `dynamixel_sdk_wrapper.cpp`: 요청 전 수신 버퍼 비우기 + **응답을 직접 수신**(넉넉한 힙 버퍼, 길이 상한 1100 · ID · CRC 검사, 50 ms 타임아웃).
  SDK readTxRx/writeTxRx 는 패킷 머리의 길이값만큼 고정 버퍼에 써서, OpenCR 이 잠깐 멎으면(2026-11-27 배터리 주행 시작 순간) 늦은 응답으로 버퍼가 넘쳐 죽었다.
  깨진 · 엉뚱한 패킷 20,000개 퍼징(ASan)에서 크래시 0, 실제 OpenCR 344바이트 읽기 500/500 성공(평균 1.2 ms).
- `turtlebot3_manipulation_system.cpp`: 바뀐 명령만 전송(1초마다 강제 재전송), 하트비트 0.2초마다

## 4. 관절 오프셋 `omx_joint_offsets.yaml` → `~/.ros/`
이 팔은 joint1 이 180°, joint3 가 46° 틀어져 조립됨. 다시 잴 때: 토크 OFF, 손으로 ready 자세(접은 자세)로 맞추고
`python3 tools/set_joint_offsets.py` (bringup 꺼진 상태).

## 5. 그리퍼 방향 (config/grasp_params.yaml)
새 팔은 **+ = 열림, − = 닫힘** (이전 팔과 반대). open +0.010, close −0.019, 빈손 끝까지 −0.0147(실측). 이전 값: `grasp_params.yaml.bak_old_arm`.

## 6. YOLO TensorRT 엔진
엔진은 만든 기기 전용 → 새 Orin 에서 `YOLO('yolo26n.pt').export(format='engine', half=True)` 로 다시 만듦 (약 12분).
