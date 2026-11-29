#!/usr/bin/env python3
"""OpenCR 관절 · 바퀴 토크를 직접 끈다 (bringup 이 강제 종료돼 토크가 켜진 채 남았을 때).
  python3 ~/slam_nav2/scripts/torque_off.py
bringup(ros2_control_node)이 포트를 쓰고 있으면 아무것도 하지 않는다."""
import subprocess
import sys
import time

from dynamixel_sdk import PacketHandler, PortHandler

PORT, BAUD, ID = "/dev/ttyACM0", 1000000, 200
TORQUE_JOINTS, TORQUE_WHEELS = 199, 149   # opencr_control_table.hpp

if subprocess.run(["pgrep", "-f", "^/opt/ros/[^ ]*/ros2_control_node"], capture_output=True).returncode == 0:
    print("  bringup 이 아직 실행 중 → 토크 직접 끄기 생략")
    sys.exit(0)
port, pk = PortHandler(PORT), PacketHandler(2.0)
if not (port.openPort() and port.setBaudRate(BAUD)):
    print(f"  {PORT} 를 열 수 없음 (토크 상태 확인 못 함)")
    sys.exit(1)


def call(fn):
    for _ in range(3):
        port.clearPort()
        out = fn()
        if out[-2] == 0:
            return out
        time.sleep(0.05)
    return None


for a in (TORQUE_JOINTS, TORQUE_WHEELS):
    call(lambda: pk.write1ByteTxRx(port, ID, a, 0))
time.sleep(0.2)
j = call(lambda: pk.read1ByteTxRx(port, ID, TORQUE_JOINTS))
w = call(lambda: pk.read1ByteTxRx(port, ID, TORQUE_WHEELS))
port.closePort()
ok = j is not None and w is not None and j[0] == 0 and w[0] == 0
print("  토크 OFF 확인 (관절 · 바퀴)" if ok else f"  ✗ 토크 OFF 확인 실패 (관절 {j and j[0]}, 바퀴 {w and w[0]}) → 배터리 스위치를 끄세요")
sys.exit(0 if ok else 1)
