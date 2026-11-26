#!/usr/bin/env python3
"""지금 팔 자세를 기준 자세로 삼아 관절별 조립 오프셋을 저장 (모터 혼이 틀어져 조립된 팔 보정).

  python3 set_joint_offsets.py                 # 지금 자세 = ready (0, -2.08, 1.52, 0.63) 로 보고 저장
  python3 set_joint_offsets.py --pose home     # 지금 자세 = home (0, -1.57, 1.37, 0.26)
  python3 set_joint_offsets.py --show          # 저장된 값 · 지금 관절값만 보기

반드시 하드웨어 노드(bringup)가 꺼진 상태, 토크 OFF 로 팔을 손으로 기준 자세에 맞춘 뒤 실행.
결과: ~/.ros/omx_joint_offsets.yaml  "ticks: [j1, j2, j3, j4]"  (실제 = 모터 틱 + offset)
turtlebot3_manipulation_hardware(opencr.cpp, 로컬 수정)와 omx_cola_grasp robot_tools 가 이 파일을 읽는다.
"""
import argparse
import math
import os
import shutil
import time

from dynamixel_sdk import PacketHandler, PortHandler

POSES = {'ready': [0.0, -2.08, 1.52, 0.63], 'home': [0.0, -1.57, 1.37, 0.26]}
FILE = os.path.expanduser('~/.ros/omx_joint_offsets.yaml')
ADDR = (224, 228, 232, 236)


def read_ticks(n=10):
    p = PortHandler('/dev/ttyACM0')
    if not p.openPort() or not p.setBaudRate(1000000):
        raise SystemExit('/dev/ttyACM0 열기 실패 (bringup 이 켜져 있으면 끄기)')
    h = PacketHandler(2.0)
    try:
        if h.read1ByteTxRx(p, 200, 199)[0]:
            raise SystemExit('팔 토크가 켜져 있음 → 토크를 끄고 손으로 자세를 맞춘 뒤 실행')
        rows = []
        for _ in range(n):
            row = []
            for a in ADDR:
                t, res, _ = h.read4ByteTxRx(p, 200, a)
                if res != 0:
                    raise SystemExit('관절값 읽기 실패 (전원 · OpenCR RESET 확인)')
                row.append(t - (1 << 32) if t >= (1 << 31) else t)
            rows.append(row)
            time.sleep(0.05)
        return [sorted(r[i] for r in rows)[n // 2] for i in range(4)]
    finally:
        p.closePort()


def rad_to_tick(r):
    return int(round(r * 2048 / math.pi + 2048))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--pose', choices=POSES, default='ready')
    ap.add_argument('--show', action='store_true')
    a = ap.parse_args()
    raw = read_ticks()
    old = open(FILE).read().strip() if os.path.exists(FILE) else '(없음)'
    print(f'저장된 값: {old}')
    print(f'지금 모터 틱: {raw}')
    if a.show:
        return
    ref = POSES[a.pose]
    off = [rad_to_tick(r) - t for r, t in zip(ref, raw)]
    if os.path.exists(FILE):
        shutil.copy(FILE, FILE + '.bak')
    os.makedirs(os.path.dirname(FILE), exist_ok=True)
    with open(FILE, 'w') as f:
        f.write(f'# set_joint_offsets.py {time.strftime("%Y-%m-%d %H:%M")}: 지금 자세 = {a.pose} {ref}\n')
        f.write(f'# 모터 틱 {raw}\n')
        f.write(f'ticks: [{", ".join(str(v) for v in off)}]\n')
    print(f'기준 자세 {a.pose} {ref}')
    print(f'오프셋 [틱]: {off}  (도: {[round(v * 180 / 2048, 1) for v in off]})  → {FILE}')


if __name__ == '__main__':
    main()
