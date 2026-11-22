"""팔 자세 이동 / 전원 끄기 / 상태 확인 명령.

  ros2 run omx_cola_grasp arm_pose home              # 이름 있는 자세 (home, ready)
  ros2 run omx_cola_grasp arm_pose 0 -1.055 1.123 0.15 --time 6
  ros2 run omx_cola_grasp arm_off                    # 준비 자세로 천천히 -> 바로 토크 OFF -> 확인
  ros2 run omx_cola_grasp arm_status                 # (하드웨어 꺼진 상태) 토크·관절·배터리
"""
import argparse
import sys

import rclpy

from omx_cola_grasp.robot_tools import POSES, ArmMover, opencr_read, stop_hardware_node


def pose_main(argv=None):
    ap = argparse.ArgumentParser(prog='arm_pose')
    ap.add_argument('pose', nargs='+', help='home | ready | j1 j2 j3 j4 [rad]')
    ap.add_argument('--time', type=float, default=6.0, help='이동 시간 [s] (천천히)')
    a = ap.parse_args(rclpy.utilities.remove_ros_args(argv or sys.argv)[1:])
    q = POSES[a.pose[0]] if len(a.pose) == 1 else [float(v) for v in a.pose]
    rclpy.init()
    node = rclpy.create_node('arm_pose')
    try:
        final = ArmMover(node).move(q, a.time)
        print('도착:', ' '.join(f'{v:+.3f}' for v in final))
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def off_main(argv=None):
    ap = argparse.ArgumentParser(prog='arm_off')
    ap.add_argument('--time', type=float, default=6.0)
    a = ap.parse_args(rclpy.utilities.remove_ros_args(argv or sys.argv)[1:])
    rclpy.init()
    node = rclpy.create_node('arm_off')
    try:
        final = ArmMover(node).move(POSES['ready'], a.time)
        print('준비 자세 도착:', ' '.join(f'{v:+.3f}' for v in final))
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    stop_hardware_node()
    s = opencr_read()
    print(f"토크: 팔={s['torque_joints']} 바퀴={s['torque_wheels']} (0=꺼짐), "
          f"관절: {' '.join(f'{v:+.3f}' for v in s['q'])}, 배터리 {s['battery_v']:.2f} V")


def status_main(argv=None):
    s = opencr_read()
    print(f"토크: 팔={s['torque_joints']} 바퀴={s['torque_wheels']} (0=꺼짐)")
    print('관절 [rad]:', ' '.join(f'{v:+.3f}' for v in s['q']))
    print(f"배터리: {s['battery_v']:.2f} V")
