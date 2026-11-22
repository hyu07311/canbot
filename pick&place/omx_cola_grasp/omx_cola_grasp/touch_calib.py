"""손끝 터치로 손목 카메라 위치 보정 (인터넷 불필요).

  1) 하드웨어 + realsense + 카메라 TF 켠 상태, 마커(ArUco DICT_4X4_50 ID 0)가 보이는 자세에서:
       ros2 run omx_cola_grasp touch_calib measure --size 0.060
     -> 카메라로 잰 마커 중심(link1)과 그때의 link5 자세, 현재 카메라 TF 저장
  2) ros2 run omx_cola_grasp arm_off   (준비 자세 -> 토크 OFF)
  3) 손으로 팔을 움직여 그리퍼 두 손가락 끝의 가운데를 마커 정중앙에 대고 잡은 채로:
       ros2 run omx_cola_grasp touch_calib touch
     -> OpenCR 관절값(읽기만) -> 손끝 위치 -> 차이를 카메라 위치(link5 기준)에 반영한 새 값 출력·저장

카메라 각도(roll/pitch/yaw)는 그대로 두고 위치만 보정. 각도는 handeye_calib 로 구함.
"""
import argparse
import json
import os
import sys

import numpy as np

from omx_cola_grasp.omx_ik import fk

STATE = os.path.expanduser('~/.ros/touch_calib_measure.json')
OUT = os.path.expanduser('~/omx_backup/omx_cola_grasp/config/camera_calibration.json')


def measure(a):
    import rclpy
    from scipy.spatial.transform import Rotation as R
    from omx_cola_grasp.handeye_calib import HandEyeCalib, object_points, tf_to_mat
    rclpy.init()
    n = HandEyeCalib()
    n.set_parameters([rclpy.parameter.Parameter('frames_per_pose', value=20)])
    n.obj = object_points(a.size, a.cyl_radius)
    while n.K is None or n.js is None:
        rclpy.spin_once(n, timeout_sec=0.1)
    while not (n.tfb.can_transform('link1', 'd435i_color_optical_frame', rclpy.time.Time())
               and n.tfb.can_transform('link5', 'd435i_link', rclpy.time.Time())):
        rclpy.spin_once(n, timeout_sec=0.1)
    m = n.measure()
    if m is None:
        sys.exit('마커 ID 0 이 안 보임')
    T_l1_opt = tf_to_mat(n.tfb.lookup_transform('link1', 'd435i_color_optical_frame', rclpy.time.Time()))
    T_l1_l5 = tf_to_mat(n.tfb.lookup_transform('link1', 'link5', rclpy.time.Time()))
    T_l5_cam = tf_to_mat(n.tfb.lookup_transform('link5', 'd435i_link', rclpy.time.Time()))
    P = (T_l1_opt @ np.r_[m[1], 1])[:3]
    rpy = R.from_matrix(T_l5_cam[:3, :3]).as_euler('xyz')
    json.dump({'P_link1': P.tolist(), 'T_l1_l5': T_l1_l5.tolist(),
               'cam_xyz': T_l5_cam[:3, 3].tolist(), 'cam_rpy': rpy.tolist()}, open(STATE, 'w'), indent=1)
    print('마커 중심 (link1, 지금 카메라 값 기준): x=%.4f y=%.4f z=%.4f' % tuple(P))
    print('저장:', STATE, '\n다음: arm_off -> 손끝을 마커 중앙에 대고 -> touch_calib touch')
    n.destroy_node()
    rclpy.try_shutdown()


def touch(a):
    from omx_cola_grasp.robot_tools import opencr_read
    st = json.load(open(STATE))
    s = opencr_read()
    if s['torque_joints'] != 0:
        print('경고: 팔 토크가 켜져 있음 (arm_off 먼저)')
    x, y, z, _ = fk(s['q'])
    tip, P = np.array([x, y, z]), np.array(st['P_link1'])
    d = tip - P
    print('손끝 (link1): x=%.4f y=%.4f z=%.4f' % tuple(tip))
    print('카메라 추정: x=%.4f y=%.4f z=%.4f' % tuple(P))
    print('차이 (손끝-카메라) [cm]: 앞 %+.1f  왼쪽 %+.1f  위 %+.1f' % tuple(d * 100))
    R15 = np.array(st['T_l1_l5'])[:3, :3]
    xyz = np.array(st['cam_xyz']) + R15.T @ d
    rpy = st['cam_rpy']
    out = {'parent': 'link5', 'child': 'd435i_link', 'method': 'fingertip touch (translation), rotation kept',
           'cam_x': round(float(xyz[0]), 4), 'cam_y': round(float(xyz[1]), 4), 'cam_z': round(float(xyz[2]), 4),
           'cam_roll': round(rpy[0], 4), 'cam_pitch': round(rpy[1], 4), 'cam_yaw': round(rpy[2], 4),
           'touch_minus_camera_cm': [round(v * 100, 2) for v in d]}
    if a.save:
        json.dump(out, open(OUT, 'w'), indent=2)
        print('저장:', OUT)
    print('적용: grasp.launch.py / system.launch.py 인자 ' +
          ' '.join(f'{k}:={out[k]}' for k in ('cam_x', 'cam_y', 'cam_z', 'cam_roll', 'cam_pitch', 'cam_yaw')))


def main(argv=None):
    ap = argparse.ArgumentParser(prog='touch_calib')
    sub = ap.add_subparsers(dest='cmd', required=True)
    m = sub.add_parser('measure')
    m.add_argument('--size', type=float, default=0.060, help='마커 검은 테두리 바깥 끝~끝 [m]')
    m.add_argument('--cyl-radius', type=float, default=0.0, help='원통에 붙였으면 반지름 [m]')
    t = sub.add_parser('touch')
    t.add_argument('--save', action='store_true', help='config/camera_calibration.json 에 저장')
    import rclpy.utilities
    a = ap.parse_args(rclpy.utilities.remove_ros_args(argv or sys.argv)[1:])
    measure(a) if a.cmd == 'measure' else touch(a)
