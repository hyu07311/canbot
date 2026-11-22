"""손목 D435i 핸드아이 보정 (eye-in-hand). 로봇 몸체는 그대로, 팔만 움직임.

ArUco 인식 부분은 hyu07311/turtlebot3 의 turtlebot3_aruco/aruco_node.py 에서 보정에 필요한 것만 가져옴:
  DICT_4X4_50, ID 0 (쓰레기통 마커, 60 mm), 원통 곡면 보정(object_points), SOLVEPNP_IPPE.

흐름
  1. 현재 자세(마커가 보이는 '보는 자세')를 기준으로 작은 관절 변화를 준 자세들로 천천히 이동
  2. 각 자세에서 멈춘 뒤 마커 자세(카메라 기준)와 link1->link5 자세를 기록
  3. cv2.calibrateHandEye 로 link5 -> 컬러 광학 프레임 계산 -> link5 -> d435i_link 로 변환
  4. 지금 쓰는 값(로보티즈 0.070 0 0.052)과 보정값으로 각각 마커 위치의 흩어짐을 비교

실행 (하드웨어 + realsense + camera TF 실행 중, MoveIt 불필요):
  ros2 run omx_cola_grasp handeye_calib --ros-args -p marker_size:=0.060 -p cyl_radius:=0.095
  평평한 곳에 붙인 마커면 cyl_radius:=0.0
"""
import json
import os
import time

import cv2
import numpy as np
import rclpy
import tf2_ros
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from cv_bridge import CvBridge
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from scipy.spatial.transform import Rotation as R
from sensor_msgs.msg import CameraInfo, Image, JointState
from trajectory_msgs.msg import JointTrajectoryPoint

JOINTS = ['joint1', 'joint2', 'joint3', 'joint4']
# 기준 자세에 더할 관절 변화 [rad] (j1 좌우, j2/j3 앞뒤·높이, j4 손목 숙임). 작게 유지.
OFFSETS = [
    (0, 0, 0, 0),
    (0.15, 0, 0, 0), (-0.15, 0, 0, 0), (0.28, 0, 0, 0), (-0.28, 0, 0, 0),
    (0, 0, 0, 0.18), (0, 0, 0, -0.15),
    (0.15, 0, 0, 0.15), (-0.15, 0, 0, 0.15), (0.15, 0, 0, -0.12), (-0.15, 0, 0, -0.12),
    (0, 0.12, -0.12, 0), (0, -0.12, 0.12, 0),
    (0.12, 0.10, -0.05, 0.10), (-0.12, -0.10, 0.10, -0.08),
]


def object_points(size, cyl_radius):
    """(turtlebot3_aruco 에서 가져옴) 마커 네 모서리 3D 좌표 (좌상, 우상, 우하, 좌하). 곡면이면 현 폭."""
    if cyl_radius:
        theta = size / cyl_radius
        w = 2 * cyl_radius * np.sin(theta / 2)
    else:
        w = size
    h = size
    return np.array([[-w / 2, h / 2, 0], [w / 2, h / 2, 0],
                     [w / 2, -h / 2, 0], [-w / 2, -h / 2, 0]], np.float64)


def make_detector():
    """(turtlebot3_aruco 에서 가져옴) OpenCV 4.5 / 4.7+ 모두 지원."""
    d = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    if hasattr(cv2.aruco, 'ArucoDetector'):
        p = cv2.aruco.DetectorParameters()
        p.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        return cv2.aruco.ArucoDetector(d, p).detectMarkers
    p = cv2.aruco.DetectorParameters_create()
    p.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    return lambda g: cv2.aruco.detectMarkers(g, d, parameters=p)


def tf_to_mat(t):
    q, p = t.transform.rotation, t.transform.translation
    T = np.eye(4)
    T[:3, :3] = R.from_quat([q.x, q.y, q.z, q.w]).as_matrix()
    T[:3, 3] = [p.x, p.y, p.z]
    return T


def mat(Rm, t):
    T = np.eye(4)
    T[:3, :3] = Rm
    T[:3, 3] = np.ravel(t)
    return T


class HandEyeCalib(Node):
    def __init__(self):
        super().__init__('handeye_calib')
        p = self.declare_parameter
        p('marker_id', 0)
        p('marker_size', 0.060)          # 검은 테두리 바깥 끝~끝 실측값 [m]
        p('cyl_radius', 0.095)           # 원통에 붙였으면 반지름 [m], 평면이면 0
        p('color_topic', '/camera/d435i/color/image_raw')
        p('info_topic', '/camera/d435i/color/camera_info')
        p('optical_frame', 'd435i_color_optical_frame')
        p('camera_frame', 'd435i_link')
        p('move_time', 4.0)              # 자세 사이 이동 시간 [s] (천천히)
        p('frames_per_pose', 10)
        p('out_dir', os.path.expanduser('~/omx_backup/omx_cola_grasp/config'))
        self.gp = lambda n: self.get_parameter(n).value

        self.bridge = CvBridge()
        self.detect = make_detector()
        self.obj = object_points(self.gp('marker_size'), self.gp('cyl_radius'))
        self.K = self.D = None
        self.img = None
        self.js = None
        self.create_subscription(CameraInfo, self.gp('info_topic'), self._info, qos_profile_sensor_data)
        self.create_subscription(Image, self.gp('color_topic'), self._img, qos_profile_sensor_data)
        self.create_subscription(JointState, '/joint_states', self._js, 10)
        self.tfb = tf2_ros.Buffer()
        self.tfl = tf2_ros.TransformListener(self.tfb, self)
        self.ac = ActionClient(self, FollowJointTrajectory, '/arm_controller/follow_joint_trajectory')
        self.dbg = self.create_publisher(Image, '/handeye/debug_image', 1)

    # ------------------------------------------------------------- callbacks
    def _info(self, m):
        self.K = np.array(m.k, np.float64).reshape(3, 3)
        self.D = np.array(m.d, np.float64)

    def _img(self, m):
        self.img = m

    def _js(self, m):
        self.js = m

    def spin_for(self, sec):
        end = time.time() + sec
        while time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.02)

    def q_now(self):
        return [self.js.position[self.js.name.index(j)] for j in JOINTS]

    # ------------------------------------------------------------- motion
    def move(self, q):
        g = FollowJointTrajectory.Goal()
        g.trajectory.joint_names = JOINTS
        pt = JointTrajectoryPoint()
        pt.positions = [float(v) for v in q]
        mt = self.gp('move_time')
        pt.time_from_start = Duration(sec=int(mt), nanosec=int((mt % 1) * 1e9))
        g.trajectory.points = [pt]
        f = self.ac.send_goal_async(g)
        rclpy.spin_until_future_complete(self, f)
        r = f.result().get_result_async()
        rclpy.spin_until_future_complete(self, r)
        # 실물 모터는 컨트롤러 완료 후에도 늦게 도착 -> 실제 관절이 멈출 때까지 대기
        t0, last = time.time(), None
        while time.time() - t0 < 8.0:
            self.spin_for(0.3)
            q_now = np.array(self.q_now())
            if last is not None and np.max(np.abs(q_now - last)) < 0.002:
                break
            last = q_now
        self.spin_for(0.7)

    # ------------------------------------------------------------- measurement
    def measure(self):
        """마커 자세(카메라 광학 기준)를 frames_per_pose 장 중앙값으로. 실패 시 None."""
        rvecs, tvecs, last_vis = [], [], None
        for _ in range(self.gp('frames_per_pose')):
            self.img = None
            while self.img is None:
                rclpy.spin_once(self, timeout_sec=0.05)
            bgr = self.bridge.imgmsg_to_cv2(self.img, 'bgr8')
            gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
            corners, ids, _ = self.detect(gray)
            if ids is None:
                continue
            for c, i in zip(corners, ids.flatten()):
                if int(i) != self.gp('marker_id'):
                    continue
                ok, rvec, tvec = cv2.solvePnP(self.obj, c.reshape(4, 2).astype(np.float64),
                                              self.K, self.D, flags=cv2.SOLVEPNP_IPPE)
                if ok:
                    rvecs.append(rvec.ravel())
                    tvecs.append(tvec.ravel())
                    cv2.aruco.drawDetectedMarkers(bgr, [c], np.array([[i]]))
                    cv2.drawFrameAxes(bgr, self.K, self.D, rvec, tvec, 0.03)
                    last_vis = bgr
        if last_vis is not None:
            self.dbg.publish(self.bridge.cv2_to_imgmsg(last_vis, 'bgr8'))
        if len(rvecs) < self.gp('frames_per_pose') // 2:
            return None
        t = np.median(np.array(tvecs), 0)
        rot = R.from_rotvec(np.array(rvecs)).mean()       # 회전 평균
        return rot.as_matrix(), t

    # ------------------------------------------------------------- main
    def run(self):
        self.get_logger().info('카메라 정보 / 관절 / TF 대기...')
        self.ac.wait_for_server()
        while self.K is None or self.js is None:
            rclpy.spin_once(self, timeout_sec=0.1)
        opt, cam = self.gp('optical_frame'), self.gp('camera_frame')
        while not (self.tfb.can_transform('link1', 'link5', rclpy.time.Time())
                   and self.tfb.can_transform(cam, opt, rclpy.time.Time())):
            rclpy.spin_once(self, timeout_sec=0.1)
        T_cam_opt = tf_to_mat(self.tfb.lookup_transform(cam, opt, rclpy.time.Time()))
        T_l5_cam_now = tf_to_mat(self.tfb.lookup_transform('link5', cam, rclpy.time.Time()))

        q0 = self.q_now()
        if self.measure() is None:
            self.get_logger().error('기준 자세에서 마커 ID %d 가 안 보임. 마커가 화면에 오도록 놓을 것'
                                    % self.gp('marker_id'))
            return
        samples = []
        for k, off in enumerate(OFFSETS):
            q = [a + b for a, b in zip(q0, off)]
            self.move(q)
            m = self.measure()
            T_b_g = tf_to_mat(self.tfb.lookup_transform('link1', 'link5', rclpy.time.Time()))
            if m is None:
                self.get_logger().info(f'[{k + 1:2d}/{len(OFFSETS)}] 마커 안 보임 -> 건너뜀')
                continue
            samples.append((T_b_g, mat(*m)))
            self.get_logger().info(f'[{k + 1:2d}/{len(OFFSETS)}] 기록 (마커 거리 {np.linalg.norm(m[1]):.3f} m)')
        self.move(q0)
        if len(samples) < 6:
            self.get_logger().error(f'유효 자세 {len(samples)}개 (최소 6개 필요)')
            return

        Rg = [s[0][:3, :3] for s in samples]
        tg = [s[0][:3, 3] for s in samples]
        Rt = [s[1][:3, :3] for s in samples]
        tt = [s[1][:3, 3] for s in samples]

        def spread(T_l5_opt):
            """보정 결과로 계산한 마커 위치(link1 기준)의 흩어짐 [mm] — 작을수록 정확."""
            P = np.array([(sg @ T_l5_opt @ st)[:3, 3] for sg, st in samples])
            return np.linalg.norm(P - P.mean(0), axis=1).mean() * 1000, P.mean(0)

        results = {}
        for name, meth in [('TSAI', cv2.CALIB_HAND_EYE_TSAI), ('PARK', cv2.CALIB_HAND_EYE_PARK),
                           ('HORAUD', cv2.CALIB_HAND_EYE_HORAUD), ('DANIILIDIS', cv2.CALIB_HAND_EYE_DANIILIDIS)]:
            Rc, tc = cv2.calibrateHandEye(Rg, tg, Rt, tt, method=meth)
            T_l5_opt = mat(Rc, tc)
            results[name] = (spread(T_l5_opt)[0], T_l5_opt)
        base_err, _ = spread(T_l5_cam_now @ T_cam_opt)

        best = min(results, key=lambda n: results[n][0])
        err, T_l5_opt = results[best]
        T_l5_cam = T_l5_opt @ np.linalg.inv(T_cam_opt)
        xyz = T_l5_cam[:3, 3]
        rpy = R.from_matrix(T_l5_cam[:3, :3]).as_euler('xyz')
        for n, (e, _) in results.items():
            self.get_logger().info(f'  {n:10s} 마커 위치 흩어짐 {e:5.1f} mm')
        self.get_logger().info(f'지금 값(로보티즈) 흩어짐 {base_err:.1f} mm  ->  보정값({best}) {err:.1f} mm')
        self.get_logger().info(
            f'link5 -> {cam}: x={xyz[0]:.4f} y={xyz[1]:.4f} z={xyz[2]:.4f} m, '
            f'roll={np.degrees(rpy[0]):.2f} pitch={np.degrees(rpy[1]):.2f} yaw={np.degrees(rpy[2]):.2f} deg')
        out = {'parent': 'link5', 'child': cam, 'method': best, 'samples': len(samples),
               'spread_mm': round(err, 2), 'spread_mm_robotis_default': round(base_err, 2),
               'cam_x': round(float(xyz[0]), 4), 'cam_y': round(float(xyz[1]), 4), 'cam_z': round(float(xyz[2]), 4),
               'cam_roll': round(float(rpy[0]), 4), 'cam_pitch': round(float(rpy[1]), 4),
               'cam_yaw': round(float(rpy[2]), 4)}
        path = os.path.join(self.gp('out_dir'), 'handeye_result.json')
        with open(path, 'w') as f:
            json.dump(out, f, indent=2)
        self.get_logger().info(f'저장: {path}')
        self.get_logger().info('적용 예: ros2 launch omx_cola_grasp grasp.launch.py ' + ' '.join(
            f'{k}:={out[k]}' for k in ('cam_x', 'cam_y', 'cam_z', 'cam_roll', 'cam_pitch', 'cam_yaw')))


def main():
    rclpy.init()
    node = HandEyeCalib()
    try:
        node.run()
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
