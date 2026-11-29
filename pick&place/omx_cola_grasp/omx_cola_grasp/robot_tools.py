"""실물 작업용 공용 도구 (인터넷 불필요).

- ArmMover: arm_controller 로 관절 자세를 천천히 이동하고, 실제 관절이 멈출 때까지 대기
- OpenCR 직접 읽기: 토크 상태, 관절 현재값 (하드웨어 노드가 꺼져 있을 때만 — 포트 공유 불가)
- SceneMeasurer: 컬러/뎁스/TF 로 캔(앞면·윗면)과 원통 받침대(중심·윗면) 위치를 link1 기준으로 측정

자세 값 [rad] (joint1..4)
  home  : 로보티즈 초기 자세. 카메라가 정면 아래쪽을 봄 (집기 전 관찰용)
  ready : 토크를 꺼도 그대로 기대는 접힌 자세 (실측). 전원 끄기 전에 여기로 옮김
"""
import math
import os
import subprocess
import time

import numpy as np

os.environ.setdefault('YOLO_OFFLINE', '1')   # ultralytics 가 인터넷 확인을 시도하지 않게

POSES = {
    'home': [0.0, -1.57, 1.37, 0.26],
    'ready': [0.0, -2.08, 1.52, 0.63],
}
JOINTS = ['joint1', 'joint2', 'joint3', 'joint4']
OPENCR_PORT = '/dev/ttyACM0'
OPENCR_ID = 200
ADDR_TORQUE_JOINTS, ADDR_TORQUE_WHEELS = 199, 149
ADDR_JOINT_POS = (224, 228, 232, 236)
ADDR_BATTERY = 42


def tick_to_rad(t):
    return (t - 2048) * math.pi / 2048


OFFSETS_FILE = os.path.expanduser('~/.ros/omx_joint_offsets.yaml')


def joint_tick_offsets():
    """관절별 조립 오프셋 [틱] (실제 = 모터 틱 + offset). 드라이버(opencr.cpp)와 같은 파일."""
    try:
        with open(OFFSETS_FILE) as f:
            for line in f:
                if 'ticks:' in line:
                    return [int(v) for v in line.split('[', 1)[1].split(']')[0].replace(',', ' ').split()]
    except (OSError, ValueError, IndexError):
        pass
    return [0, 0, 0, 0]


# ---------------------------------------------------------------- OpenCR (하드웨어 노드 꺼진 상태에서만)
def opencr_read():
    """토크 상태와 관절값 읽기 (읽기만 함). 반환: dict"""
    from dynamixel_sdk import PortHandler, PacketHandler
    p = PortHandler(OPENCR_PORT)
    if not p.openPort() or not p.setBaudRate(1000000):
        raise RuntimeError(f'{OPENCR_PORT} 열기 실패')
    h = PacketHandler(2.0)
    try:
        out = {'torque_joints': h.read1ByteTxRx(p, OPENCR_ID, ADDR_TORQUE_JOINTS)[0],
               'torque_wheels': h.read1ByteTxRx(p, OPENCR_ID, ADDR_TORQUE_WHEELS)[0],
               'battery_v': h.read4ByteTxRx(p, OPENCR_ID, ADDR_BATTERY)[0] / 100.0}
        q = []
        for a in ADDR_JOINT_POS:
            t, res, _ = h.read4ByteTxRx(p, OPENCR_ID, a)
            if res != 0:
                raise RuntimeError('관절값 읽기 실패 (하드웨어 노드가 포트를 쓰고 있지 않은지 확인)')
            q.append(tick_to_rad((t - (1 << 32) if t >= (1 << 31) else t) + joint_tick_offsets()[len(q)]))
        out['q'] = q
        return out
    finally:
        p.closePort()


def stop_hardware_node(timeout=15.0):
    """ros2_control_node 에 SIGINT -> 드라이버가 바로 토크를 끔 (로컬 수정된 ~OpenCR)."""
    subprocess.run(['pkill', '-INT', '-f', 'controller_manager/ros2_control_node'])
    t0 = time.time()
    while time.time() - t0 < timeout:
        if subprocess.run(['pgrep', '-f', 'controller_manager/ros2_control_node'],
                          capture_output=True).returncode != 0:
            return True
        time.sleep(0.3)
    subprocess.run(['pkill', '-TERM', '-f', 'controller_manager/ros2_control_node'])
    time.sleep(1.0)
    return False


def count_nodes(node, name):
    return sum(1 for n, ns in node.get_node_names_and_namespaces() if n == name)


# ---------------------------------------------------------------- 팔 이동
class ArmMover:
    def __init__(self, node):
        import rclpy
        from control_msgs.action import FollowJointTrajectory
        from rclpy.action import ActionClient
        from sensor_msgs.msg import JointState
        self.rclpy, self.node, self.js = rclpy, node, None
        self.FJT = FollowJointTrajectory
        self.ac = ActionClient(node, FollowJointTrajectory, '/arm_controller/follow_joint_trajectory')
        node.create_subscription(JointState, '/joint_states', lambda m: setattr(self, 'js', m), 10)

    def spin_for(self, sec):
        end = time.time() + sec
        while time.time() < end:
            self.rclpy.spin_once(self.node, timeout_sec=0.02)

    def q(self):
        while self.js is None or not all(j in self.js.name for j in JOINTS):
            self.rclpy.spin_once(self.node, timeout_sec=0.05)
        return [self.js.position[self.js.name.index(j)] for j in JOINTS]

    def move(self, q, duration=6.0):
        """천천히 이동 (기본 6초) 후 실제 관절이 멈출 때까지 대기. 반환: 최종 관절값"""
        from builtin_interfaces.msg import Duration
        from trajectory_msgs.msg import JointTrajectoryPoint
        if not self.ac.wait_for_server(timeout_sec=5.0):
            raise RuntimeError('/arm_controller 없음 (하드웨어 실행 확인)')
        g = self.FJT.Goal()
        g.trajectory.joint_names = JOINTS
        pt = JointTrajectoryPoint()
        pt.positions = [float(v) for v in q]
        pt.time_from_start = Duration(sec=int(duration), nanosec=int((duration % 1) * 1e9))
        g.trajectory.points = [pt]
        f = self.ac.send_goal_async(g)
        self.rclpy.spin_until_future_complete(self.node, f)
        if not f.result().accepted:
            raise RuntimeError('관절 이동 명령 거부됨')
        r = f.result().get_result_async()
        self.rclpy.spin_until_future_complete(self.node, r)
        last, t0 = None, time.time()
        while time.time() - t0 < 8.0:            # 실물 모터는 컨트롤러 완료 후에도 늦게 도착
            self.spin_for(0.3)
            now = np.array(self.q())
            if last is not None and np.max(np.abs(now - last)) < 0.002:
                break
            last = now
        return self.q()


# ---------------------------------------------------------------- 장면 측정
class SceneMeasurer:
    """컬러/정렬 뎁스/카메라 정보 구독 + TF. 모든 결과는 link1 기준 [m]."""

    # 2026-11-29: 캔은 코카콜라 전용 학습 모델(1종 'Coca-Cola'), 흰 받침대는 COCO 기본 모델(toilet/vase/...)로 찾는다
    def __init__(self, node, model_path='/home/orin/yolo/coke_yolo26n.engine', camera='/camera/d435i',
                 optical='d435i_color_optical_frame', base='link1',
                 stand_model_path='/home/orin/yolo/yolo26n.engine'):
        import rclpy
        import tf2_ros
        from cv_bridge import CvBridge
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import CameraInfo, Image
        self.rclpy, self.node, self.base, self.optical = rclpy, node, base, optical
        self.bridge, self.o = CvBridge(), {}
        node.create_subscription(Image, f'{camera}/color/image_raw', lambda m: self.o.__setitem__('c', m),
                                 qos_profile_sensor_data)
        node.create_subscription(Image, f'{camera}/aligned_depth_to_color/image_raw',
                                 lambda m: self.o.__setitem__('d', m), qos_profile_sensor_data)
        node.create_subscription(CameraInfo, f'{camera}/color/camera_info',
                                 lambda m: self.o.__setitem__('k', list(m.k)), qos_profile_sensor_data)
        self.tfb = tf2_ros.Buffer()
        self.tfl = tf2_ros.TransformListener(self.tfb, node)
        self.model_path, self.model = model_path, None
        self.stand_model_path, self.stand_model = stand_model_path, None

    def _yolo(self, stand=False):
        from ultralytics import YOLO
        if stand:
            if self.stand_model is None:
                self.stand_model = YOLO(self.stand_model_path, task='detect')
            return self.stand_model
        if self.model is None:
            self.model = YOLO(self.model_path, task='detect')
        return self.model

    def frames(self, n_depth=8, timeout=10.0):
        """컬러 1장 + 뎁스 n장 중앙값 [m] + K + (R, t) camera->base"""
        deps, t0 = [], time.time()
        self.o.pop('d', None)
        while len(deps) < n_depth:
            if time.time() - t0 > timeout:
                raise RuntimeError('카메라 영상 없음 (realsense 실행 확인)')
            self.rclpy.spin_once(self.node, timeout_sec=0.05)
            if 'd' in self.o:
                deps.append(self.bridge.imgmsg_to_cv2(self.o.pop('d'), 'passthrough').astype(np.float32))
        while 'c' not in self.o or 'k' not in self.o:
            self.rclpy.spin_once(self.node, timeout_sec=0.05)
        while not self.tfb.can_transform(self.base, self.optical, self.rclpy.time.Time()):
            self.rclpy.spin_once(self.node, timeout_sec=0.05)
        from scipy.spatial.transform import Rotation as R
        tf = self.tfb.lookup_transform(self.base, self.optical, self.rclpy.time.Time()).transform
        Rm = R.from_quat([tf.rotation.x, tf.rotation.y, tf.rotation.z, tf.rotation.w]).as_matrix()
        tv = np.array([tf.translation.x, tf.translation.y, tf.translation.z])
        img = self.bridge.imgmsg_to_cv2(self.o['c'], 'bgr8')
        return img, np.median(np.stack(deps), 0) / 1000.0, self.o['k'], Rm, tv

    @staticmethod
    def to_base(u, v, d, k, Rm, tv):
        fx, cx, fy, cy = k[0], k[2], k[4], k[5]
        return Rm @ np.array([(u - cx) * d / fx, (v - cy) * d / fy, d]) + tv

    def detect(self, img, classes, conf=0.2, stand=False):
        r = self._yolo(stand)(img, conf=conf, verbose=False)[0]
        return [(r.names[int(b.cls)], float(b.conf), [int(v) for v in b.xyxy[0]]) for b in r.boxes
                if r.names[int(b.cls)] in classes]

    def measure_can(self, classes=('Coca-Cola',), percentile=0.15, conf=0.25, tries=10):
        """가장 가까운 캔: 앞면 중심점과 윗면 높이. 반환 dict(front=xyz, top_z, depth, bbox)
        기본 COCO 모델은 캔(특히 검은 펩시캔)을 cup 0.1~0.3 으로 들쭉날쭉 봄 -> 낮은 기준 + 여러 프레임 재시도."""
        from omx_cola_grasp.depth_utils import robust_depth
        best = None
        for _ in range(tries):
            img, d, k, Rm, tv = self.frames()
            for name, cf, (x1, y1, x2, y2) in self.detect(img, classes, conf=conf):
                z = robust_depth(d, x1, y1, x2, y2, 1.0, percentile=percentile)
                if z and (best is None or z < best[0]):
                    best = (z, x1, y1, x2, y2, name, cf)
            if best is not None:
                break
        if best is None:
            raise RuntimeError(f'캔이 안 보임 ({tries}프레임)')
        z, x1, y1, x2, y2, name, cf = best
        u = (x1 + x2) / 2
        front = self.to_base(u, (y1 + y2) / 2, z, k, Rm, tv)
        top = self.to_base(u, y1 + 2, z, k, Rm, tv)
        return {'front': front, 'top_z': float(top[2]), 'top_visible': y1 > 3, 'depth': z,
                'bbox': (x1, y1, x2, y2), 'label': f'{name} {cf:.2f}'}

    def measure_stand(self, classes=('toilet', 'vase', 'cup', 'bowl', 'cake'), white_sat=40, tol=0.008):
        """흰 원통 받침대: bbox 안 흰 픽셀의 3D 점 중 가장 높은 면 -> 원 맞춤으로 중심, 중앙값으로 높이.
        bbox 를 못 찾으면 화면 전체의 흰 점 사용 (link1 에서 0.5 m 이내)."""
        import cv2
        img, d, k, Rm, tv = self.frames()
        boxes = self.detect(img, classes, stand=True)
        roi = np.zeros(d.shape, bool)
        if boxes:
            _, _, (x1, y1, x2, y2) = max(boxes, key=lambda b: b[1])
            roi[y1:y2, x1:x2] = True
        else:
            roi[:] = True
        hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
        m = roi & (hsv[..., 1] < white_sat) & (d > 0.1) & (d < 0.7)
        v, u = np.nonzero(m)
        z = d[v, u]
        fx, cx, fy, cy = k[0], k[2], k[4], k[5]
        P = (Rm @ np.stack([(u - cx) * z / fx, (v - cy) * z / fy, z])).T + tv
        P = P[np.hypot(P[:, 0], P[:, 1]) < 0.5]
        if len(P) < 200:
            raise RuntimeError('받침대(흰 원통)가 안 보임')
        top_z = np.percentile(P[:, 2], 97)
        T = P[np.abs(P[:, 2] - top_z) < tol]
        cxy, rad = fit_circle(T[:, :2])
        if not 0.03 < rad < 0.12:              # 원 맞춤이 이상하면 윗면 점 평균으로
            cxy, rad = T[:, :2].mean(0), float('nan')
        return {'center': np.array([cxy[0], cxy[1], float(np.median(T[:, 2]))]), 'radius': rad,
                'n_top': len(T), 'found_bbox': bool(boxes)}


def fit_circle(xy):
    """대수적 원 맞춤 (윗면의 일부만 보여도 중심 추정). 반환 (중심 xy, 반지름)"""
    x, y = xy[:, 0], xy[:, 1]
    A = np.c_[2 * x, 2 * y, np.ones(len(x))]
    b = x ** 2 + y ** 2
    (a0, b0, c0), *_ = np.linalg.lstsq(A, b, rcond=None)
    return np.array([a0, b0]), float(np.sqrt(max(c0 + a0 ** 2 + b0 ** 2, 0.0)))
