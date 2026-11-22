"""상위 동작 노드: Nav2 이동 -> 캔 검출 -> 미세 접근 -> 집기 -> (선택) 복귀.

순서
  1. pickup_pose 로 Nav2 이동 (/navigate_to_pose). 비워 두면 건너뜀 (그 자리에서 테스트)
  2. /cola/target_point 검출을 link1 기준으로 모음. detect_timeout 동안 없으면 실패
  3. 미세 접근: cmd_vel 로 회전 -> 직진/후진, 캔 중심이 link1 앞 target_x 에 오게 (approach.py)
  4. 멈춘 뒤 검출 N개의 중앙값을 grasp_target_topic 으로 한 번만 보냄 -> grasp_node 가 집기
     (grasp_node 는 target_topic:=/cola/grasp_target 으로 실행해야 함. 그래야 이동 중 검출로 팔이 움직이지 않음)
  5. /cola/grasp_status 가 success 면 return_pose 로 이동 (비워 두면 끝)

시작: auto_start:=true 이면 바로, 아니면  ros2 service call /cola/start_mission std_srvs/srv/Trigger
"""
import math
import threading
import time
from collections import deque

import rclpy
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node

import tf2_ros
from tf2_geometry_msgs import do_transform_point
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PointStamped, PoseStamped, Twist
from nav2_msgs.action import NavigateToPose
from std_msgs.msg import String
from std_srvs.srv import Trigger

from omx_cola_grasp.approach import ApproachParams, approach_cmd, median_point, yaw_to_quaternion


class MissionError(RuntimeError):
    pass


class ColaMission(Node):
    def __init__(self):
        super().__init__('cola_mission')
        p = self.declare_parameter
        p('auto_start', False)
        p('map_frame', 'map')
        p('pickup_pose', [0.0])        # [x, y, yaw(rad)] (map). 길이 3이 아니면 이동 생략
        p('return_pose', [0.0])        # 집은 뒤 갈 곳. 길이 3이 아니면 생략
        p('nav_timeout', 120.0)
        p('detection_topic', '/cola/target_point')
        p('grasp_target_topic', '/cola/grasp_target')
        p('grasp_status_topic', '/cola/grasp_status')
        p('cmd_vel_topic', '/cmd_vel')
        p('arm_base_frame', 'link1')
        p('can_radius', 0.033)         # 검출점(앞 표면) -> 캔 중심
        p('detect_timeout', 10.0)
        p('fine_approach', True)
        p('approach_timeout', 30.0)
        p('approach_target_x', 0.25)
        p('approach_x_tol', 0.02)
        p('approach_yaw_tol_deg', 4.0)
        p('approach_max_lin', 0.05)
        p('approach_max_ang', 0.3)
        p('stale_sec', 0.5)            # 이보다 오래된 검출은 제어에 사용 안 함
        p('settle_sec', 1.0)           # 멈춘 뒤 흔들림 가라앉을 때까지 대기
        p('grasp_samples', 7)          # 집기 목표 = 검출 N개의 중앙값
        p('grasp_timeout', 60.0)

        self.cb = ReentrantCallbackGroup()
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.dets = deque(maxlen=50)   # (수신 시각 monotonic, (x, y, z) 캔 중심, link1 기준)
        self.det_lock = threading.Lock()
        self.grasp_status = None
        self.status_event = threading.Event()
        self.running = threading.Lock()

        self.create_subscription(PointStamped, self.gp('detection_topic'), self._on_det, 10,
                                 callback_group=self.cb)
        self.create_subscription(String, self.gp('grasp_status_topic'), self._on_status, 10,
                                 callback_group=self.cb)
        self.target_pub = self.create_publisher(PointStamped, self.gp('grasp_target_topic'), 1)
        self.cmd_pub = self.create_publisher(Twist, self.gp('cmd_vel_topic'), 10)
        self.state_pub = self.create_publisher(String, '/cola/mission_state', 10)
        self.nav_cli = ActionClient(self, NavigateToPose, 'navigate_to_pose', callback_group=self.cb)
        self.create_service(Trigger, '/cola/start_mission', self._on_start, callback_group=self.cb)

        if self.gp('auto_start'):
            self._start_thread()
        else:
            self.get_logger().info('대기 중: ros2 service call /cola/start_mission std_srvs/srv/Trigger')

    def gp(self, name):
        return self.get_parameter(name).value

    # ------------------------------------------------------------------ callbacks
    def _on_det(self, msg: PointStamped):
        base = self.gp('arm_base_frame')
        try:
            # 카메라·link1 모두 base_link 에 고정이라 TF 는 정적 -> 최신 값 사용
            tf = self.tf_buffer.lookup_transform(base, msg.header.frame_id, rclpy.time.Time())
        except tf2_ros.TransformException as e:
            self.get_logger().warn(f'TF 실패 ({msg.header.frame_id} -> {base}): {e}',
                                   throttle_duration_sec=5.0)
            return
        pt = do_transform_point(msg, tf).point
        yaw = math.atan2(pt.y, pt.x)
        r = self.gp('can_radius')
        with self.det_lock:
            self.dets.append((time.monotonic(),
                              (pt.x + r * math.cos(yaw), pt.y + r * math.sin(yaw), pt.z)))

    def _on_status(self, msg: String):
        if msg.data == 'busy':
            return
        self.grasp_status = msg.data
        self.status_event.set()

    def _on_start(self, _req, res):
        res.success = self._start_thread()
        res.message = '미션 시작' if res.success else '이미 실행 중'
        return res

    def _start_thread(self):
        if not self.running.acquire(blocking=False):
            return False
        threading.Thread(target=self._mission_safe, daemon=True).start()
        return True

    # ------------------------------------------------------------------ mission
    def _state(self, text):
        self.get_logger().info(f'[미션] {text}')
        self.state_pub.publish(String(data=text))

    def _mission_safe(self):
        try:
            self._mission()
            self._state('완료')
        except Exception as e:  # noqa: BLE001
            self._stop_base()
            self._state(f'실패: {e}')
        finally:
            self.running.release()

    def _mission(self):
        pickup = list(self.gp('pickup_pose'))
        if len(pickup) == 3:
            self._state(f'픽업 위치로 이동 {pickup}')
            self._navigate(*pickup)
        else:
            self._state('pickup_pose 없음 -> 이동 생략')

        self._state('캔 검출 대기')
        self._clear_dets()
        if self._wait_fresh(1, self.gp('detect_timeout')) is None:
            raise MissionError(f"{self.gp('detect_timeout'):.0f}초 동안 캔 검출 없음")

        if self.gp('fine_approach'):
            self._state('미세 접근')
            self._approach()

        self._state('정지 후 목표 측정')
        time.sleep(self.gp('settle_sec'))
        self._clear_dets()
        n = self.gp('grasp_samples')
        pts = self._wait_fresh(n, self.gp('detect_timeout'), max_age=None)
        if pts is None:
            raise MissionError(f'정지 후 검출 {n}개를 못 모음')
        cx, cy, cz = median_point(pts)
        self._state(f'집기 요청: 캔 중심 ({cx:.3f}, {cy:.3f}, {cz:.3f}) [link1]')
        self._grasp(cx, cy, cz)

        ret = list(self.gp('return_pose'))
        if len(ret) == 3:
            self._state(f'복귀 이동 {ret}')
            self._navigate(*ret)

    # ------------------------------------------------------------------ steps
    def _navigate(self, x, y, yaw):
        if not self.nav_cli.wait_for_server(timeout_sec=5.0):
            raise MissionError('Nav2 navigate_to_pose 액션 서버 없음 (navigation2 실행 확인)')
        goal = NavigateToPose.Goal()
        ps = PoseStamped()
        ps.header.frame_id = self.gp('map_frame')
        ps.header.stamp = self.get_clock().now().to_msg()
        ps.pose.position.x, ps.pose.position.y = float(x), float(y)
        q = yaw_to_quaternion(float(yaw))
        ps.pose.orientation.x, ps.pose.orientation.y, ps.pose.orientation.z, ps.pose.orientation.w = q
        goal.pose = ps
        handle = self._wait(self.nav_cli.send_goal_async(goal), 5.0)
        if not handle.accepted:
            raise MissionError('Nav2 goal 거부됨')
        try:
            res = self._wait(handle.get_result_async(), self.gp('nav_timeout'))
        except TimeoutError:
            handle.cancel_goal_async()
            raise MissionError('Nav2 이동 시간 초과') from None
        if res.status != GoalStatus.STATUS_SUCCEEDED:
            raise MissionError(f'Nav2 이동 실패 (status={res.status})')

    def _approach(self):
        p = ApproachParams(target_x=self.gp('approach_target_x'), x_tol=self.gp('approach_x_tol'),
                           yaw_tol=math.radians(self.gp('approach_yaw_tol_deg')),
                           max_lin=self.gp('approach_max_lin'), max_ang=self.gp('approach_max_ang'))
        end = time.monotonic() + self.gp('approach_timeout')
        rotating, lost_since = True, None
        try:
            while time.monotonic() < end:
                pts = self._fresh(self.gp('stale_sec'))[-3:]
                if not pts:
                    self._stop_base()        # 캔이 안 보이면 멈추고 기다림
                    lost_since = lost_since or time.monotonic()
                    if time.monotonic() - lost_since > 3.0:
                        raise MissionError('미세 접근 중 캔을 놓침')
                    time.sleep(0.1)
                    continue
                lost_since = None
                x, y, _ = median_point(pts)
                v, w, done, rotating = approach_cmd(x, y, p, rotating)
                if done:
                    self.get_logger().info(f'접근 완료: 캔 ({x:.3f}, {y:.3f})')
                    return
                t = Twist()
                t.linear.x, t.angular.z = float(v), float(w)
                self.cmd_pub.publish(t)
                time.sleep(0.1)
            raise MissionError('미세 접근 시간 초과')
        finally:
            self._stop_base()

    def _grasp(self, cx, cy, cz):
        # grasp_node 는 앞 표면 점을 받아 반지름만큼 밀기 때문에, 중심에서 반지름만큼 당겨서 보냄
        yaw = math.atan2(cy, cx)
        r = self.gp('can_radius')
        msg = PointStamped()
        msg.header.frame_id = self.gp('arm_base_frame')
        msg.header.stamp = rclpy.time.Time().to_msg()   # 0 = 최신 TF (link1 -> link1 이라 무관)
        msg.point.x, msg.point.y, msg.point.z = cx - r * math.cos(yaw), cy - r * math.sin(yaw), cz
        self.status_event.clear()
        self.grasp_status = None
        self.target_pub.publish(msg)
        if not self.status_event.wait(self.gp('grasp_timeout')):
            raise MissionError('grasp_node 응답 없음 (grasp_status 토픽 확인)')
        if self.grasp_status == 'planned':
            self._state('grasp_node execute=false: 계산만 확인, 복귀 생략')
            raise MissionError('execute=false 라서 실제로 집지 않음')
        if self.grasp_status != 'success':
            raise MissionError(f'집기 실패: {self.grasp_status}')

    # ------------------------------------------------------------------ helpers
    def _stop_base(self):
        self.cmd_pub.publish(Twist())

    def _clear_dets(self):
        with self.det_lock:
            self.dets.clear()

    def _fresh(self, max_age):
        now = time.monotonic()
        with self.det_lock:
            return [pt for t, pt in self.dets if max_age is None or now - t <= max_age]

    def _wait_fresh(self, n, timeout, max_age=1.0):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            pts = self._fresh(max_age)
            if len(pts) >= n:
                return pts[-n:]
            time.sleep(0.05)
        return None

    @staticmethod
    def _wait(future, timeout):
        end = time.monotonic() + timeout
        while not future.done():
            if time.monotonic() > end:
                raise TimeoutError('응답 시간 초과')
            time.sleep(0.01)
        return future.result()


def main():
    rclpy.init()
    node = ColaMission()
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(node)
    try:
        ex.spin()
    except KeyboardInterrupt:
        node._stop_base()
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
