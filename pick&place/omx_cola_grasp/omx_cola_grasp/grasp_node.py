"""콜라 집기 노드: 목표점 -> 해석적 IK(pitch 선택) -> MoveIt /compute_ik 검증 -> MoveGroup 실행.

입력: ~target_topic (geometry_msgs/PointStamped) - YOLO bbox 중심 + 뎁스로 구한 캔 표면 점(어느 프레임이든 OK, TF로 변환)
동작: 그리퍼 열기 -> pre-grasp -> grasp -> 그리퍼 닫기 -> lift
execute:=false 이면 IK만 계산해 로그로 출력 (처음 테스트할 때 권장)
"""
import math
import threading
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node

import tf2_ros
from tf2_geometry_msgs import do_transform_point
from geometry_msgs.msg import PointStamped
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, String
from control_msgs.action import GripperCommand
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import Constraints, JointConstraint, MoveItErrorCodes, RobotState
from moveit_msgs.srv import GetStateValidity

from omx_cola_grasp.omx_ik import OmxGeometry, fk, plan_grasp_candidates


class ColaGraspNode(Node):
    def __init__(self):
        super().__init__('cola_grasp')
        p = self.declare_parameter
        p('target_topic', '/cola/target_point')
        p('arm_base_frame', 'link1')            # IK 기준 프레임 (매니퓰레이터 베이스)
        p('planning_group', 'arm')
        p('ee_link', 'end_effector_link')
        p('joint_names', ['joint1', 'joint2', 'joint3', 'joint4'])
        p('preferred_pitch', 0.0)               # 0 = 수평 집기 (세워진 캔)
        p('pitch_min', -0.3)
        p('pitch_max', math.pi / 2)
        p('can_radius', 0.033)                  # 표면 점 -> 캔 중심 보정 [m]
        p('grasp_z_offset', 0.0)                # 집는 높이 보정 [m]
        p('pregrasp_distance', 0.07)            # 접근 방향으로 뒤로 물러난 거리 [m]
        p('lift_height', 0.06)
        p('gripper_action', '/gripper_controller/gripper_cmd')
        # 실물 로봇은 -0.010 = 열림, + = 닫힘 (URDF 설명과 반대, 2026-11-22 확인)
        p('gripper_open', -0.010)
        p('gripper_close', 0.019)
        p('gripper_model_open', 0.019)          # MoveIt 충돌 검사용 URDF 기준 값
        p('gripper_model_close', -0.010)
        p('gripper_effort', 0.0)
        p('grasp_depth_offset', 0.008)        # 손가락 끝(end_effector)을 캔 중심보다 이만큼 더 깊이 [m] (손바닥까지 여유 약 1.4 cm)
        p('target_y_offset', 0.0)             # 좌우 보정 [m] (link1 y, +왼쪽). 그리퍼가 왼쪽으로 치우치면 음수
        p('grip_squeeze', 0.002)              # 닿은 위치에서 이만큼만 더 조임 [m] (모터·물체 보호)
        p('reach_tolerance', 0.05)            # 실제 관절이 목표에 들어왔다고 볼 오차 [rad]
        p('reach_timeout', 10.0)
        p('lift_tolerance', 0.15)             # 들어 올릴 때는 물체 무게로 처짐 -> 느슨하게 [rad]
        p('place_enabled', False)              # 집은 뒤 옆에 놓기
        p('place_yaw_deg', 70.0)               # 놓을 방향 (link1 기준, +왼쪽) [deg]
        p('place_radius', 0.26)                # 놓을 거리 (link1에서 수평) [m]
        p('place_dz', 0.0)                     # 집은 높이 대비 놓는 높이 차 [m] (아래로 -)
        p('place_approach', 0.08)              # 놓을 자리 위 접근 높이 [m] (여기서 수직으로 내려놓음)
        p('place_pitch_tol', 0.1)              # 놓을 때 그리퍼 pitch 허용 변화 [rad] (캔이 서 있도록)
        p('home_joints', [0.0, -1.57, 1.37, 0.26])
        p('gripper_empty_pos', 0.0154)         # 아무것도 없이 끝까지 닫혔을 때 위치 (실측)
        p('gripper_empty_tol', 0.0015)
        p('gripper_settle', 1.5)              # 실물 그리퍼는 동작 완료 전에 결과가 와서 추가 대기 [s]
        p('velocity_scaling', 0.3)
        p('acceleration_scaling', 0.3)
        p('collision_check', True)              # MoveIt /check_state_validity 로 충돌·한계 검사
        p('max_candidates', 30)                 # 충돌 시 시도할 pitch 후보 수
        p('execute', False)
        p('status_topic', '/cola/grasp_status')
        p('result_topic', '/grasp/result')           # arm_server 가 기다리는 완료 신호 (Bool). 빈 문자열이면 끔   # 결과: success / planned / busy / fail:<이유>

        self.geom = OmxGeometry()
        self.cb = ReentrantCallbackGroup()
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.joint_state = None
        self.busy = threading.Lock()

        self.create_subscription(JointState, '/joint_states', self._on_js, 10, callback_group=self.cb)
        self.create_subscription(PointStamped, self.gp('target_topic'), self._on_target, 1,
                                 callback_group=self.cb)
        self.status_pub = self.create_publisher(String, self.gp('status_topic'), 10)
        # 팀 미션 arm_server 연동: 실제 실행 결과를 참/거짓으로도 발행 (계산만 한 경우는 발행 안 함)
        self.result_pub = self.create_publisher(Bool, self.gp('result_topic'), 10) if self.gp('result_topic') else None
        self.valid_cli = self.create_client(GetStateValidity, '/check_state_validity',
                                            callback_group=self.cb)
        self.move_cli = ActionClient(self, MoveGroup, '/move_action', callback_group=self.cb)
        self.grip_cli = ActionClient(self, GripperCommand, self.gp('gripper_action'),
                                     callback_group=self.cb)
        self.get_logger().info(f"대기 중: {self.gp('target_topic')} (execute={self.gp('execute')})")

    def gp(self, name):
        return self.get_parameter(name).value

    def _on_js(self, msg):
        self.joint_state = msg

    def _on_target(self, msg: PointStamped):
        if not self.busy.acquire(blocking=False):
            self._status('busy')
            return  # 이전 동작 수행 중이면 무시
        threading.Thread(target=self._run_safe, args=(msg,), daemon=True).start()

    def _run_safe(self, msg):
        try:
            self._status(self._run(msg))
        except Exception as e:  # noqa: BLE001
            self.get_logger().error(f'집기 실패: {e}')
            self._status(f'fail:{e}')
        finally:
            self.busy.release()

    def _status(self, text):
        self.status_pub.publish(String(data=text))
        if self.result_pub is not None and text != 'busy' and text != 'planned':
            self.result_pub.publish(Bool(data=text in ('success', 'placed')))

    # ------------------------------------------------------------------ main sequence
    def _run(self, msg: PointStamped):
        base = self.gp('arm_base_frame')
        tf = self.tf_buffer.lookup_transform(base, msg.header.frame_id, rclpy.time.Time(),
                                             timeout=Duration(seconds=1.0))
        pt = do_transform_point(msg, tf).point

        # 카메라가 본 건 캔 앞 표면 -> 베이스에서 바라본 수평 방향으로 반지름만큼 밀어 중심으로
        yaw = math.atan2(pt.y, pt.x)
        push = self.gp('can_radius') + self.gp('grasp_depth_offset')
        cx = pt.x + push * math.cos(yaw)
        cy = pt.y + push * math.sin(yaw)
        cz = pt.z + self.gp('grasp_z_offset')
        cy += self.gp('target_y_offset')
        self.get_logger().info(f'캔 중심 ({base}): x={cx:.3f} y={cy:.3f} z={cz:.3f}')

        grips = (self.gp('gripper_model_open'), self.gp('gripper_model_open'), self.gp('gripper_model_close'))
        pitch, q_pre, q_grasp, q_lift = self._plan(cx, cy, cz, self.gp('pitch_min'), self.gp('pitch_max'), grips)
        self.get_logger().info(f'선택된 그리퍼 pitch: {math.degrees(pitch):.1f}° (0=수평, 90=수직 아래)')

        place = carry = None
        if self.gp('place_enabled'):
            # 놓기: 캔을 세운 채 놓아야 하므로 그리퍼 pitch는 집을 때와 거의 같게 (±place_pitch_tol)
            pyaw, pr = math.radians(self.gp('place_yaw_deg')), self.gp('place_radius')
            px, py, pz = pr * math.cos(pyaw), pr * math.sin(pyaw), cz + self.gp('place_dz')
            tol = self.gp('place_pitch_tol')
            # (뒤로 빠지기=열림, 놓는 자리=닫힘, 위=닫힘)
            pgrips = (self.gp('gripper_model_open'), self.gp('gripper_model_close'), self.gp('gripper_model_close'))
            appr = self.gp('place_approach')
            place = self._plan(px, py, pz, pitch - tol, pitch + tol, pgrips, preferred=pitch, lift=appr)
            # 운반 높이: 집은 자리에서 놓을 자리 위 높이까지 먼저 수직으로 올린 뒤 옆으로 이동
            # (집은 높이 그대로 돌면 캔 바닥이 받침대 모서리에 걸림)
            carry_z = max(cz + self.gp('lift_height'), pz + appr)
            carry = self._plan(cx, cy, carry_z, pitch - tol, pitch + tol, (self.gp('gripper_model_close'),) * 3,
                               preferred=pitch, lift=0.0, back=0.0)
            self.get_logger().info(f'놓을 자리 ({base}): x={px:.3f} y={py:.3f} z={pz:.3f}, '
                                   f'운반 높이 z={carry_z:.3f} (놓을 자리 위 {appr * 100:.0f} cm)')

        waypoints = [('pre_grasp', q_pre), ('grasp', q_grasp), ('lift', q_lift)]
        if place is not None:
            waypoints += [('carry_up', carry[2]), ('place_above', place[3]), ('place', place[2]),
                          ('retreat', place[1])]
        for name, q in waypoints:
            x, y, z, pp = fk(q, self.geom)
            self.get_logger().info(
                f"{name:9s} q=[{', '.join(f'{v:+.3f}' for v in q)}] rad  "
                f'-> ee=({x:.3f},{y:.3f},{z:.3f}) pitch={math.degrees(pp):.1f}°')

        if not self.gp('execute'):
            self.get_logger().info('execute=false: 계산만 하고 종료')
            return 'planned'

        self._gripper(self.gp('gripper_open'))
        self._move_joints(waypoints[0][1])
        self._move_joints(waypoints[1][1])
        self._grip_gently()
        self._move_joints(waypoints[2][1], tol=self.gp('lift_tolerance'))  # 캔 무게로 처지는 건 허용
        self.get_logger().info('집기 완료')
        if place is None:
            return 'success'
        self._move_joints(carry[2], tol=self.gp('lift_tolerance'))     # 그 자리에서 운반 높이까지 위로
        self._move_joints(place[3], tol=self.gp('lift_tolerance'))     # 높이 유지한 채 놓을 자리 위로
        self._move_joints(place[2], tol=self.gp('lift_tolerance'))     # 내려놓기
        self._gripper(self.gp('gripper_open'))
        self._move_joints(place[1])                                    # 뒤로 빠지기
        self._move_joints(self.gp('home_joints'))                      # 기본 자세
        self.get_logger().info('놓기 완료 -> 기본 자세')
        return 'placed'

    def _plan(self, cx, cy, cz, pmin, pmax, grips, preferred=None, lift=None, back=None):
        """해석적 IK로 (뒤, 목표, 위) 세 자세가 모두 되는 pitch 후보를 선호값에 가까운 순으로 만들고
        MoveIt 충돌 검사를 통과한 첫 후보 반환: (pitch, q_back, q_target, q_above).
        (로보티즈 MoveIt 설정은 position_only_ik라 /compute_ik 결과의 그리퍼 각도가 임의로 나옴 -> 사용 안 함)"""
        pref = self.gp('preferred_pitch') if preferred is None else preferred
        tried = 0
        lift = self.gp('lift_height') if lift is None else lift
        back = self.gp('pregrasp_distance') if back is None else back
        for cand in plan_grasp_candidates(cx, cy, cz, pref, pmin, pmax, back, lift, g=self.geom):
            tried += 1
            if tried > self.gp('max_candidates'):
                break
            # 실제 동작과 같은 그리퍼 상태로 검사 (닫힌 채 통과한 자세가 열린 그리퍼로는 충돌할 수 있음)
            if not self.gp('collision_check') or all(self._state_valid(q, g) for q, g in zip(cand[1:], grips)):
                return cand
            self.get_logger().info(f'pitch {math.degrees(cand[0]):.0f}° 충돌 -> 다음 후보')
        raise RuntimeError(f'({cx:.3f},{cy:.3f},{cz:.3f}) 도달 불가' if tried == 0 else f'후보 {tried}개 모두 충돌')

    # ------------------------------------------------------------------ MoveIt helpers
    def _state_valid(self, q, gripper):
        """MoveIt 충돌(자기 충돌 + 플래닝 씬) 및 관절 한계 검사. gripper: 그 자세에서의 그리퍼 위치 [m]."""
        if not self.valid_cli.wait_for_service(timeout_sec=2.0):
            raise RuntimeError('/check_state_validity 서비스 없음 (move_group 실행 확인)')
        req = GetStateValidity.Request()
        req.group_name = self.gp('planning_group')
        req.robot_state = RobotState()
        req.robot_state.is_diff = True          # 나머지 관절은 현재 상태 사용
        # gripper_right_joint는 left의 mimic(배율 1)이라 같은 값
        req.robot_state.joint_state.name = list(self.gp('joint_names')) + [
            'gripper_left_joint', 'gripper_right_joint']
        req.robot_state.joint_state.position = [float(v) for v in q] + [float(gripper)] * 2
        return self._wait(self.valid_cli.call_async(req), 3.0).valid

    def _move_joints(self, q, tol=None):
        if not self.move_cli.wait_for_server(timeout_sec=3.0):
            raise RuntimeError('/move_action 서버 없음')
        goal = MoveGroup.Goal()
        req = goal.request
        req.group_name = self.gp('planning_group')
        req.num_planning_attempts = 5
        req.allowed_planning_time = 5.0
        req.max_velocity_scaling_factor = self.gp('velocity_scaling')
        req.max_acceleration_scaling_factor = self.gp('acceleration_scaling')
        c = Constraints()
        for name, pos in zip(self.gp('joint_names'), q):
            c.joint_constraints.append(JointConstraint(
                joint_name=name, position=float(pos),
                tolerance_above=0.01, tolerance_below=0.01, weight=1.0))
        req.goal_constraints.append(c)
        goal.planning_options.plan_only = False
        result = self._send_action(self.move_cli, goal, 30.0)
        if result.error_code.val != MoveItErrorCodes.SUCCESS:
            raise RuntimeError(f'MoveIt 계획/실행 실패 (error_code={result.error_code.val})')
        self._wait_reached(q, tol)

    def _wait_reached(self, q, tol=None):
        """컨트롤러는 계획 시간만 지나면 성공을 돌려주지만 실물 모터는 프로파일 속도 때문에 늦게 도착함.
        실제 관절값이 목표에 들어올 때까지 대기 (안 기다리면 팔이 가는 도중에 그리퍼가 닫힘)."""
        tol = self.gp('reach_tolerance') if tol is None else tol
        timeout = self.gp('reach_timeout')
        names = self.gp('joint_names')
        t0 = time.monotonic()
        err = None
        while time.monotonic() - t0 < timeout:
            js = self.joint_state
            if js is not None and all(n in js.name for n in names):
                err = max(abs(js.position[js.name.index(n)] - float(v)) for n, v in zip(names, q))
                if err < tol:
                    self.get_logger().info(f'도착 확인 (오차 {err:.3f} rad, 추가 대기 {time.monotonic() - t0:.1f}s)')
                    return
            time.sleep(0.05)
        raise RuntimeError(f'목표 자세 도달 실패: {timeout:.0f}s 후 최대 오차 {err} rad')

    def _grip_gently(self):
        """끝까지 닫아 캔에 닿은 위치를 읽고, 그 위치에서 grip_squeeze 만큼만 더 조이도록 다시 명령."""
        close, open_ = self.gp('gripper_close'), self.gp('gripper_open')
        self._gripper(close)
        js = self.joint_state
        if js is None or 'gripper_left_joint' not in js.name:
            return
        contact = js.position[js.name.index('gripper_left_joint')]
        sign = 1.0 if close > open_ else -1.0
        hold = contact + sign * self.gp('grip_squeeze')
        hold = min(hold, close) if sign > 0 else max(hold, close)
        self.get_logger().info(f'그리퍼 닿은 위치 {contact:+.4f} -> 유지 명령 {hold:+.4f}')
        if abs(contact - self.gp('gripper_empty_pos')) < self.gp('gripper_empty_tol'):
            # 끝까지 닫힘 = 빈손. 놓기 동작을 계속하지 않도록 중단 (그리퍼 열고 그 자리에서 정지)
            self._gripper(open_)
            raise RuntimeError(f'빈손: 그리퍼가 끝까지 닫힘 ({contact:+.4f}) -> 캔을 못 잡음')
        self._gripper(hold)

    def _gripper(self, position):
        if not self.grip_cli.wait_for_server(timeout_sec=3.0):
            raise RuntimeError(f"그리퍼 액션 없음: {self.gp('gripper_action')}")
        goal = GripperCommand.Goal()
        goal.command.position = float(position)
        goal.command.max_effort = float(self.gp('gripper_effort'))
        self._send_action(self.grip_cli, goal, 10.0)  # 캔을 잡으면 stalled로 끝나는 게 정상
        time.sleep(float(self.gp('gripper_settle')))

    def _send_action(self, client, goal, timeout):
        handle = self._wait(client.send_goal_async(goal), 5.0)
        if not handle.accepted:
            raise RuntimeError('액션 goal 거부됨')
        return self._wait(handle.get_result_async(), timeout).result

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
    node = ColaGraspNode()
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(node)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
