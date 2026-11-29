"""집기 -> 옆 받침대에 놓기 -> 기본 자세 (한 번에 실행, 인터넷 불필요).

미리 실행: system.launch.py (하드웨어 + MoveIt + realsense + 검출기 + 카메라 TF + grasp_node)

  ros2 run omx_cola_grasp pick_place                 # 측정 + 계산만 (팔은 관찰 자세로만 이동)
  ros2 run omx_cola_grasp pick_place --execute       # 실제 집기·놓기
  ros2 run omx_cola_grasp pick_place --execute --off # 끝나면 준비 자세 -> 전원 끄기

순서
  1. 노드 중복 확인 (/cola_grasp, /move_group 각각 1개여야 함 — 남은 노드가 목표를 받아 움직인 적 있음)
  2. home 자세에서 캔 측정: 앞면 위치(검출 중앙값) + 윗면 높이 -> 캔 바닥 = 윗면 - 캔 높이
  3. 받침대 관찰 자세에서 흰 원통 받침대 측정: 윗면 중심·높이
  4. grasp_node 파라미터 설정: 집는 높이(캔 중심 근처), 놓을 방향·거리·높이
  5. 계산만(execute=false) -> 통과하면 --execute 일 때 실제 실행
"""
import argparse
import math
import sys
import time

import numpy as np
import rclpy
from geometry_msgs.msg import PointStamped
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import GetParameters, SetParameters
from std_msgs.msg import String

from omx_cola_grasp.robot_tools import POSES, ArmMover, SceneMeasurer, count_nodes, opencr_read, stop_hardware_node

GRASP = '/cola_grasp'


def _pv(v):
    if isinstance(v, bool):
        return ParameterValue(type=ParameterType.PARAMETER_BOOL, bool_value=v)
    return ParameterValue(type=ParameterType.PARAMETER_DOUBLE, double_value=float(v))


class PickPlace:
    def __init__(self, node, a):
        self.node, self.a = node, a
        self.arm = ArmMover(node)
        self.scene = SceneMeasurer(node, model_path=a.model, stand_model_path=a.stand_model)
        self.setp = node.create_client(SetParameters, f'{GRASP}/set_parameters')
        self.getp = node.create_client(GetParameters, f'{GRASP}/get_parameters')
        self.target_pub = node.create_publisher(PointStamped, '/cola/target_point', 1)
        self.status = None
        self.started = False
        node.create_subscription(String, '/cola/grasp_status', lambda m: setattr(self, 'status', m.data), 10)
        self.live = []
        node.create_subscription(PointStamped, '/cola/live_point', lambda m: self.live.append(m), 20)

    def log(self, s):
        print(s, flush=True)

    def call(self, client, req, timeout=5.0):
        if not client.wait_for_service(timeout_sec=timeout):
            raise RuntimeError(f'{client.srv_name} 없음 (grasp_node 실행 확인)')
        f = client.call_async(req)
        rclpy.spin_until_future_complete(self.node, f, timeout_sec=timeout)
        return f.result()

    def set_params(self, **kw):
        req = SetParameters.Request(parameters=[Parameter(name=k, value=_pv(v)) for k, v in kw.items()])
        for r, k in zip(self.call(self.setp, req).results, kw):
            if not r.successful:
                raise RuntimeError(f'파라미터 {k} 설정 실패: {r.reason}')

    def get_param(self, name):
        v = self.call(self.getp, GetParameters.Request(names=[name])).values[0]
        return v.double_value

    def live_target(self, n=15, timeout=10.0):
        """검출기 결과(/cola/live_point) n개 중앙값 -> link1 앞면 점"""
        from tf2_geometry_msgs import do_transform_point
        self.live.clear()
        t0 = time.time()
        while len(self.live) < n:
            if time.time() - t0 > timeout:
                raise RuntimeError('검출기 결과 없음 (cola_detector, 캔 위치 확인)')
            rclpy.spin_once(self.node, timeout_sec=0.05)
        P = np.median([[m.point.x, m.point.y, m.point.z] for m in self.live], 0)
        m = self.live[-1]
        m.point.x, m.point.y, m.point.z = map(float, P)
        tf = self.scene.tfb.lookup_transform('link1', m.header.frame_id, rclpy.time.Time())
        p = do_transform_point(m, tf).point
        return np.array([p.x, p.y, p.z])

    def send_and_wait(self, front, timeout):
        while self.target_pub.get_subscription_count() == 0:
            rclpy.spin_once(self.node, timeout_sec=0.1)
        m = PointStamped()
        m.header.frame_id = 'link1'
        m.point.x, m.point.y, m.point.z = map(float, front)
        self.status = None
        self.target_pub.publish(m)
        t0 = time.time()
        while self.status in (None, 'busy') and time.time() - t0 < timeout:
            rclpy.spin_once(self.node, timeout_sec=0.1)
        return self.status

    def run(self):
        a = self.a
        t0 = time.time()                      # 노드 탐색(discovery) 시간 확보: 최대 5초 동안 1/1 이 될 때까지
        while True:
            self.arm.spin_for(0.5)
            n_g, n_m = count_nodes(self.node, 'cola_grasp'), count_nodes(self.node, 'move_group')
            if (n_g, n_m) == (1, 1) or n_g > 1 or n_m > 1 or time.time() - t0 > 5.0:
                break
        if n_g != 1 or n_m != 1:
            raise RuntimeError(f'노드 개수 이상: cola_grasp={n_g}, move_group={n_m} (각 1개여야 함). 남은 노드 정리 후 재시도')
        self.set_params(execute=False)

        self.log('1) home 자세에서 캔 측정')
        self.arm.move(a.look, a.move_time)
        front = self.live_target()
        can = self.scene.measure_can()
        if not can['top_visible']:
            raise RuntimeError('캔 윗면이 화면 위로 잘림 -> 캔을 조금 멀리 두거나 관찰 자세 조정')
        bottom = can['top_z'] - a.can_height
        grasp_z = bottom + a.can_height / 2 + a.grasp_above_center
        self.log(f'   캔 앞면 (link1) x={front[0]:.3f} y={front[1]:.3f} z={front[2]:.3f}, '
                 f'윗면 z={can["top_z"]:.3f}, 바닥 z={bottom:.3f}, 집는 높이 z={grasp_z:.3f}')

        self.log('2) 받침대 관찰 자세에서 받침대 측정')
        self.arm.move(a.place_look, a.move_time)
        st = self.scene.measure_stand()
        c = st['center']
        depth_off = self.get_param('grasp_depth_offset')
        yaw, r = math.degrees(math.atan2(c[1], c[0])), math.hypot(c[0], c[1])
        self.log(f'   받침대 중심 (link1) x={c[0]:.3f} y={c[1]:.3f}, 윗면 z={c[2]:.3f} '
                 f'(방향 {yaw:.0f}°, 거리 {r:.3f} m, 반지름 {st["radius"]:.3f})')
        if math.dist(c[:2], front[:2]) < 0.10:
            raise RuntimeError('받침대가 캔 자리와 10 cm 이내 -> 측정 오류이거나 너무 가까움')

        params = dict(place_enabled=True, place_yaw_deg=yaw, place_radius=r + depth_off,
                      place_dz=(c[2] + a.place_clear) - bottom, grasp_z_offset=grasp_z - front[2])
        self.set_params(**params)
        self.log('   설정: ' + ', '.join(f'{k}={v:.3f}' if isinstance(v, float) else f'{k}={v}'
                                       for k, v in params.items()))

        self.log('3) 계산만 (execute=false)')
        self.arm.move(a.look, a.move_time)
        st_ = self.send_and_wait(front, 30.0)
        if st_ != 'planned':
            raise RuntimeError(f'계산 실패: {st_}')
        self.log('   계산 통과 (pre-grasp / grasp / lift / 받침대 위 / 놓기 / 뒤로)')
        if not a.execute:
            self.log('--execute 없음: 여기서 종료')
            return
        self.started = True                   # 여기부터 팔이 캔을 향해 움직임
        self.log('4) 실제 실행')
        self.set_params(execute=True)
        try:
            st_ = self.send_and_wait(front, 240.0)
        finally:
            self.set_params(execute=False)
        self.log(f'   결과: {st_}')
        if st_ != 'placed':
            raise RuntimeError(f'실행 실패: {st_}')


def main(argv=None):
    ap = argparse.ArgumentParser(prog='pick_place')
    ap.add_argument('--execute', action='store_true', help='실제 집기·놓기 (없으면 측정·계산만)')
    ap.add_argument('--off', action='store_true', help='끝나면 준비 자세 -> 전원 끄기')
    ap.add_argument('--can-height', type=float, default=0.135, help='캔 높이 [m]')
    ap.add_argument('--grasp-above-center', type=float, default=0.013, help='캔 중심보다 위로 잡기 [m]')
    ap.add_argument('--place-clear', type=float, default=0.005, help='놓을 때 받침대 위 여유 [m]')
    ap.add_argument('--look', type=float, nargs=4, default=POSES['home'], help='캔 관찰 자세')
    ap.add_argument('--place-look', type=float, nargs=4, default=[-0.9, -1.57, 1.37, 0.45],
                    help='받침대 관찰 자세 (기본: 오른쪽 약 50°)')
    ap.add_argument('--move-time', type=float, default=6.0)
    ap.add_argument('--model', default='/home/orin/yolo/coke_yolo26n.engine', help='캔 검출 모델 (코카콜라 전용)')
    ap.add_argument('--stand-model', default='/home/orin/yolo/yolo26n.engine', help='흰 받침대 검출 모델 (COCO)')
    a = ap.parse_args(rclpy.utilities.remove_ros_args(argv or sys.argv)[1:])
    rclpy.init()
    node = rclpy.create_node('pick_place')
    ok = False
    pp = None
    try:
        pp = PickPlace(node, a)
        pp.run()
        ok = True
    except Exception as e:  # noqa: BLE001
        print(f'중단: {e}', flush=True)
    finally:
        if not ok and pp is not None and not pp.started:
            # 측정·계산 단계 실패: 팔은 관찰 자세뿐 -> home 으로 두고 전원 유지 (바로 재시도 가능)
            try:
                ArmMover(node).move(POSES['home'], a.move_time)
                print('측정 단계 실패 -> home 자세, 전원 유지. 원인 해결 후 다시 실행 (끝낼 땐 arm_off)', flush=True)
            except Exception as e:  # noqa: BLE001
                print(f'home 이동 실패: {e}', flush=True)
            node.destroy_node()
            rclpy.try_shutdown()
        elif a.off:
            try:
                ArmMover(node).move(POSES['ready'], a.move_time)
            finally:
                node.destroy_node()
                rclpy.try_shutdown()
                stop_hardware_node()
                s = opencr_read()
                print(f"전원 끔: 팔 토크={s['torque_joints']} (0=꺼짐)")
        else:
            node.destroy_node()
            rclpy.try_shutdown()
    sys.exit(0 if ok else 1)
