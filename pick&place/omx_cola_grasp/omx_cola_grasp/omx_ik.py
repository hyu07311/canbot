"""OpenMANIPULATOR-X 해석적(analytic) IK / FK.

ROS 의존성이 없는 순수 파이썬 모듈이라 PC에서도 단독 테스트할 수 있다.

좌표계: 모든 위치는 매니퓰레이터의 link1 프레임 기준 (x 전방, z 위).
pitch: 그리퍼가 수평에서 아래로 기울어진 각도 [rad]. 0 = 수평, +pi/2 = 수직 아래.

치수는 open_manipulator_x URDF 기준. 설치된 URDF와 다르면 OmxGeometry 값을 고칠 것.
"""
import math
from dataclasses import dataclass, field
from typing import List, Optional, Sequence, Tuple


@dataclass
class OmxGeometry:
    j1_xyz: Tuple[float, float] = (0.012, 0.017)      # link1 -> joint1 (x, z)
    j2_z: float = 0.0595                              # joint1 -> joint2 (z)
    upper_arm: Tuple[float, float] = (0.024, 0.128)   # joint2 -> joint3 (x, z)
    forearm: float = 0.124                            # joint3 -> joint4 (x)
    ee: float = 0.126                                 # joint4 -> end_effector_link (x)
    # [lower, upper] rad, URDF: j1 ±0.9pi, j2 -0.57pi~0.5pi, j3 -0.3pi~0.44pi, j4 -0.57pi~0.65pi
    limits: List[Tuple[float, float]] = field(default_factory=lambda: [
        (-0.9 * math.pi, 0.9 * math.pi),
        (-0.57 * math.pi, 0.5 * math.pi),
        (-0.3 * math.pi, 0.44 * math.pi),
        (-0.57 * math.pi, 0.65 * math.pi),
    ])

    @property
    def shoulder(self) -> Tuple[float, float]:
        """joint2 위치 (r, z), link1 기준."""
        return self.j1_xyz[0], self.j1_xyz[1] + self.j2_z

    @property
    def l1(self) -> float:
        return math.hypot(*self.upper_arm)

    @property
    def upper_arm_elev0(self) -> float:
        """joint2=0일 때 상완의 수평 대비 앙각 (~79.4도)."""
        return math.atan2(self.upper_arm[1], self.upper_arm[0])


def fk(q: Sequence[float], g: OmxGeometry = OmxGeometry()) -> Tuple[float, float, float, float]:
    """관절각 -> (x, y, z, pitch). 각 관절은 y축 회전(+는 아래로 숙임)."""
    q1, q2, q3, q4 = q
    ux, uz = g.upper_arm
    r = (g.shoulder[0]
         + ux * math.cos(q2) + uz * math.sin(q2)
         + g.forearm * math.cos(q2 + q3)
         + g.ee * math.cos(q2 + q3 + q4))
    z = (g.shoulder[1]
         - ux * math.sin(q2) + uz * math.cos(q2)
         - g.forearm * math.sin(q2 + q3)
         - g.ee * math.sin(q2 + q3 + q4))
    return r * math.cos(q1), r * math.sin(q1), z, q2 + q3 + q4


def within_limits(q: Sequence[float], g: OmxGeometry, tol: float = 1e-6) -> bool:
    return all(lo - tol <= a <= hi + tol for a, (lo, hi) in zip(q, g.limits))


def ik(x: float, y: float, z: float, pitch: float, g: OmxGeometry = OmxGeometry(),
       elbow_up: bool = True) -> Optional[List[float]]:
    """(x, y, z, pitch) -> [q1..q4]. 도달 불가 또는 관절 한계 초과면 None."""
    q1 = math.atan2(y, x)
    r = math.hypot(x, y) - g.shoulder[0]
    zz = z - g.shoulder[1]
    # 손목(joint4) 위치
    rw = r - g.ee * math.cos(pitch)
    zw = zz + g.ee * math.sin(pitch)

    l1, l2 = g.l1, g.forearm
    c = (rw * rw + zw * zw - l1 * l1 - l2 * l2) / (2 * l1 * l2)
    if c < -1.0 or c > 1.0:
        return None
    gamma = math.acos(c) * (1 if elbow_up else -1)          # 상완-전완 사이 각
    a = math.atan2(zw, rw) + math.atan2(l2 * math.sin(gamma), l1 + l2 * math.cos(gamma))
    b = a - gamma                                            # 전완 앙각

    q2 = g.upper_arm_elev0 - a
    q3 = -b - q2
    q4 = pitch + b
    q = [_wrap(v) for v in (q1, q2, q3, q4)]
    return q if within_limits(q, g) else None


def ik_search_pitch(x: float, y: float, z: float, preferred_pitch: float = 0.0,
                    pitch_min: float = -0.5, pitch_max: float = math.pi / 2,
                    step: float = math.radians(2.0), g: OmxGeometry = OmxGeometry()
                    ) -> Optional[Tuple[List[float], float]]:
    """선호 pitch에서 가까운 순서로 탐색해 처음으로 풀리는 해를 반환. (q, pitch)."""
    n = int(max(preferred_pitch - pitch_min, pitch_max - preferred_pitch) / step) + 1
    for i in range(n + 1):
        for p in ((preferred_pitch,) if i == 0 else
                  (preferred_pitch + i * step, preferred_pitch - i * step)):
            if pitch_min - 1e-9 <= p <= pitch_max + 1e-9:
                q = ik(x, y, z, p, g)
                if q is not None:
                    return q, p
    return None


def plan_grasp(*args, **kwargs):
    """plan_grasp_candidates의 첫 후보. 반환: (pitch, q_pre, q_grasp, q_lift) 또는 None."""
    return next(plan_grasp_candidates(*args, **kwargs), None)


def plan_grasp_candidates(cx: float, cy: float, cz: float, preferred_pitch: float = 0.0,
                          pitch_min: float = -0.5, pitch_max: float = math.pi / 2,
                          pregrasp_distance: float = 0.07, lift_height: float = 0.06,
                          step: float = math.radians(2.0), g: OmxGeometry = OmxGeometry()):
    """pre-grasp / grasp / lift 세 자세가 모두 풀리는 pitch를 선호값에서 가까운 순으로 생성.

    yield: (pitch, q_pre, q_grasp, q_lift). 충돌 검사는 호출 측(MoveIt)에서.
    pre-grasp는 그리퍼 축 방향으로 pregrasp_distance 만큼 뒤로 물러난 점.
    """
    yaw = math.atan2(cy, cx)
    n = int(max(preferred_pitch - pitch_min, pitch_max - preferred_pitch) / step) + 1
    for i in range(n + 1):
        for p in ((preferred_pitch,) if i == 0 else
                  (preferred_pitch + i * step, preferred_pitch - i * step)):
            if not (pitch_min - 1e-9 <= p <= pitch_max + 1e-9):
                continue
            q_grasp = ik(cx, cy, cz, p, g)
            if q_grasp is None:
                continue
            dx = math.cos(p) * math.cos(yaw)
            dy = math.cos(p) * math.sin(yaw)
            dz = -math.sin(p)
            d = pregrasp_distance
            q_pre = ik(cx - d * dx, cy - d * dy, cz - d * dz, p, g)
            q_lift = ik(cx, cy, cz + lift_height, p, g)
            if q_pre is not None and q_lift is not None:
                yield p, q_pre, q_grasp, q_lift


def ee_quaternion(yaw: float, pitch: float) -> Tuple[float, float, float, float]:
    """yaw(z) 후 pitch(y) 회전의 쿼터니언 (x, y, z, w). 4축이라 roll은 항상 0."""
    cz, sz = math.cos(yaw / 2), math.sin(yaw / 2)
    cy, sy = math.cos(pitch / 2), math.sin(pitch / 2)
    return (-sz * sy, cz * sy, sz * cy, cz * cy)


def _wrap(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))
