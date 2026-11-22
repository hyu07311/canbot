"""Nav2 도착 후 미세 접근 로직 (ROS 불필요 -> 단위 테스트 가능).

Nav2 정지 오차(약 ±10 cm, ±10°) 때문에 캔이 팔 도달 범위 밖일 수 있음.
캔 위치(link1 기준)를 보면서 제자리 회전 -> 직진/후진으로 캔이 link1 앞 target_x 에 오게 맞춤.
"""
import math
from dataclasses import dataclass
from statistics import median
from typing import Iterable, Optional, Sequence, Tuple


@dataclass
class ApproachParams:
    target_x: float = 0.25        # 캔 중심이 link1에서 이만큼 앞에 오도록 [m] (도달 범위 0.20~0.30)
    x_tol: float = 0.02           # [m]
    yaw_tol: float = math.radians(4.0)    # 캔 방향 허용 오차
    yaw_resume: float = math.radians(8.0)  # 직진 중 이보다 틀어지면 다시 회전만
    k_lin: float = 0.8
    k_ang: float = 1.5
    max_lin: float = 0.05         # [m/s] 천천히 (캔을 밀지 않도록)
    max_ang: float = 0.3          # [rad/s]
    min_lin: float = 0.01         # 이보다 작으면 모터가 안 움직여서 하한
    min_ang: float = 0.05


def _clamp(v: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, v))


def _with_floor(v: float, floor: float, limit: float) -> float:
    if v == 0.0:
        return 0.0
    return math.copysign(_clamp(abs(v), floor, limit), v)


def median_point(points: Iterable[Sequence[float]]) -> Optional[Tuple[float, float, float]]:
    pts = list(points)
    if not pts:
        return None
    return tuple(median(p[i] for p in pts) for i in range(3))  # type: ignore[return-value]


def approach_cmd(x: float, y: float, p: ApproachParams = ApproachParams(),
                 rotating: bool = True) -> Tuple[float, float, bool, bool]:
    """캔 중심 (x, y) [link1 기준] -> (선속도, 각속도, 완료 여부, 다음 rotating 상태).

    link1은 base_link 중심선 위(-0.092 m 뒤)에 있어서 base 회전 = link1 기준 캔 방향 회전으로 근사.
    rotating=True 이면 방향 오차가 yaw_tol 안에 들 때까지 회전만, 이후 직진하면서 작은 보정.
    """
    yaw_err = math.atan2(y, x)
    x_err = x - p.target_x

    if rotating and abs(yaw_err) <= p.yaw_tol:
        rotating = False
    elif not rotating and abs(yaw_err) > p.yaw_resume:
        rotating = True

    if rotating:
        w = _with_floor(_clamp(p.k_ang * yaw_err, -p.max_ang, p.max_ang), p.min_ang, p.max_ang)
        return 0.0, w, False, True

    if abs(x_err) <= p.x_tol:
        return 0.0, 0.0, True, False

    v = _with_floor(_clamp(p.k_lin * x_err, -p.max_lin, p.max_lin), p.min_lin, p.max_lin)
    w = _clamp(p.k_ang * yaw_err, -p.max_ang, p.max_ang)
    return v, w, False, False


def yaw_to_quaternion(yaw: float) -> Tuple[float, float, float, float]:
    """(x, y, z, w)"""
    return 0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2)
