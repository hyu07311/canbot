"""bbox + 뎁스 이미지 -> 3D 점. ROS/numpy 없이 테스트 가능하도록 순수 파이썬 (리스트/numpy 모두 지원)."""
from typing import Optional, Sequence, Tuple


def robust_depth(depth, x1: int, y1: int, x2: int, y2: int, scale: float,
                 center_ratio: float = 0.4, min_m: float = 0.1, max_m: float = 3.0,
                 percentile: float = 0.5) -> Optional[float]:
    """bbox 중앙 영역(center_ratio)의 유효 뎁스 분위수 [m] (기본 중앙값). depth[v][u] (uint16 mm면 scale=0.001).

    투명 페트병은 뒤 배경 거리가 섞이므로 percentile을 낮게(예 0.15) 주면 병 앞면을 잡음."""
    cx, cy = (x1 + x2) / 2, (y1 + y2) / 2
    hw, hh = (x2 - x1) * center_ratio / 2, (y2 - y1) * center_ratio / 2
    u0, u1 = int(cx - hw), int(cx + hw) + 1
    v0, v1 = int(cy - hh), int(cy + hh) + 1
    h, w = len(depth), len(depth[0])
    vals = []
    for v in range(max(v0, 0), min(v1, h)):
        row = depth[v]
        for u in range(max(u0, 0), min(u1, w)):
            d = float(row[u]) * scale
            if min_m <= d <= max_m:
                vals.append(d)
    if not vals:
        return None
    vals.sort()
    return vals[min(int(len(vals) * percentile), len(vals) - 1)]


def deproject(u: float, v: float, d: float, k: Sequence[float]) -> Tuple[float, float, float]:
    """핀홀 역투영. k = CameraInfo.k (3x3 row-major). 결과는 카메라 optical 프레임 (z 전방)."""
    fx, cx, fy, cy = k[0], k[2], k[4], k[5]
    return (u - cx) * d / fx, (v - cy) * d / fy, d
