import math
import numpy as np
from omx_cola_grasp.robot_tools import fit_circle, tick_to_rad


def test_fit_circle_partial_arc():
    # 받침대 윗면의 뒤쪽 절반만 보이는 경우에도 중심을 찾아야 함
    th = np.linspace(-0.5, 2.6, 200)
    xy = np.c_[0.287 + 0.055 * np.cos(th), -0.166 + 0.055 * np.sin(th)]
    xy += np.random.default_rng(0).normal(0, 0.001, xy.shape)
    c, r = fit_circle(xy)
    assert np.linalg.norm(c - [0.287, -0.166]) < 0.003 and abs(r - 0.055) < 0.003


def test_tick_to_rad():
    assert tick_to_rad(2048) == 0.0
    assert abs(tick_to_rad(4096) - math.pi) < 1e-9
