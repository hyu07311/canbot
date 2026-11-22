import os
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
from omx_cola_grasp.depth_utils import deproject, robust_depth  # noqa: E402


class TestDepth(unittest.TestCase):
    def test_median_ignores_holes_and_background(self):
        depth = [[0] * 100 for _ in range(100)]
        for v in range(30, 70):
            for u in range(30, 70):
                depth[v][u] = 500          # 캔 0.5 m
        depth[50][50] = 0                  # 구멍
        depth[49][49] = 9000               # 튀는 값
        self.assertAlmostEqual(robust_depth(depth, 20, 20, 80, 80, 0.001), 0.5)

    def test_no_valid(self):
        self.assertIsNone(robust_depth([[0] * 10] * 10, 0, 0, 9, 9, 0.001))

    def test_deproject_center(self):
        k = [600, 0, 320, 0, 600, 240, 0, 0, 1]
        self.assertEqual(deproject(320, 240, 1.0, k), (0.0, 0.0, 1.0))
        x, y, z = deproject(380, 240, 2.0, k)
        self.assertAlmostEqual(x, 0.2)


if __name__ == '__main__':
    unittest.main()


def test_low_percentile_ignores_background_behind_transparent_bottle():
    from omx_cola_grasp.depth_utils import robust_depth
    # 10x10 bbox: 60% 배경(0.42 m, 투명 부분 너머) + 40% 병 앞면(0.18 m)
    depth = [[420 if (u + v) % 5 < 3 else 180 for u in range(10)] for v in range(10)]
    assert abs(robust_depth(depth, 0, 0, 10, 10, 0.001, center_ratio=1.0) - 0.42) < 1e-6
    assert abs(robust_depth(depth, 0, 0, 10, 10, 0.001, center_ratio=1.0, percentile=0.15) - 0.18) < 1e-6
