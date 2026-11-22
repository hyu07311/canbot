import math
import os
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
from omx_cola_grasp.approach import ApproachParams, approach_cmd, median_point, yaw_to_quaternion  # noqa: E402


class TestApproach(unittest.TestCase):
    P = ApproachParams()

    def test_rotates_first_when_off_axis(self):
        v, w, done, rot = approach_cmd(0.40, 0.10, self.P)
        self.assertEqual(v, 0.0)
        self.assertGreater(w, 0.0)      # 캔이 왼쪽(+y) -> 반시계(+) 회전
        self.assertFalse(done)
        self.assertTrue(rot)

    def test_drives_forward_when_far(self):
        v, w, done, rot = approach_cmd(0.40, 0.0, self.P, rotating=False)
        self.assertAlmostEqual(v, self.P.max_lin)
        self.assertFalse(done)
        self.assertFalse(rot)

    def test_backs_up_when_too_close(self):
        v, _, done, _ = approach_cmd(0.15, 0.0, self.P, rotating=False)
        self.assertLess(v, 0.0)
        self.assertFalse(done)

    def test_done_in_range(self):
        v, w, done, _ = approach_cmd(0.255, 0.005, self.P)
        self.assertEqual((v, w), (0.0, 0.0))
        self.assertTrue(done)

    def test_hysteresis(self):
        # 회전 끝난 뒤 6° 틀어짐: yaw_resume(8°) 안이라 계속 직진
        y = 0.40 * math.tan(math.radians(6))
        v, _, _, rot = approach_cmd(0.40, y, self.P, rotating=False)
        self.assertGreater(v, 0.0)
        self.assertFalse(rot)
        # 회전 중이면 6°는 yaw_tol(4°) 밖이라 계속 회전
        v, _, _, rot = approach_cmd(0.40, y, self.P, rotating=True)
        self.assertEqual(v, 0.0)
        self.assertTrue(rot)

    def test_min_speed_floor(self):
        v, _, done, _ = approach_cmd(0.275, 0.0, self.P, rotating=False)
        self.assertFalse(done)
        self.assertGreaterEqual(v, self.P.min_lin)

    def test_median_rejects_outlier(self):
        pts = [(0.25, 0.0, 0.05)] * 4 + [(1.5, 0.3, 0.2)]
        self.assertEqual(median_point(pts), (0.25, 0.0, 0.05))
        self.assertIsNone(median_point([]))

    def test_quaternion(self):
        x, y, z, w = yaw_to_quaternion(math.pi / 2)
        self.assertAlmostEqual(z, math.sqrt(0.5))
        self.assertAlmostEqual(w, math.sqrt(0.5))


if __name__ == '__main__':
    unittest.main()
