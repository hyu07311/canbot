"""IK 단위 테스트. ROS 없이 `python3 -m unittest discover -s test` 로 실행 가능."""
import math
import os
import random
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
from omx_cola_grasp.omx_ik import (OmxGeometry, ee_quaternion, fk, ik,  # noqa: E402
                                   ik_search_pitch, within_limits)

G = OmxGeometry()


class TestOmxIk(unittest.TestCase):
    def test_zero_pose_fk(self):
        x, y, z, p = fk([0, 0, 0, 0])
        self.assertAlmostEqual(x, 0.012 + 0.024 + 0.124 + 0.126, places=9)
        self.assertAlmostEqual(z, 0.017 + 0.0595 + 0.128, places=9)
        self.assertAlmostEqual(y, 0.0)
        self.assertAlmostEqual(p, 0.0)

    def test_roundtrip_random(self):
        rng = random.Random(0)
        solved = 0
        for _ in range(5000):
            q = [rng.uniform(lo, hi) for lo, hi in G.limits]
            x, y, z, p = fk(q)
            sol = ik(x, y, z, p)
            if sol is None:
                sol = ik(x, y, z, p, elbow_up=False)
            if sol is None:
                continue
            solved += 1
            x2, y2, z2, p2 = fk(sol)
            self.assertLess(math.dist((x, y, z), (x2, y2, z2)), 1e-9)
            self.assertAlmostEqual(math.remainder(p - p2, 2 * math.pi), 0.0, places=9)
            self.assertTrue(within_limits(sol, G))
        self.assertGreater(solved, 2500)

    def test_unreachable(self):
        self.assertIsNone(ik(1.0, 0.0, 0.1, 0.0))

    def test_pitch_search_typical_grasp(self):
        # 전방 25cm, 높이 5cm 지점의 캔을 수평 집기
        res = ik_search_pitch(0.25, 0.05, 0.05, preferred_pitch=0.0)
        self.assertIsNotNone(res)
        q, p = res
        x, y, z, p2 = fk(q)
        self.assertLess(math.dist((x, y, z), (0.25, 0.05, 0.05)), 1e-9)
        self.assertAlmostEqual(p, p2, places=9)

    def test_quaternion_unit(self):
        qx, qy, qz, qw = ee_quaternion(0.7, 0.3)
        self.assertAlmostEqual(qx * qx + qy * qy + qz * qz + qw * qw, 1.0)




class TestPlanGrasp(unittest.TestCase):
    def test_all_three_poses_reachable(self):
        from omx_cola_grasp.omx_ik import plan_grasp
        for c in [(0.253, 0.0, 0.05), (0.281, 0.09, 0.0), (0.232, -0.058, -0.10)]:
            res = plan_grasp(*c, preferred_pitch=0.0, pitch_min=-0.3)
            self.assertIsNotNone(res, c)
            p, q_pre, q_grasp, q_lift = res
            x, y, z, _ = fk(q_grasp)
            self.assertLess(math.dist((x, y, z), c), 1e-9)
            xl, yl, zl, _ = fk(q_lift)
            self.assertAlmostEqual(zl, c[2] + 0.06, places=9)
            xp, yp, zp, _ = fk(q_pre)
            self.assertAlmostEqual(math.dist((xp, yp, zp), c), 0.07, places=9)

    def test_too_far(self):
        from omx_cola_grasp.omx_ik import plan_grasp
        self.assertIsNone(plan_grasp(0.483, 0.0, 0.0))


if __name__ == '__main__':
    unittest.main()
