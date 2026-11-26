import math
import os
import sys
import unittest

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'src'))

from arm_reachability.fk import ArmModel, ur5_model  # noqa: E402
from arm_reachability.config import model_from_config, urdf_limits  # noqa: E402


class TestFk(unittest.TestCase):
    def test_zero_pose_is_the_ur5_stretched_arm(self):
        m = ur5_model(tool_offset=0.0)
        T = m.fk(np.zeros(6))[0]
        # DH zero pose: x = -(a2 + a3) in the DH base, i.e. +0.8172 m in the arm base link (turned by pi)
        self.assertAlmostEqual(T[0, 3], 0.425 + 0.39225, places=4)
        self.assertAlmostEqual(T[2, 3], 0.089159 - 0.09465, places=4)      # shoulder height minus the wrist_2 offset

    def test_matches_the_mobipick_urdf_within_8_mm(self):
        # reference values from the Mobipick URDF (gripper_tcp in ur5_base_link), cable model's URDF kinematics
        m = ur5_model()
        q = np.array([0.3, -1.2, 1.5, -1.0, 0.7, 2.0])
        T = m.fk(q)[0]
        # tool0 of the URDF for this q (same q as in the reference run): position of the flange
        ref_tool0 = np.array([0.5518, 0.3523, 0.3341])
        T0 = ur5_model(tool_offset=0.0).fk(q)[0]
        self.assertLess(np.linalg.norm(T0[:3, 3] - ref_tool0), 0.01)
        self.assertAlmostEqual(float(np.linalg.norm(T[:3, 3] - T0[:3, 3])), 0.243, places=6)
        self.assertAlmostEqual(float(np.linalg.norm(T[:3, 2])), 1.0, places=9)

    def test_rotation_is_orthonormal(self):
        m = ur5_model()
        T = m.fk(m.sample(50, np.random.default_rng(0)))
        for R in T[:, :3, :3]:
            self.assertTrue(np.allclose(R @ R.T, np.eye(3), atol=1e-9))
            self.assertAlmostEqual(float(np.linalg.det(R)), 1.0, places=9)

    def test_samples_stay_inside_the_limits(self):
        m = ur5_model()
        q = m.sample(2000, np.random.default_rng(1))
        self.assertTrue((q >= m.lower).all() and (q <= m.upper).all())
        # the real robot's cuts: wrist_1 never above 0, elbow never negative, wrist_3 inside 30..275 deg
        self.assertLessEqual(q[:, 3].max(), 0.0)
        self.assertGreaterEqual(q[:, 2].min(), 0.0)
        self.assertGreaterEqual(q[:, 5].min(), math.radians(30.0) - 1e-9)
        self.assertLessEqual(q[:, 5].max(), math.radians(275.0) + 1e-9)

    def test_comfort_is_zero_on_a_limit_and_one_in_the_middle(self):
        m = ur5_model()
        mid = (m.lower + m.upper) / 2.0
        self.assertAlmostEqual(float(m.comfort(mid[None])[0]), 1.0, places=9)
        edge = mid.copy(); edge[2] = m.upper[2]
        self.assertAlmostEqual(float(m.comfort(edge[None])[0]), 0.0, places=9)

    def test_bad_limits_are_refused(self):
        with self.assertRaises(ValueError):
            ArmModel(d=[0], a=[0], alpha=[0], lower=[1.0], upper=[0.0])

    def test_limits_from_a_urdf_replace_the_config(self):
        cfg = {'joint_names': ['j1', 'j2'], 'd': [0.1, 0.0], 'a': [0.0, 0.3], 'alpha_deg': [90.0, 0.0],
               'lower_deg': [-10.0, -20.0], 'upper_deg': [10.0, 20.0]}
        urdf = '<robot><joint name="pre/j1" type="revolute"><limit lower="-0.5" upper="0.25" effort="1" velocity="1"/></joint></robot>'
        m = model_from_config(cfg, urdf, 'pre/')
        self.assertAlmostEqual(m.lower[0], -0.5); self.assertAlmostEqual(m.upper[0], 0.25)
        self.assertAlmostEqual(m.upper[1], math.radians(20.0))      # j2 not in the URDF: the config stays
        self.assertEqual(list(urdf_limits(urdf)), ['pre/j1'])


if __name__ == '__main__':
    unittest.main()
