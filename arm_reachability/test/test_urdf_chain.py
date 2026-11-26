import math
import os
import sys
import unittest

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src'))
from arm_reachability.fk import ur5_model                       # noqa: E402
from arm_reachability.reachability_map import ReachabilityMap, build_map   # noqa: E402
from arm_reachability.urdf_chain import chain_model_from_urdf    # noqa: E402

URDF = open(os.path.join(os.path.dirname(__file__), 'data', 'ur5_chain.urdf')).read()


def _skew(v):
    return np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])


def _expm_rot(axis, q):
    """Rotation by matrix exponential of the skew matrix (Taylor series): a route independent of Rodrigues' formula."""
    K = _skew(axis) * q
    R, term = np.eye(3), np.eye(3)
    for k in range(1, 30):
        term = term @ K / k
        R = R + term
    return R


def _reference_fk(model, q):
    """Plain loop over the URDF text, own parsing of rpy via matrix exponentials of each axis angle."""
    import xml.etree.ElementTree as ET
    root = ET.fromstring(URDF)
    T = np.eye(4)
    qi = 0
    for j in root.findall('joint'):
        o = j.find('origin')
        xyz = [float(v) for v in o.get('xyz').split()]
        r, p, y = [float(v) for v in o.get('rpy').split()]
        R = _expm_rot([0, 0, 1], y) @ _expm_rot([0, 1, 0], p) @ _expm_rot([1, 0, 0], r)
        A = np.eye(4); A[:3, :3] = R; A[:3, 3] = xyz
        T = T @ A
        if j.get('type') == 'revolute':
            ax = np.array([float(v) for v in j.find('axis').get('xyz').split()])
            B = np.eye(4); B[:3, :3] = _expm_rot(ax / np.linalg.norm(ax), q[qi])
            T = T @ B
            qi += 1
    return T


class TestChain(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.m = chain_model_from_urdf(URDF, 'ur5_base_link', 'gripper_tcp')

    def test_six_joints_with_the_description_limits(self):
        self.assertEqual(self.m.n, 6)
        self.assertAlmostEqual(math.degrees(self.m.upper[1]), 42.4, 1)
        self.assertAlmostEqual(math.degrees(self.m.lower[5]), 30.0, 1)

    def test_agrees_with_an_independent_chain_product_to_1_mm_and_0_1_deg(self):
        rng = np.random.default_rng(1)
        q = self.m.sample(1000, rng)
        T = self.m.fk(q)
        worst_p = worst_a = 0.0
        for i in range(len(q)):
            R = _reference_fk(self.m, q[i])
            worst_p = max(worst_p, float(np.linalg.norm(T[i, :3, 3] - R[:3, 3])))
            c = float(np.clip(np.trace(T[i, :3, :3].T @ R[:3, :3]) / 2 - 0.5, -1, 1))
            worst_a = max(worst_a, math.degrees(math.acos(c)))
        self.assertLess(worst_p, 1e-3)
        self.assertLess(worst_a, 0.1)

    def test_close_to_the_nominal_dh_model(self):
        q = self.m.sample(500, np.random.default_rng(2))
        dh = ur5_model()
        d = np.linalg.norm(self.m.fk(q)[:, :3, 3] - dh.fk(q)[:, :3, 3], axis=1)
        self.assertLess(d.max(), 0.02)           # the calibrated description differs from nominal DH by a few mm

    def test_approach_axis_is_the_tip_x_axis(self):
        q = self.m.sample(50, np.random.default_rng(3))
        _, ax = self.m.tool_axes(q)
        self.assertTrue(np.allclose(np.linalg.norm(ax, axis=1), 1.0))
        np.testing.assert_allclose(ax, self.m.fk(q)[:, :3, 0], atol=1e-12)

    def test_unknown_base_and_bad_joint_type_are_refused(self):
        with self.assertRaises(ValueError):
            chain_model_from_urdf(URDF, 'no_such_link', 'gripper_tcp')
        with self.assertRaises(ValueError):
            chain_model_from_urdf(URDF.replace('type="revolute"', 'type="prismatic"', 1), 'ur5_base_link', 'gripper_tcp')

    def test_a_map_of_the_chain_model_knows_it_and_rejects_the_dh_model(self):
        rm = build_map(self.m, voxel=0.1, n_dirs=16, samples=100_000, chunk=50_000, seed=1)
        self.assertIsNone(rm.matches(self.m))
        self.assertIsNotNone(rm.matches(ur5_model()))
        self.assertIsNotNone(ReachabilityMap(0.1, rm.origin, rm.comfort, rm.dirs, ur5_model().signature()).matches(self.m))

    def test_config_with_a_description_uses_its_chain_else_dh(self):
        import yaml
        from arm_reachability.config import model_from_config
        cfg = yaml.safe_load(open(os.path.join(os.path.dirname(__file__), '..', 'config', 'ur5_mobipick.yaml')))
        self.assertEqual(type(model_from_config(cfg, URDF)).__name__, 'ChainArmModel')
        self.assertEqual(type(model_from_config(cfg, None)).__name__, 'ArmModel')
        from arm_reachability.config import ChainUnavailable
        for urdf, prefix in ((None, ''), (URDF, 'other/')):                      # no description / chain not found
            with self.assertRaises(ChainUnavailable) as cm:
                model_from_config(cfg, urdf, prefix, allow_dh=False)
            # the message says whether there was no description at all or its chain was unusable
            self.assertIn('no robot description' if urdf is None else 'not usable', str(cm.exception))
        self.assertEqual(type(model_from_config(cfg, URDF, '', allow_dh=False)).__name__, 'ChainArmModel')
        self.assertEqual(type(model_from_config(cfg, URDF, 'other/')).__name__, 'ArmModel')   # prefix not in this description

    def test_fresh_joint_sets_land_in_reached_voxels(self):
        """1000 joint sets inside the limits, another seed than the build: >= 99 % land in a voxel the map marks reached."""
        import yaml
        cfg = yaml.safe_load(open(os.path.join(os.path.dirname(__file__), '..', 'config', 'ur5_mobipick.yaml')))
        rm = build_map(self.m, voxel=0.1, lo=cfg['lo'], hi=cfg['hi'], n_dirs=16, samples=1_500_000, chunk=250_000, seed=0)
        q = self.m.sample(1000, np.random.default_rng(12345))
        pos, axis = self.m.tool_axes(q)
        inside = np.all((pos >= rm.origin) & (pos < rm.origin + np.array(rm.comfort.shape[:3]) * rm.voxel), axis=1)
        s = rm.score_at(pos[inside])
        self.assertGreaterEqual(float((s > 0).sum()) / len(q), 0.99)
        # the bin level (approach direction) is not part of the bar; the position level is
        self.assertEqual(int(inside.sum()), len(q))      # the map box holds the whole reach
    def test_the_signature_sees_the_approach_axis_the_tail_and_the_joint_limits(self):
        base = self.m.signature()
        import copy
        for what in ('approach_axis', 'tail', 'limit'):
            other = chain_model_from_urdf(URDF, 'ur5_base_link', 'gripper_tcp')
            if what == 'approach_axis':
                other.approach_axis = np.array([0.0, 0.0, 1.0])
            elif what == 'tail':
                other.tail = other.tail.copy(); other.tail[0, 3] += 0.01
            else:
                other.lower = other.lower.copy(); other.lower[2] += 0.1
            self.assertNotEqual(other.signature(), base, what)
        self.assertEqual(chain_model_from_urdf(URDF, 'ur5_base_link', 'gripper_tcp').signature(), base)


if __name__ == '__main__':
    unittest.main()
