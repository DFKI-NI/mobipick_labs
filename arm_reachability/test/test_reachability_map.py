import os
import sys
import tempfile
import unittest

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'src'))

from arm_reachability.fk import ur5_model  # noqa: E402
from arm_reachability.reachability_map import ReachabilityMap, build_map, fibonacci_sphere  # noqa: E402

KW = dict(voxel=0.1, n_dirs=32, samples=600_000, chunk=200_000)


def tiny_map(reached, dirs):
    """3 x 1 x 1 voxels of 0.1 m at the origin; `reached` = indices of the direction bins reached in the middle voxel."""
    comfort = np.zeros((3, 1, 1, len(dirs)), np.float16)
    for d in reached:
        comfort[1, 0, 0, d] = 1.0
    return ReachabilityMap(0.1, np.zeros(3), comfort, np.array(dirs, float), {})


class TestScoringRules(unittest.TestCase):
    MID = [[0.15, 0.05, 0.05]]

    def test_points_outside_the_map_score_zero_never_the_last_voxel(self):
        m = tiny_map([0], [[1, 0, 0]])
        self.assertEqual(float(m.score_at(self.MID)[0]), 1.0)
        for p in ([5.0, 0.05, 0.05], [-0.01, 0.05, 0.05], [0.15, 0.05, 0.5], [0.3, 0.05, 0.05]):
            self.assertEqual(float(m.score_at([p])[0]), 0.0, p)
            self.assertEqual(float(m.score_at([p], [1, 0, 0])[0]), 0.0, p)
        self.assertFalse(m.line_score([0.15, 0.05, 0.05], [5.0, 0.05, 0.05]).reachable)

    def test_a_point_beyond_a_reached_last_corner_voxel_scores_zero(self):
        # every voxel reached, so a wrapped index (-1 = the last voxel) would score; the box corner is reached here
        comfort = np.ones((3, 2, 2, 1), np.float16)
        m = ReachabilityMap(0.1, np.zeros(3), comfort, np.array([[1.0, 0, 0]]), {})
        self.assertEqual(float(m.score_at([[0.25, 0.15, 0.15]])[0]), 1.0)              # the last voxel itself
        for p in ([0.35, 0.15, 0.15], [0.25, 0.25, 0.15], [0.25, 0.15, 0.25], [-0.01, 0.15, 0.15]):
            self.assertEqual(float(m.score_at([p])[0]), 0.0, p)
            self.assertEqual(float(m.score_at([p], [1, 0, 0])[0]), 0.0, p)

    def test_the_approach_axis_is_not_flipped(self):
        m = tiny_map([0], [[1, 0, 0], [-1, 0, 0], [0, 1, 0]])        # only +x is reached
        self.assertGreater(float(m.score_at(self.MID, [1, 0, 0])[0]), 0)
        self.assertEqual(float(m.score_at(self.MID, [-1, 0, 0])[0]), 0.0)
        self.assertEqual(float(m.score_at(self.MID, [0, 1, 0])[0]), 0.0)

    def test_the_default_tolerance_is_25_degrees_not_wider(self):
        a = np.radians(60.0)
        m = tiny_map([1], [[1, 0, 0], [np.cos(a), np.sin(a), 0]])   # only the bin 60 deg away from +x is reached
        self.assertEqual(float(m.score_at(self.MID, [1, 0, 0])[0]), 0.0)                 # default tolerance
        self.assertEqual(float(m.score_at(self.MID, [1, 0, 0], 25.0)[0]), 0.0)
        self.assertGreater(float(m.score_at(self.MID, [1, 0, 0], 70.0)[0]), 0)
        import inspect
        self.assertEqual(inspect.signature(ReachabilityMap.score_at).parameters['tol_deg'].default, 25.0)
        self.assertEqual(inspect.signature(ReachabilityMap.line_score).parameters['tol_deg'].default, 25.0)
        self.assertFalse(m.line_score([0.15, 0.05, 0.05], [0.16, 0.05, 0.05], [1, 0, 0]).reachable)

    def test_a_stored_map_of_another_grid_or_sampling_does_not_match(self):
        meta = dict(voxel=0.1, lo=[0, 0, 0], hi=[0.3, 0.1, 0.1], n_dirs=1, samples=100)
        m = tiny_map([0], [[1, 0, 0]]); m.meta = meta
        self.assertIsNone(m.matches_grid(0.1, [0, 0, 0], [0.3, 0.1, 0.1], 1, 100))
        for bad in ((0.05, [0, 0, 0], [0.3, 0.1, 0.1], 1, 100), (0.1, [0, 0, -1], [0.3, 0.1, 0.1], 1, 100),
                    (0.1, [0, 0, 0], [0.6, 0.1, 0.1], 1, 100), (0.1, [0, 0, 0], [0.3, 0.1, 0.1], 2, 100),
                    (0.1, [0, 0, 0], [0.3, 0.1, 0.1], 1, 99)):
            self.assertIsNotNone(m.matches_grid(*bad), bad)
        self.assertIsNotNone(tiny_map([0], [[1, 0, 0]]).matches_grid(0.1, [0, 0, 0], [0.3, 0.1, 0.1], 1, 100))   # no meta


class TestMap(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.model = ur5_model()
        cls.rm = build_map(cls.model, seed=3, **KW)

    def test_fibonacci_directions_are_unit_and_spread(self):
        d = fibonacci_sphere(64)
        self.assertTrue(np.allclose(np.linalg.norm(d, axis=1), 1.0))
        self.assertLess(abs(d.mean(axis=0)).max(), 0.05)

    def test_every_sample_lands_in_a_cell_at_least_as_comfortable(self):
        # regenerate the first chunk of samples (same seed and chunking) and look each one up in the map
        rng = np.random.default_rng(3)
        q = self.model.sample(KW['chunk'], rng)[:5000]
        pos, axis = self.model.tool_axes(q)
        c = self.model.comfort(q)
        vi = np.floor((pos - self.rm.origin) / self.rm.voxel).astype(int)
        inside = np.all((vi >= 0) & (vi < np.array(self.rm.shape)), axis=1)
        bins = np.argmax(axis @ self.rm.dirs.T, axis=1)
        got = self.rm.comfort[vi[inside, 0], vi[inside, 1], vi[inside, 2], bins[inside]].astype(float)
        self.assertGreater(inside.sum(), 1000)
        self.assertTrue((got + 2e-3 >= c[inside]).all())
        self.assertTrue((got > 0).all())

    def test_out_of_reach_points_score_zero_and_near_ones_do_not(self):
        s = self.rm.score_at(np.array([[0.5, 0.0, 0.3], [0.0, 0.5, 0.3], [1.9, 0.0, 0.0], [0.0, 0.0, 1.9]]))
        self.assertGreater(s[0], 0.0); self.assertGreater(s[1], 0.0)
        self.assertEqual(s[2], 0.0); self.assertEqual(s[3], 0.0)

    def test_narrower_joint_limits_reach_fewer_cells(self):
        # the map follows the limits it is built with: an arm held to +-20 deg around the mid pose reaches far less
        mid = (self.model.lower + self.model.upper) / 2.0
        narrow = ur5_model(lower_deg=np.degrees(mid - 0.35), upper_deg=np.degrees(mid + 0.35))
        rn = build_map(narrow, seed=3, **KW)
        self.assertLess((rn.comfort > 0).sum() * 3, (self.rm.comfort > 0).sum())
        self.assertEqual(self.rm.meta['joint_upper'][5], float(self.model.upper[5]))

    def test_axis_query_is_never_above_an_any_direction_hit(self):
        pts = self.model.tool_axes(self.model.sample(300, np.random.default_rng(5)))[0]
        any_dir = self.rm.score_at(pts)
        down = self.rm.score_at(pts, axis=[0, 0, -1])
        self.assertTrue(((down > 0) <= (any_dir > 0)).all())

    def test_line_score_reachable_and_blocked(self):
        ok = self.rm.line_score([0.4, -0.2, 0.2], [0.4, 0.2, 0.2])
        self.assertTrue(ok.reachable and ok.first_blocked is None and ok.fraction_reachable == 1.0)
        self.assertEqual(len(ok.scores), len(ok.points))
        bad = self.rm.line_score([0.4, 0.0, 0.2], [2.5, 0.0, 0.2])
        self.assertFalse(bad.reachable)
        self.assertEqual(bad.min_score, 0.0)
        self.assertGreater(bad.first_blocked, 0)             # starts reachable, leaves the reach later
        self.assertLess(bad.fraction_reachable, 1.0)

    def test_line_score_includes_both_ends(self):
        s = self.rm.line_score([0.4, 0.0, 0.2], [0.5, 0.0, 0.2])
        self.assertEqual(tuple(round(c, 6) for c in s.points[0]), (0.4, 0.0, 0.2))
        self.assertEqual(tuple(round(c, 6) for c in s.points[-1]), (0.5, 0.0, 0.2))

    def test_a_zero_axis_is_refused(self):
        with self.assertRaises(ValueError):
            self.rm.score_at(np.array([[0.5, 0.0, 0.3]]), axis=[0, 0, 0])

    def test_step_must_be_positive_and_never_coarser_than_half_a_voxel(self):
        for bad in (0.0, -1.0, float('nan')):
            with self.assertRaises(ValueError):
                self.rm.line_score([0.4, 0, 0.3], [0.5, 0, 0.3], step=bad)
        # an empty cell in the middle of a line must be found even when a large step is asked
        m = ReachabilityMap(0.1, np.zeros(3), np.zeros((5, 1, 1, 1), np.float16), np.array([[1.0, 0, 0]]), {})
        m.comfort[[0, 1, 3, 4], 0, 0, 0] = 0.5
        a, b = [0.05, 0.05, 0.05], [0.45, 0.05, 0.05]
        for st in (None, 0.05, 0.5, 10.0):
            self.assertFalse(m.line_score(a, b, step=st).reachable, st)

    def test_map_knows_its_arm_model(self):
        self.assertIsNone(self.rm.matches(self.model))
        for change in ({'base_yaw': 0.0}, {'tool_offset': 0.2}, {'lower': self.model.lower + 0.1}):
            other = ur5_model()
            for k, v in change.items():
                setattr(other, k, v)
            self.assertIsNotNone(self.rm.matches(other), change)
        old = ReachabilityMap(self.rm.voxel, self.rm.origin, self.rm.comfort, self.rm.dirs, {})   # no meta: never trusted
        self.assertIsNotNone(old.matches(self.model))

    def test_a_joint_on_its_limit_still_counts_as_reached(self):
        # comfort exactly 0 (all joints on a limit) must stay above 0 in the map, 0 means never reached
        m = build_map(self.on_limit_model(), voxel=0.1, n_dirs=8, samples=20000, chunk=20000)
        self.assertGreater(float((m.comfort > 0).sum()), 0)
        self.assertGreater(float(m.comfort.max()), 0.0)

    def on_limit_model(self):
        model = ur5_model()
        model.comfort = lambda q: np.zeros(len(q))
        return model

    def test_save_and_load_roundtrip(self):
        with tempfile.TemporaryDirectory() as d:
            path = os.path.join(d, 'm.npz')
            self.rm.save(path)
            r2 = ReachabilityMap.load(path)
        self.assertTrue(np.array_equal(r2.comfort, self.rm.comfort))
        self.assertEqual(r2.voxel, self.rm.voxel)
        self.assertEqual(r2.meta['samples'], KW['samples'])

    def test_cloud_holds_the_reached_voxels(self):
        pts, idx = self.rm.cloud()
        self.assertEqual(len(pts), len(idx))
        self.assertEqual(len(pts), int((self.rm.reach_index() > 0).sum()))
        self.assertTrue((idx > 0).all() and (idx <= 1).all())
        hi, hidx = self.rm.cloud(min_index=0.3)
        self.assertLess(len(hi), len(pts))

    def test_same_seed_same_map(self):
        again = build_map(self.model, seed=3, **KW)
        self.assertTrue(np.array_equal(again.comfort, self.rm.comfort))

    def test_two_seeds_agree_on_the_reachable_volume(self):
        other = build_map(self.model, seed=4, **KW)
        a, b = self.rm.reach_index().ravel(), other.reach_index().ravel()
        self.assertGreater(np.corrcoef(a, b)[0, 1], 0.95)


if __name__ == '__main__':
    unittest.main()
