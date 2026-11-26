import os, sys, unittest
import numpy as np
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src'))
from arm_reachability.push_hook import NOT_USED, PathReach           # noqa: E402
from arm_reachability.reachability_map import ReachabilityMap        # noqa: E402

DIRS = [[0, 0, -1], [0, 0, 1], [1, 0, 0]]


def band_map(z_lo=0.0, z_hi=0.1):
    """voxels of 0.1 m, x 0..0.5, y 0..0.1, z 0..0.3; tool-down (bin 0) reached in the voxels x 0..0.5, z in [z_lo, z_hi)"""
    c = np.zeros((5, 1, 3, 3), np.float16)
    for k in range(3):
        if z_lo <= k * 0.1 < z_hi - 1e-9:
            c[:, 0, k, 0] = 0.8
    return ReachabilityMap(0.1, np.zeros(3), c, np.array(DIRS, float), {})


class T(unittest.TestCase):
    def test_a_reachable_line_scores_its_minimum(self):
        m = band_map()
        m.comfort[2, 0, 0, 0] = 0.3
        r = PathReach(m)([0.05, 0.05, 0.05], [0.45, 0.05, 0.05])
        self.assertAlmostEqual(r, 0.3, places=2)

    def test_a_gap_or_a_point_outside_is_not_reachable(self):
        m = band_map(); m.comfort[2, 0, 0, 0] = 0.0
        self.assertIsNone(PathReach(m)([0.05, 0.05, 0.05], [0.45, 0.05, 0.05]))
        self.assertIsNone(PathReach(band_map())([0.05, 0.05, 0.05], [0.95, 0.05, 0.05]))

    def test_the_tool_axis_matters(self):
        self.assertIsNone(PathReach(band_map(), axis=(0, 0, 1))([0.05, 0.05, 0.05], [0.45, 0.05, 0.05]))
        self.assertIsNotNone(PathReach(band_map(), axis=(0, 0, -1))([0.05, 0.05, 0.05], [0.45, 0.05, 0.05]))

    def test_the_tool_offset_moves_the_scored_point_back_along_the_axis(self):
        # fingertips at z 0.05 with the TCP 0.1 m higher (the tool points down): the TCP at 0.15 is outside the reached band
        self.assertIsNone(PathReach(band_map(), tool_offset=0.1)([0.05, 0.05, 0.05], [0.45, 0.05, 0.05]))
        self.assertIsNotNone(PathReach(band_map(0.1, 0.2), tool_offset=0.1)([0.05, 0.05, 0.05], [0.45, 0.05, 0.05]))

    def test_the_planning_frame_is_moved_to_the_map_frame_each_call(self):
        T_ = np.eye(4); T_[:3, 3] = [0.0, 0.0, 0.1]                      # the map frame sits 0.1 m lower: points rise by 0.1
        calls = []
        def provider():
            calls.append(1); return T_
        r = PathReach(band_map(0.1, 0.2), provider)
        self.assertIsNotNone(r([0.05, 0.05, 0.05], [0.45, 0.05, 0.05]))
        self.assertIsNotNone(r([0.05, 0.05, 0.05], [0.45, 0.05, 0.05]))
        self.assertEqual(len(calls), 2)
        rot = np.eye(4); rot[:3, :3] = [[1, 0, 0], [0, -1, 0], [0, 0, -1]]; rot[:3, 3] = [0, 0, 0.1]   # planning z down = map z up
        self.assertIsNotNone(PathReach(band_map(), lambda: rot, axis=(0, 0, 1))([0.05, -0.05, 0.05], [0.45, -0.05, 0.05]))

    def test_no_map_or_no_transform_is_not_scored_and_says_so(self):
        r = PathReach(None)
        self.assertIsNone(r([0, 0, 0], [1, 0, 0])); self.assertFalse(r.usable); self.assertIn(NOT_USED, r.status)
        r = PathReach(band_map(), lambda: None)
        self.assertIsNone(r([0.05, 0.05, 0.05], [0.45, 0.05, 0.05])); self.assertIn('no transform', r.last_error)
        def boom():
            raise RuntimeError('tf lookup failed')
        r = PathReach(band_map(), boom)
        self.assertIsNone(r([0.05, 0.05, 0.05], [0.45, 0.05, 0.05])); self.assertIn('tf lookup failed', r.last_error)

    def test_the_error_of_a_failed_call_is_gone_after_the_next_good_one(self):
        state = {'bad': True}
        def provider():
            if state['bad']:
                raise RuntimeError('tf lookup failed')
            return np.eye(4)
        r = PathReach(band_map(), provider)
        self.assertIsNone(r([0.05, 0.05, 0.05], [0.45, 0.05, 0.05])); self.assertTrue(r.last_error)
        state['bad'] = False
        self.assertIsNotNone(r([0.05, 0.05, 0.05], [0.45, 0.05, 0.05])); self.assertEqual(r.last_error, '')

    def test_zero_axis_refused(self):
        with self.assertRaises(ValueError):
            PathReach(band_map(), axis=(0, 0, 0))


if __name__ == '__main__':
    unittest.main()
