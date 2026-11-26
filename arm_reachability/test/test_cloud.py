import os
import sys
import unittest

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'src'))

from arm_reachability.cloud import colours, pack_cloud, unpack_cloud  # noqa: E402


class TestCloud(unittest.TestCase):
    def test_ramp_ends_and_order(self):
        c = colours(np.array([0.0, 0.5, 1.0, 7.0, -3.0]))
        self.assertEqual(c.dtype, np.uint8)
        self.assertTrue((c[0] == [68, 1, 84]).all() and (c[2] == [253, 231, 37]).all())
        self.assertTrue((c[3] == c[2]).all() and (c[4] == c[0]).all())      # clipped, not wrapped

    def test_pack_and_unpack(self):
        pts = np.array([[1.0, 2.0, 3.0], [-0.5, 0.25, 0.0]], np.float32)
        data, step = pack_cloud(pts, np.array([0.0, 1.0], np.float32))
        self.assertEqual(step, 20)
        self.assertEqual(len(data), 2 * step)
        rec = unpack_cloud(data)
        self.assertTrue(np.allclose(rec['x'], [1.0, -0.5]) and np.allclose(rec['z'], [3.0, 0.0]))
        self.assertEqual(int(rec['rgb'][0]), (68 << 16) | (1 << 8) | 84)
        self.assertTrue(np.allclose(rec['index'], [0.0, 1.0]))

    def test_empty_cloud(self):
        data, step = pack_cloud(np.zeros((0, 3), np.float32), np.zeros(0, np.float32))
        self.assertEqual(data, b'')


if __name__ == '__main__':
    unittest.main()
