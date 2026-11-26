import os, sys, types, unittest
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src'))
from arm_reachability.service_client import NOT_USED, ServiceReach   # noqa: E402


def make():
    return types.SimpleNamespace(start=types.SimpleNamespace(), end=types.SimpleNamespace(), axis=types.SimpleNamespace())


class T(unittest.TestCase):
    def test_request_carries_frame_axis_tolerance_and_the_tool_offset(self):
        seen = {}
        def proxy(req):
            seen['req'] = req
            return types.SimpleNamespace(success=True, reachable=True, min_score=0.4, message='')
        r = ServiceReach(proxy, 'map', tol_deg=20.0, tool_offset=0.1, make_request=make)([1, 2, 0.8], [1.2, 2, 0.8])
        q = seen['req']
        self.assertEqual((r, q.frame_id, q.tolerance_deg), (0.4, 'map', 20.0))
        self.assertEqual((q.axis.x, q.axis.y, q.axis.z), (0.0, 0.0, -1.0))
        self.assertAlmostEqual(q.start.z, 0.9)            # the TCP stands 0.1 m above the touching point, the tool points down
        self.assertAlmostEqual(q.end.x, 1.2)

    def test_unreachable_failed_or_missing_service_is_none_and_said(self):
        self.assertIsNone(ServiceReach(lambda q: types.SimpleNamespace(success=True, reachable=False, min_score=0.0, message=''), 'map', make_request=make)([0, 0, 0], [1, 0, 0]))
        r = ServiceReach(lambda q: types.SimpleNamespace(success=False, reachable=False, min_score=0, message='no transform'), 'map', make_request=make)
        self.assertIsNone(r([0, 0, 0], [1, 0, 0])); self.assertEqual(r.last_error, 'no transform')
        def boom(q):
            raise RuntimeError('service call failed')
        r = ServiceReach(boom, 'map', make_request=make)
        self.assertIsNone(r([0, 0, 0], [1, 0, 0])); self.assertIn('service call failed', r.last_error)
        r = ServiceReach(None, 'map')
        self.assertIsNone(r([0, 0, 0], [1, 0, 0])); self.assertIn(NOT_USED, r.status)


if __name__ == '__main__':
    unittest.main()
