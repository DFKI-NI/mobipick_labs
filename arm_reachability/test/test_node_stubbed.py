"""The ROS node, run against stub ROS modules: the cloud it publishes and the answers of its line_score service."""
import os
import sys
import types
import unittest

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'src'))


class Msg:
    def __init__(self, *a, **kw):
        self.__dict__.update(kw)
        self.header = types.SimpleNamespace(frame_id='', stamp=None)


def install_stubs(params):
    published = []

    class Pub:
        def __init__(self, name, *a, **k): self.name = name
        def publish(self, m): published.append((self.name, m))

    rospy = types.ModuleType('rospy')
    rospy.get_param = lambda name, default=None: params.get(name, default)
    rospy.Publisher = Pub
    rospy.Service = lambda *a, **k: None
    rospy.Timer = lambda *a, **k: None
    rospy.Duration = lambda s: s
    class Time:
        def __init__(self, *a): pass
        @staticmethod
        def now(): return 0
    rospy.Time = Time
    rospy.loginfo = rospy.logwarn = lambda *a, **k: None
    sys.modules['rospy'] = rospy
    for name in ('tf2_geometry_msgs',):
        sys.modules[name] = types.ModuleType(name)
    tf2 = types.ModuleType('tf2_ros')
    tf2.Buffer = lambda: types.SimpleNamespace(lookup_transform=lambda *a, **k: (_ for _ in ()).throw(RuntimeError('no tf')))
    tf2.TransformListener = lambda b: None
    sys.modules['tf2_ros'] = tf2
    gm = types.ModuleType('geometry_msgs.msg')
    gm.PointStamped = gm.Vector3Stamped = Msg
    gm.Point = lambda x=0, y=0, z=0: types.SimpleNamespace(x=x, y=y, z=z)
    sys.modules['geometry_msgs'] = types.ModuleType('geometry_msgs'); sys.modules['geometry_msgs.msg'] = gm
    sm = types.ModuleType('sensor_msgs.msg')
    sm.PointCloud2 = Msg
    class PointField:
        FLOAT32, UINT32 = 7, 6
        def __init__(self, **k): self.__dict__.update(k)
    sm.PointField = PointField
    sys.modules['sensor_msgs'] = types.ModuleType('sensor_msgs'); sys.modules['sensor_msgs.msg'] = sm
    st = types.ModuleType('std_msgs.msg'); st.ColorRGBA = lambda *a: a
    sys.modules['std_msgs'] = types.ModuleType('std_msgs'); sys.modules['std_msgs.msg'] = st
    vm = types.ModuleType('visualization_msgs.msg')
    class Marker(Msg):
        LINE_STRIP, ADD = 4, 0
        def __init__(self):
            super().__init__()
            self.scale = types.SimpleNamespace(x=0)
            self.pose = types.SimpleNamespace(orientation=types.SimpleNamespace(w=0))
    vm.Marker = Marker
    sys.modules['visualization_msgs'] = types.ModuleType('visualization_msgs'); sys.modules['visualization_msgs.msg'] = vm
    srv = types.ModuleType('arm_reachability.srv')
    srv.LineReachability = object
    srv.LineReachabilityResponse = lambda **kw: types.SimpleNamespace(**kw)
    sys.modules['arm_reachability.srv'] = srv
    rospkg = types.ModuleType('rospkg')
    rospkg.RosPack = lambda: types.SimpleNamespace(get_path=lambda n: os.path.join(HERE, '..'))
    sys.modules['rospkg'] = rospkg
    return published


class TestNode(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        import tempfile
        cls.tmp = tempfile.mkdtemp()
        cls.published = install_stubs({'~samples': 400000, '~map_file': os.path.join(cls.tmp, 'm.npz'),
                                       '~limits_from_urdf': False, '~allow_dh_fallback': True})
        import importlib.util
        spec = importlib.util.spec_from_file_location('node', os.path.join(HERE, '..', 'nodes', 'arm_reachability_node.py'))
        cls.mod = importlib.util.module_from_spec(spec); spec.loader.exec_module(cls.mod)
        cls.node = cls.mod.Node()

    def req(self, **kw):
        base = dict(frame_id='', start=types.SimpleNamespace(x=0.4, y=-0.2, z=0.2), end=types.SimpleNamespace(x=0.4, y=0.2, z=0.2),
                    axis=types.SimpleNamespace(x=0.0, y=0.0, z=0.0), tolerance_deg=0.0, step=0.0, min_score=0.0)
        base.update(kw)
        return types.SimpleNamespace(**base)

    def test_cloud_is_published_with_the_reached_voxels(self):
        name, msg = [p for p in self.published if p[0] == '~cloud'][0]      # the one of this class's node
        self.assertEqual(msg.header.frame_id, 'ur5_base_link')
        self.assertEqual(msg.width, int((self.node.map.reach_index() > 0).sum()))
        self.assertEqual(len(msg.data), msg.width * msg.point_step)
        self.assertEqual([f.name for f in msg.fields], ['x', 'y', 'z', 'rgb', 'index'])
        self.assertTrue(os.path.isfile(os.path.join(self.tmp, 'm.npz')))         # the map was cached

    def test_a_reachable_line_is_answered_with_scores(self):
        r = self.node.on_line_score(self.req())
        self.assertTrue(r.success and r.reachable)
        self.assertEqual(r.first_blocked, -1)
        self.assertEqual(len(r.scores), len(r.points))
        self.assertTrue(any(p[0] == '~query_line' for p in self.published))

    def test_a_line_out_of_reach_names_the_first_blocked_point(self):
        r = self.node.on_line_score(self.req(end=types.SimpleNamespace(x=2.5, y=0.0, z=0.2),
                                             start=types.SimpleNamespace(x=0.4, y=0.0, z=0.2)))
        self.assertTrue(r.success and not r.reachable)
        self.assertGreater(r.first_blocked, 0)
        self.assertIn('unreachable from point', r.message)

    def test_a_missing_transform_is_reported_not_guessed(self):
        r = self.node.on_line_score(self.req(frame_id='odom'))
        self.assertFalse(r.success)
        self.assertIn('line_score failed', r.message)

    def test_the_cache_is_used_the_second_time(self):
        m1 = self.node.map
        m2 = self.mod.Node().map
        self.assertTrue(np.array_equal(m1.comfort, m2.comfort))

    def logged(self, call):
        rospy, out = sys.modules['rospy'], []
        real = rospy.loginfo
        rospy.loginfo = lambda text, *x: out.append(text % x if x else text)
        try:
            return call(), out
        finally:
            rospy.loginfo = real

    @staticmethod
    def fields(line):
        return dict({'number': line.split('query ')[1].split(':')[0]}, **dict(part.split('=', 1) for part in line.split(': ', 1)[1].split(' ')))

    def test_every_answered_question_is_one_numbered_line(self):
        axis = types.SimpleNamespace(x=0.0, y=0.0, z=-1.0)
        first = self.node.answered
        r, out = self.logged(lambda: [self.node.on_line_score(self.req(axis=axis)) for _ in range(3)])
        lines = [t for t in out if 'query ' in t]
        self.assertEqual([self.fields(t)['number'] for t in lines], [str(first + k) for k in (1, 2, 3)])
        f = self.fields(lines[0])
        self.assertEqual([float(v) for v in f['start'].split(',')], [0.4, -0.2, 0.2])
        self.assertEqual([float(v) for v in f['end'].split(',')], [0.4, 0.2, 0.2])
        self.assertEqual([float(v) for v in f['axis'].split(',')], [0.0, 0.0, -1.0])
        self.assertEqual((float(f['tol_deg']), f['reachable']), (25.0, str(r[0].reachable).lower()))
        self.assertAlmostEqual(float(f['min_score']), r[0].min_score, places=8)

    def test_a_failed_question_has_no_line_and_an_unreachable_one_has(self):
        first = self.node.answered
        _, out = self.logged(lambda: self.node.on_line_score(self.req(frame_id='odom')))
        self.assertEqual(([t for t in out if 'query ' in t], self.node.answered), ([], first))
        far = self.req(start=types.SimpleNamespace(x=0.4, y=0.0, z=0.2), end=types.SimpleNamespace(x=2.5, y=0.0, z=0.2), tolerance_deg=10.0)
        _, out = self.logged(lambda: self.node.on_line_score(far))
        f = self.fields([t for t in out if 'query ' in t][0])
        self.assertEqual((f['reachable'], float(f['tol_deg']), f['axis']), ('false', 10.0, 'any'))
        self.assertEqual(self.node.answered, first + 1)

    def test_load_only_never_builds(self):
        rospy, old = sys.modules['rospy'], sys.modules['rospy'].get_param
        built = []
        real = self.mod.build_map
        self.mod.build_map = lambda *a, **k: built.append(1) or real(*a, **k)
        base = {'~samples': 400000, '~limits_from_urdf': False, '~allow_dh_fallback': True, '~load_only': True}
        there = os.path.join(self.tmp, 'm.npz')
        torn = os.path.join(self.tmp, 'torn.npz')
        with open(torn, 'wb') as f:
            f.write(b'not a map')
        try:
            for value in (True, 'true'):   # a launch file gives text
                for path in (os.path.join(self.tmp, 'absent.npz'), torn):
                    p = dict(base, **{'~map_file': path, '~load_only': value})
                    rospy.get_param = lambda name, default=None: p.get(name, default)
                    with self.assertRaises(self.mod.MapNotLoaded) as c:
                        self.mod.Node()
                    self.assertIn(path, str(c.exception))
                    self.assertIn('load_only', str(c.exception))
            p = dict(base, **{'~map_file': there, '~samples': 12345})   # the grid or samples do not fit
            rospy.get_param = lambda name, default=None: p.get(name, default)
            with self.assertRaises(self.mod.MapNotLoaded):
                self.mod.Node()
            self.assertEqual(built, [])
            p = dict(base, **{'~map_file': there})
            rospy.get_param = lambda name, default=None: p.get(name, default)
            self.assertTrue(np.array_equal(self.mod.Node().map.comfort, self.node.map.comfort))   # a fitting one is loaded
            self.assertEqual(built, [])
            p = dict(base, **{'~map_file': os.path.join(self.tmp, 'new.npz'), '~load_only': 'false', '~samples': 20000})
            rospy.get_param = lambda name, default=None: p.get(name, default)
            self.mod.Node()
            self.assertEqual(built, [1])   # without load_only it builds, as before
        finally:
            rospy.get_param, self.mod.build_map = old, real

    # ---- request frame, axis, fallback and cached maps -------------------------------------------------------------
    def test_a_request_in_another_frame_is_transformed_and_the_axis_kept(self):
        node = self.node
        seen = {}
        node.map.line_score, orig = (lambda s, e, a, step, tol, mn: (seen.update(s=s, e=e, a=a, tol=tol) or orig(s, e, a, step, tol, mn))), node.map.line_score

        class Out:
            pass

        def transform(obj, frame):
            o = Out()
            if hasattr(obj, 'point'):          # shift by +0.1 m in x
                o.point = types.SimpleNamespace(x=obj.point.x + 0.1, y=obj.point.y, z=obj.point.z)
            else:                              # rotate vectors 90 degrees about z: (x, y) -> (-y, x)
                o.vector = types.SimpleNamespace(x=-obj.vector.y, y=obj.vector.x, z=obj.vector.z)
            return o
        old_tf, node.tf = node.tf, types.SimpleNamespace(lookup_transform=lambda *a, **k: None, transform=transform)
        try:
            self.mod.PointStamped = lambda: types.SimpleNamespace(header=types.SimpleNamespace(frame_id=''), point=types.SimpleNamespace(x=0, y=0, z=0))
            self.mod.Vector3Stamped = lambda: types.SimpleNamespace(header=types.SimpleNamespace(frame_id=''), vector=types.SimpleNamespace(x=0, y=0, z=0))
            r = node.on_line_score(self.req(frame_id='odom', axis=types.SimpleNamespace(x=1.0, y=0.0, z=0.0), tolerance_deg=20.0))
        finally:
            node.tf, node.map.line_score = old_tf, orig
        self.assertTrue(r.success, r.message)
        np.testing.assert_allclose(seen['s'], [0.5, -0.2, 0.2]); np.testing.assert_allclose(seen['e'], [0.5, 0.2, 0.2])
        np.testing.assert_allclose(seen['a'], [0.0, 1.0, 0.0], atol=1e-12)       # the axis went through the frame change
        self.assertEqual(seen['tol'], 20.0)

    def test_an_axis_in_the_map_frame_is_kept_and_a_zero_axis_means_any(self):
        seen = {}
        orig = self.node.map.line_score
        self.node.map.line_score = lambda s, e, a, step, tol, mn: (seen.update(a=a, tol=tol) or orig(s, e, a, step, tol, mn))
        try:
            self.node.on_line_score(self.req(axis=types.SimpleNamespace(x=0.0, y=0.0, z=-1.0)))
            np.testing.assert_allclose(seen['a'], [0, 0, -1]); self.assertEqual(seen['tol'], 25.0)       # default tolerance
            self.node.on_line_score(self.req())
            self.assertIsNone(seen['a'])
        finally:
            self.node.map.line_score = orig

    def test_the_dh_fallback_is_refused_by_default_and_the_text_false_is_false(self):
        rospy = sys.modules['rospy']
        old = rospy.get_param
        base = {'~samples': 1000, '~map_file': os.path.join(self.tmp, 'x.npz'), '~limits_from_urdf': False}
        try:
            for extra in ({}, {'~allow_dh_fallback': False}, {'~allow_dh_fallback': 'false'}):
                p = dict(base, **extra)
                rospy.get_param = lambda name, default=None: p.get(name, default)
                with self.assertRaises(Exception) as cm:
                    self.mod.Node()
                self.assertIn('ChainUnavailable', type(cm.exception).__name__, extra)
            self.assertTrue(self.mod._as_bool('true')); self.assertFalse(self.mod._as_bool('false')); self.assertFalse(self.mod._as_bool(None))
        finally:
            rospy.get_param = old

    def test_a_cached_map_of_another_arm_or_grid_is_not_used(self):
        from arm_reachability.fk import ur5_model
        from arm_reachability.reachability_map import build_map
        rospy = sys.modules['rospy']
        old = rospy.get_param
        other = ur5_model(); other.tool_offset = 0.5
        path = os.path.join(self.tmp, 'other.npz')
        build_map(other, voxel=0.1, n_dirs=8, samples=20000, chunk=20000).save(path)          # another arm and another grid
        p = {'~samples': 20000, '~map_file': path, '~limits_from_urdf': False, '~allow_dh_fallback': True}
        try:
            rospy.get_param = lambda name, default=None: p.get(name, default)
            node = self.mod.Node()
        finally:
            rospy.get_param = old
        self.assertIsNone(node.map.matches(node.model))
        self.assertIsNone(node.map.matches_grid(node.cfg['voxel'], node.cfg['lo'], node.cfg['hi'], node.cfg['n_dirs'], 20000))


    def bare_node(self, **cfg_changes):
        node = object.__new__(self.mod.Node)
        node.cfg = dict(self.node.cfg, voxel=0.25, samples=3000, **cfg_changes)
        node.model = self.node.model
        return node

    def with_params(self, params, fn):
        rospy = sys.modules['rospy']
        old = rospy.get_param
        rospy.get_param = lambda name, default=None: params.get(name, default)
        try:
            return fn()
        finally:
            rospy.get_param = old

    def test_a_stored_map_of_the_same_arm_but_another_box_is_rebuilt(self):
        from arm_reachability.reachability_map import build_map
        path = os.path.join(self.tmp, 'otherbox.npz')
        cfg = self.node.cfg
        build_map(self.node.model, voxel=cfg['voxel'], lo=[-0.5, -0.5, 0.0], hi=[0.5, 0.5, 1.0], n_dirs=cfg['n_dirs'],
                  samples=20000, chunk=20000).save(path)                          # same arm, same voxel, another box
        self.assertIsNone(self.mod.ReachabilityMap.load(path).matches(self.node.model))
        node = self.bare_node()
        m = self.with_params({'~samples': 20000, '~map_file': path, '~cache_dir': self.tmp}, node.load_or_build)
        self.assertEqual(list(m.meta['hi']), list(cfg['hi']))                      # the node's box, not the stored one
        self.assertEqual(list(m.meta['lo']), list(cfg['lo']))

    def test_the_default_cache_file_depends_on_the_arm_and_the_box(self):
        import tempfile
        d = tempfile.mkdtemp(dir=self.tmp)
        def files():
            return set(os.listdir(d))
        base = self.bare_node()
        self.with_params({'~cache_dir': d}, base.load_or_build)
        bigger = self.bare_node(hi=[v + 0.5 for v in self.node.cfg['hi']])
        self.with_params({'~cache_dir': d}, bigger.load_or_build)
        self.assertEqual(len(files()), 2)                                          # another box is another cache file
        other_arm = self.bare_node()
        import copy
        other_arm.model = copy.copy(self.node.model)
        other_arm.model.tool_offset = self.node.model.tool_offset + 0.07
        self.with_params({'~cache_dir': d}, other_arm.load_or_build)
        self.assertEqual(len(files()), 3)                                          # another arm too

    def test_the_log_says_which_kinematics_run(self):
        rospy = sys.modules['rospy']
        old_log = rospy.loginfo
        lines = []
        rospy.loginfo = lambda fmt, *a, **k: lines.append(fmt % a)
        # a robot description without the chain: the nominal values run, and the log must not claim the description
        p = {'~samples': 3000, '~map_file': os.path.join(self.tmp, 'logmap.npz'), '~limits_from_urdf': True,
             '~allow_dh_fallback': True, '/robot_description': '<robot name="x"/>', '~config': self.cfg_with_coarse_voxel()}
        try:
            self.with_params(p, self.mod.Node)
        finally:
            rospy.loginfo = old_log
        text = ' '.join(lines)
        self.assertIn('nominal DH', text); self.assertNotIn('robot description chain', text)

    def cfg_with_coarse_voxel(self):
        import yaml
        path = os.path.join(self.tmp, 'coarse.yaml')
        with open(path, 'w') as f:
            yaml.safe_dump(dict(self.node.cfg, voxel=0.25), f)
        return path

    def test_the_tool_tip_of_the_map_is_the_gripper_tcp(self):
        import yaml
        with open(os.path.join(HERE, '..', 'config', 'ur5_mobipick.yaml')) as f:
            self.assertEqual(yaml.safe_load(f)['tip_frame'], 'gripper_tcp')

if __name__ == '__main__':
    unittest.main()
