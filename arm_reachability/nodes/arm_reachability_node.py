#!/usr/bin/env python3
"""Builds (or loads) the reachability map of the arm and publishes it to RViz as a PointCloud2.

Purely mathematical: the map comes from sampled joint configurations and forward kinematics inside the real joint limits
(read from the robot description when it is on the parameter server, else from the config), no simulator needed.

Topics / services (private names):
  ~cloud         sensor_msgs/PointCloud2, latched, colour = reachability index (fraction of approach directions reached)
  ~query_line    visualization_msgs/Marker, the last queried line coloured by its point scores
  ~line_score    arm_reachability/LineReachability, reachability of a Cartesian line for a given approach direction
Parameters: ~config (YAML, default: the package's ur5_mobipick.yaml), ~map_file (cache, default under ~/.ros), ~rebuild,
~load_only (true: the cached map must be there and fit the arm, else the node ends with an error: it never builds), ~tf_prefix, ~robot_description_param (default /robot_description), ~allow_dh_fallback (default false), ~cache_dir (default $ARM_REACHABILITY_CACHE_DIR or ~/.ros, where maps are cached), ~min_index (drop voxels below it from the cloud), ~samples, ~limits_from_urdf (default true), ~publish_period.
"""
import hashlib
import os
import threading

import numpy as np
import rospy
import tf2_geometry_msgs  # noqa: F401  (registers the geometry types with tf2)
import tf2_ros
import yaml
from geometry_msgs.msg import PointStamped, Vector3Stamped
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import ColorRGBA
from visualization_msgs.msg import Marker

from arm_reachability.cloud import FIELDS, colours, pack_cloud
from arm_reachability.config import model_from_config
from arm_reachability.reachability_map import ReachabilityMap, build_map
from arm_reachability.srv import LineReachability, LineReachabilityResponse


def _as_bool(value) -> bool:
    """a parameter given as the text 'false' is false (bool('false') is true)"""
    return value is True or str(value).strip().lower() in ('true', '1', 'yes', 'on')


class MapNotLoaded(RuntimeError):
    '''no usable cached map, and building one is forbidden'''


class Node:
    def __init__(self):
        import rospkg
        cfg_path = rospy.get_param('~config', os.path.join(rospkg.RosPack().get_path('arm_reachability'), 'config',
                                                           'ur5_mobipick.yaml'))
        with open(cfg_path) as f:
            self.cfg = yaml.safe_load(f)
        prefix = rospy.get_param('~tf_prefix', '')
        self.frame = rospy.get_param('~frame_id', prefix + self.cfg['base_frame'])
        desc = rospy.get_param('~robot_description_param', '/robot_description')
        urdf = rospy.get_param(desc, None) if rospy.get_param('~limits_from_urdf', True) else None
        # the nominal DH values are a few mm off the real arm: only with ~allow_dh_fallback, else the node refuses to start
        self.model = model_from_config(self.cfg, urdf, prefix, allow_dh=_as_bool(rospy.get_param('~allow_dh_fallback', False)))
        rospy.loginfo('arm_reachability: kinematics from %s', 'the robot description chain on ' + desc
                      if type(self.model).__name__ == 'ChainArmModel' else 'the nominal DH values of the config file')
        self.answered, self.lock = 0, threading.Lock()   # how many lines were scored, numbered in the log
        self.map = self.load_or_build()
        self.min_index = float(rospy.get_param('~min_index', 0.0))
        self.tf = tf2_ros.Buffer()
        tf2_ros.TransformListener(self.tf)
        self.pub = rospy.Publisher('~cloud', PointCloud2, queue_size=1, latch=True)
        self.line_pub = rospy.Publisher('~query_line', Marker, queue_size=1, latch=True)
        rospy.Service('~line_score', LineReachability, self.on_line_score)
        self.publish()
        period = float(rospy.get_param('~publish_period', 10.0))
        if period > 0:
            rospy.Timer(rospy.Duration(period), lambda _e: self.publish())     # late RViz subscribers get it again
        rospy.loginfo('arm_reachability: %d voxels in %s (voxel %.2f m, %d approach directions)',
                      int((self.map.reach_index() > 0).sum()), self.frame, self.map.voxel, len(self.map.dirs))

    def load_or_build(self) -> ReachabilityMap:
        cfg = self.cfg
        samples = int(rospy.get_param('~samples', cfg['samples']))
        key = hashlib.sha1(repr((self.model.signature(), cfg['voxel'], cfg['lo'], cfg['hi'], cfg['n_dirs'], samples,
                                 cfg['seed'])).encode()).hexdigest()[:12]
        cache_dir = os.path.expanduser(rospy.get_param('~cache_dir', os.environ.get('ARM_REACHABILITY_CACHE_DIR', '~/.ros')))
        path = rospy.get_param('~map_file', os.path.join(cache_dir, 'arm_reachability_%s.npz' % key))
        if os.path.isfile(path) and not rospy.get_param('~rebuild', False):
            try:
                m = ReachabilityMap.load(path)
                why = m.matches(self.model) or m.matches_grid(cfg['voxel'], cfg['lo'], cfg['hi'], cfg['n_dirs'], samples)
                if why is None:
                    return m
                rospy.logwarn('arm_reachability: map %s does not fit (%s), rebuilding', path, why)
            except Exception as e:      # a damaged cache is rebuilt
                rospy.logwarn('arm_reachability: cache %s unreadable (%s), rebuilding', path, e)
        if _as_bool(rospy.get_param('~load_only', False)):
            raise MapNotLoaded('the map %s is absent, damaged or not for this arm, and load_only is set: it is not built. Build it first' % path)
        rospy.loginfo('arm_reachability: building the map from %d joint samples (about %d s)', samples, samples // 400000)
        m = build_map(self.model, cfg['voxel'], cfg['lo'], cfg['hi'], cfg['n_dirs'], samples, seed=cfg['seed'])
        try:
            os.makedirs(os.path.dirname(path), exist_ok=True)
            tmp = path + '.tmp.npz'
            m.save(tmp)
            os.replace(tmp, path)
        except OSError as e:
            rospy.logwarn('arm_reachability: could not cache the map at %s: %s', path, e)
        return m

    def publish(self):
        pts, idx = self.map.cloud(self.min_index)
        data, step = pack_cloud(pts.astype(np.float32), idx.astype(np.float32))
        msg = PointCloud2()
        msg.header.stamp = rospy.Time.now()
        msg.header.frame_id = self.frame
        msg.height, msg.width = 1, len(pts)
        msg.fields = [PointField(name=n, offset=o, datatype=PointField.FLOAT32 if n != 'rgb' else PointField.UINT32, count=1)
                      for n, o in FIELDS]
        msg.is_bigendian, msg.point_step, msg.row_step = False, step, step * len(pts)
        msg.is_dense, msg.data = True, data
        self.pub.publish(msg)

    def to_base(self, req):
        """(start, end, axis) in the map frame; the request frame is transformed with tf when it differs."""
        s, e = np.array([req.start.x, req.start.y, req.start.z]), np.array([req.end.x, req.end.y, req.end.z])
        a = np.array([req.axis.x, req.axis.y, req.axis.z])
        if not req.frame_id or req.frame_id == self.frame:
            return s, e, (a if np.linalg.norm(a) > 1e-9 else None)
        tr = self.tf.lookup_transform(self.frame, req.frame_id, rospy.Time(0), rospy.Duration(1.0))

        def pt(v):
            p = PointStamped(); p.header.frame_id = req.frame_id; p.point.x, p.point.y, p.point.z = v
            q = self.tf.transform(p, self.frame).point
            return np.array([q.x, q.y, q.z])
        s2, e2 = pt(s), pt(e)
        a2 = None
        if np.linalg.norm(a) > 1e-9:
            v = Vector3Stamped(); v.header.frame_id = req.frame_id; v.vector.x, v.vector.y, v.vector.z = a
            w = self.tf.transform(v, self.frame).vector
            a2 = np.array([w.x, w.y, w.z])
        return s2, e2, a2

    def on_line_score(self, req):
        resp = LineReachabilityResponse(success=False, first_blocked=-1)
        try:
            s, e, a = self.to_base(req)
            if req.step < 0:
                raise ValueError('step must be >= 0 (0 = default)')
            ls = self.map.line_score(s, e, a, req.step if req.step > 0 else None,
                                     req.tolerance_deg if req.tolerance_deg > 0 else 25.0, req.min_score)
        except Exception as ex:     # a missing transform or a zero axis: say it, never guess
            resp.message = 'line_score failed: %s' % ex
            return resp
        resp.success, resp.reachable = True, ls.reachable
        resp.min_score, resp.mean_score, resp.fraction_reachable = ls.min_score, ls.mean_score, ls.fraction_reachable
        resp.first_blocked = -1 if ls.first_blocked is None else ls.first_blocked
        resp.scores = ls.scores
        from geometry_msgs.msg import Point
        resp.points = [Point(*p) for p in ls.points]
        with self.lock:
            self.answered += 1
            number = self.answered
        rospy.loginfo('arm_reachability query %s', self.transcript(number, s, e, a, req, resp))
        resp.message = 'reachable' if ls.reachable else 'unreachable from point %d of %d' % (resp.first_blocked, len(ls.points))
        self.show_line(ls)
        return resp

    @staticmethod
    def transcript(number, start, end, axis, req, resp):
        '''one line per answered question: what was asked, in the arm's base frame, and what was answered'''
        def xyz(p):
            return ','.join('%.9f' % float(v) for v in p)
        tolerance = req.tolerance_deg if req.tolerance_deg > 0 else 25.0
        return '%d: start=%s end=%s axis=%s tol_deg=%.3f min_score=%.9f reachable=%s' % (
            number, xyz(start), xyz(end), 'any' if axis is None else xyz(axis), tolerance, resp.min_score, 'true' if resp.reachable else 'false')

    def show_line(self, ls):
        from geometry_msgs.msg import Point
        m = Marker()
        m.header.frame_id, m.header.stamp = self.frame, rospy.Time.now()
        m.ns, m.id, m.type, m.action = 'reachability_query', 0, Marker.LINE_STRIP, Marker.ADD
        m.scale.x, m.pose.orientation.w = 0.01, 1.0
        m.points = [Point(*p) for p in ls.points]
        m.colors = [ColorRGBA(r / 255.0, g / 255.0, b / 255.0, 1.0) for r, g, b in colours(np.array(ls.scores))]
        self.line_pub.publish(m)


if __name__ == '__main__':
    rospy.init_node('arm_reachability')
    try:
        Node()
    except MapNotLoaded as e:
        rospy.logfatal('arm_reachability: %s', e)
        raise SystemExit(1)
    rospy.spin()
