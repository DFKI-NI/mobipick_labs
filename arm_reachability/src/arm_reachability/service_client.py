"""The same callable as push_hook.PathReach, answered by the running arm_reachability node (its ~line_score service):
the node holds the map and moves the path from the planning frame to the arm base with tf."""
import logging
from typing import Optional, Sequence

import numpy as np

LOG = logging.getLogger(__name__)
NOT_USED = 'reachability not used in the ranking'


class ServiceReach:
    def __init__(self, proxy, frame_id: str, axis: Sequence[float] = (0.0, 0.0, -1.0), tol_deg: float = 25.0,
                 tool_offset: float = 0.0, make_request=None):
        """proxy: the ROS service proxy (or None when the service is not there); frame_id: frame of the paths given."""
        a = np.asarray(axis, float)
        if np.linalg.norm(a) < 1e-9:
            raise ValueError('axis must not be zero')
        self.proxy, self.frame_id, self.axis = proxy, frame_id, a / np.linalg.norm(a)
        self.tol_deg, self.tool_offset, self.make_request = float(tol_deg), float(tool_offset), make_request
        self.status = 'reachability scored' if proxy is not None else NOT_USED + ' (no service)'
        self.last_error = ''

    def __call__(self, approach, end) -> Optional[float]:
        if self.proxy is None:
            return None
        try:
            if self.make_request is None:
                from arm_reachability.srv import LineReachabilityRequest as make_request
            else:
                make_request = self.make_request
            p0, p1 = (np.asarray(p, float) - self.axis * self.tool_offset for p in (approach, end))
            req = make_request()
            req.frame_id = self.frame_id
            req.start.x, req.start.y, req.start.z = (float(v) for v in p0)
            req.end.x, req.end.y, req.end.z = (float(v) for v in p1)
            req.axis.x, req.axis.y, req.axis.z = (float(v) for v in self.axis)
            req.tolerance_deg, req.step, req.min_score = self.tol_deg, 0.0, 0.0
            resp = self.proxy(req)
        except Exception as e:
            self.last_error = str(e)
            LOG.warning('reachability service failed: %s', e)
            return None
        if not resp.success:
            self.last_error = resp.message
            LOG.warning('reachability service says: %s', resp.message)
            return None
        self.last_error = ''
        return float(resp.min_score) if resp.reachable else None
