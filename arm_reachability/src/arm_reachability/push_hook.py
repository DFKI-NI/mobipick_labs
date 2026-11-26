"""A reachability callable for a planner that ranks straight tool paths (e.g. a push along a table): score of the line
`approach -> end` for the arm, the minimum along the line, 0..1; None when the arm cannot follow it.

The map scores the tool centre point (TCP) of the arm with an approach direction. A path given in the planner's frame
is moved to the map frame with `base_from_planning` (4x4, evaluated on every call so a moving base is followed); the tool
points along `axis` (planning frame, default straight down); `tool_offset` is the distance from the point that touches
(a fingertip) back along the tool axis to the scored TCP (0 when they coincide)."""
import logging
from typing import Callable, Optional, Sequence

import numpy as np

from .reachability_map import ReachabilityMap

LOG = logging.getLogger(__name__)
NOT_USED = 'reachability not used in the ranking'


class PathReach:
    def __init__(self, reach_map: Optional[ReachabilityMap], base_from_planning: Optional[Callable[[], Optional[np.ndarray]]] = None,
                 axis: Sequence[float] = (0.0, 0.0, -1.0), tol_deg: float = 25.0, tool_offset: float = 0.0):
        self.map, self.base_from_planning = reach_map, base_from_planning
        a = np.asarray(axis, float)
        if np.linalg.norm(a) < 1e-9:
            raise ValueError('axis must not be zero')
        self.axis, self.tol_deg, self.tool_offset = a / np.linalg.norm(a), float(tol_deg), float(tool_offset)
        self.status = 'reachability scored' if reach_map is not None else NOT_USED + ' (no map)'
        self.last_error = ''

    @property
    def usable(self) -> bool:
        return self.map is not None

    def __call__(self, approach, end) -> Optional[float]:
        if self.map is None:
            return None
        try:
            T = np.eye(4) if self.base_from_planning is None else self.base_from_planning()
            if T is None:
                raise RuntimeError('no transform from the planning frame to the arm base')
            T = np.asarray(T, float)
            R, t = T[:3, :3], T[:3, 3]
            axis = R @ self.axis
            pts = [R @ (np.asarray(p, float) - self.axis * self.tool_offset) + t for p in (approach, end)]
            ls = self.map.line_score(pts[0], pts[1], axis, tol_deg=self.tol_deg)
        except Exception as e:      # no transform, a bad point: not scored, and said, never guessed as reachable
            self.last_error = str(e)
            LOG.warning('path reachability failed: %s', e)
            return None
        self.last_error = ''
        return float(ls.min_score) if ls.reachable else None
