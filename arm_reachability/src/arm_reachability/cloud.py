"""PointCloud2 payload of a reachability map (numpy only; the node wraps it in a message)."""
import struct
from typing import Tuple

import numpy as np

# a perceptually even ramp (viridis, 9 stops) from a low to a high reachability index
_RAMP = np.array([[68, 1, 84], [71, 44, 122], [59, 81, 139], [44, 113, 142], [33, 144, 141],
                  [39, 173, 129], [92, 200, 99], [170, 220, 50], [253, 231, 37]], float)


def colours(values: np.ndarray, vmin: float = 0.0, vmax: float = 1.0) -> np.ndarray:
    """(N, 3) uint8 colours of values on the ramp."""
    t = np.clip((np.asarray(values, float) - vmin) / max(vmax - vmin, 1e-9), 0.0, 1.0) * (len(_RAMP) - 1)
    lo = np.floor(t).astype(int)
    hi = np.minimum(lo + 1, len(_RAMP) - 1)
    f = (t - lo)[:, None]
    return np.round(_RAMP[lo] * (1 - f) + _RAMP[hi] * f).astype(np.uint8)


def pack_cloud(points: np.ndarray, values: np.ndarray) -> Tuple[bytes, int]:
    """(data, point_step): x y z (float32), rgb (packed as RViz expects) and the value as `index` (float32) per point."""
    n = len(points)
    rgb = colours(values)
    packed = (rgb[:, 0].astype(np.uint32) << 16) | (rgb[:, 1].astype(np.uint32) << 8) | rgb[:, 2].astype(np.uint32)
    rec = np.zeros(n, dtype=[('x', '<f4'), ('y', '<f4'), ('z', '<f4'), ('rgb', '<u4'), ('index', '<f4')])
    rec['x'], rec['y'], rec['z'] = points[:, 0], points[:, 1], points[:, 2]
    rec['rgb'] = packed
    rec['index'] = values
    return rec.tobytes(), rec.dtype.itemsize


FIELDS = [('x', 0), ('y', 4), ('z', 8), ('rgb', 12), ('index', 16)]   # name, byte offset (all 4 bytes)


def unpack_cloud(data: bytes) -> np.ndarray:
    """Inverse of pack_cloud for tests: structured array."""
    dt = np.dtype([('x', '<f4'), ('y', '<f4'), ('z', '<f4'), ('rgb', '<u4'), ('index', '<f4')])
    return np.frombuffer(data, dtype=dt)
