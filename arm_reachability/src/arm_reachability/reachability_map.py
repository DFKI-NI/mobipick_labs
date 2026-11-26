"""Capability (reachability) map of an arm, in the manner of Zacharias et al. / Vahrenkamp et al. (arXiv 1710.01328).

The workspace is cut into voxels; at each voxel the tool's approach direction is binned on a sphere (Fibonacci points).
Joint configurations are sampled inside the real joint limits, run through the forward kinematics, and every sample marks
the (voxel, direction bin) it lands in. A cell keeps the best `comfort` of its samples (how far the joints stay from their
limits, 0..1), so the map says both whether the arm can be there with that approach direction and how comfortably.

The reachability index of a voxel is the fraction of direction bins that were reached (0..1, the paper's measure).
Everything is expressed in the arm's base link frame. Numpy only.
"""
import math
from dataclasses import dataclass, field
from typing import List, Optional, Sequence, Tuple

import numpy as np

from .fk import ArmModel


def fibonacci_sphere(n: int) -> np.ndarray:
    """n nearly evenly spread unit vectors, (n, 3)."""
    i = np.arange(n) + 0.5
    phi = np.arccos(1.0 - 2.0 * i / n)
    theta = math.pi * (1.0 + 5.0 ** 0.5) * i
    return np.stack([np.cos(theta) * np.sin(phi), np.sin(theta) * np.sin(phi), np.cos(phi)], axis=1)


@dataclass
class LineScore:
    """Result of ReachabilityMap.line_score."""
    reachable: bool               # every sampled point of the line is reachable with the asked approach direction
    min_score: float              # worst point (0 = unreachable somewhere)
    mean_score: float
    fraction_reachable: float     # share of the sampled points that are reachable
    first_blocked: Optional[int]  # index of the first unreachable point, None when all are reachable
    scores: List[float] = field(default_factory=list)   # per sampled point
    points: List[Tuple[float, float, float]] = field(default_factory=list)


class ReachabilityMap:
    def __init__(self, voxel: float, origin: Sequence[float], comfort: np.ndarray, dirs: np.ndarray,
                 meta: Optional[dict] = None):
        self.voxel = float(voxel)
        self.origin = np.asarray(origin, float)
        self.comfort = comfort                 # (nx, ny, nz, D) float16, 0 = never reached
        self.dirs = dirs                       # (D, 3)
        self.meta = meta or {}
        self.shape = comfort.shape[:3]

    # ---- queries -------------------------------------------------------------------------------------------------
    def voxel_of(self, points: np.ndarray) -> np.ndarray:
        """Integer voxel indices (N, 3) of points (N, 3); out-of-map points get -1 in every column."""
        pts = np.atleast_2d(np.asarray(points, float))
        idx = np.floor((pts - self.origin) / self.voxel).astype(int)
        bad = np.any((idx < 0) | (idx >= np.array(self.shape)), axis=1)
        idx[bad] = -1
        return idx

    def reach_index(self) -> np.ndarray:
        """(nx, ny, nz): fraction of direction bins reached in each voxel."""
        return (self.comfort > 0).mean(axis=3)

    def best_comfort(self) -> np.ndarray:
        return self.comfort.max(axis=3).astype(float)

    def score_at(self, points: np.ndarray, axis: Optional[Sequence[float]] = None, tol_deg: float = 25.0) -> np.ndarray:
        """Score per point, 0..1. Without `axis`: the reachability index of its voxel (any approach direction).
        With a tool approach `axis`: the best comfort among the direction bins within `tol_deg` of it (0 = the arm cannot
        be at that point with that approach direction)."""
        idx = self.voxel_of(points)
        out = np.zeros(len(idx))
        ok = idx[:, 0] >= 0
        if not ok.any():
            return out
        cells = self.comfort[idx[ok, 0], idx[ok, 1], idx[ok, 2]]          # (M, D)
        if axis is None:
            out[ok] = (cells > 0).mean(axis=1)
        else:
            a = np.asarray(axis, float)
            n = np.linalg.norm(a)
            if n < 1e-9:
                raise ValueError('axis must not be zero')
            near = (self.dirs @ (a / n)) >= math.cos(math.radians(tol_deg))
            if not near.any():
                near[int(np.argmax(self.dirs @ (a / n)))] = True
            out[ok] = cells[:, near].max(axis=1)
        return out

    def line_score(self, p0: Sequence[float], p1: Sequence[float], axis: Optional[Sequence[float]] = None,
                   step: Optional[float] = None, tol_deg: float = 25.0, min_score: float = 0.0) -> LineScore:
        """Reachability along the straight line p0 -> p1 (base link frame), e.g. a pushing line.
        Points are sampled every `step` m (default and maximum: half a voxel; step <= 0 raises) including both ends. `axis` is the approach direction
        of the tool along the whole line (None: any direction). A point counts as reachable when its score is > min_score."""
        p0, p1 = np.asarray(p0, float), np.asarray(p1, float)
        length = float(np.linalg.norm(p1 - p0))
        if step is None:
            step = self.voxel / 2.0
        elif not step > 0:
            raise ValueError('step must be > 0 (got %r)' % (step,))
        step = min(float(step), self.voxel / 2.0)   # a coarser step could jump over an unreachable gap
        n = max(2, int(math.ceil(length / step)) + 1)
        pts = p0 + np.linspace(0.0, 1.0, n)[:, None] * (p1 - p0)
        s = self.score_at(pts, axis, tol_deg)
        ok = s > min_score
        blocked = np.flatnonzero(~ok)
        return LineScore(reachable=bool(ok.all()), min_score=float(s.min()), mean_score=float(s.mean()),
                         fraction_reachable=float(ok.mean()), first_blocked=int(blocked[0]) if blocked.size else None,
                         scores=[float(v) for v in s], points=[tuple(float(c) for c in p) for p in pts])

    def matches(self, model: ArmModel) -> Optional[str]:
        """None when this map was built for `model`, else the first difference (a map without that meta never matches)."""
        want = model_meta(model)
        for k, v in want.items():
            have = self.meta.get(k)
            try:
                same = have is not None and np.allclose(np.asarray(have, float), np.asarray(v, float), atol=1e-9)
            except ValueError:          # another number of joints or links
                same = False
            if not same:
                return '%s differs (map %s, model %s)' % (k, have, v)
        return None

    def matches_grid(self, voxel: float, lo: Sequence[float], hi: Sequence[float], n_dirs: int, samples: int) -> Optional[str]:
        """None when this map was built with the given grid and sampling, else the first difference (a stored map without
        that meta never matches)."""
        want = {'voxel': voxel, 'lo': list(lo), 'hi': list(hi), 'n_dirs': n_dirs, 'samples': samples}
        for k, v in want.items():
            have = self.meta.get(k)
            try:
                same = have is not None and np.allclose(np.asarray(have, float), np.asarray(v, float), atol=1e-9)
            except ValueError:
                same = False
            if not same:
                return '%s differs (map %s, wanted %s)' % (k, have, v)
        return None

    # ---- export --------------------------------------------------------------------------------------------------
    def cloud(self, min_index: float = 0.0, stride: int = 1) -> Tuple[np.ndarray, np.ndarray]:
        """(centres (M, 3), reachability index (M,)) of the voxels with index > min_index, for a point cloud."""
        ri = self.reach_index()
        ii = np.argwhere(ri > min_index)
        if stride > 1:
            ii = ii[::stride]
        centres = self.origin + (ii + 0.5) * self.voxel
        return centres, ri[ii[:, 0], ii[:, 1], ii[:, 2]]

    def save(self, path: str) -> None:
        np.savez_compressed(path, voxel=self.voxel, origin=self.origin, comfort=self.comfort, dirs=self.dirs,
                            meta=np.array(repr(self.meta)))

    @classmethod
    def load(cls, path: str) -> 'ReachabilityMap':
        z = np.load(path, allow_pickle=False)
        meta = {}
        try:
            import ast
            meta = ast.literal_eval(str(z['meta']))
        except (ValueError, SyntaxError, KeyError):
            pass
        return cls(float(z['voxel']), z['origin'], z['comfort'], z['dirs'], meta)


def model_meta(model: ArmModel) -> dict:
    """The parts of the arm model a map depends on, stored in the map and compared again on load."""
    return model.signature()


def build_map(model: ArmModel, voxel: float = 0.05, lo: Sequence[float] = (-1.0, -1.0, -0.6),
              hi: Sequence[float] = (1.0, 1.0, 1.2), n_dirs: int = 64, samples: int = 8_000_000, chunk: int = 200_000,
              seed: int = 0, progress=None) -> ReachabilityMap:
    """Sample `samples` joint configurations inside the model's limits and fill the map. Memory: chunk * n_dirs floats."""
    lo, hi = np.asarray(lo, float), np.asarray(hi, float)
    shape = tuple(int(math.ceil(v)) for v in (hi - lo) / voxel)
    D = fibonacci_sphere(n_dirs)
    comfort = np.zeros(shape + (n_dirs,), dtype=np.float16)
    flat_view = comfort.reshape(-1)
    rng = np.random.default_rng(seed)
    done = 0
    while done < samples:
        n = min(chunk, samples - done)
        q = model.sample(n, rng)
        pos, axis = model.tool_axes(q)
        vi = np.floor((pos - lo) / voxel).astype(np.int64)
        ok = np.all((vi >= 0) & (vi < np.array(shape)), axis=1)
        if ok.any():
            vi, axis, qk = vi[ok], axis[ok], q[ok]
            bins = np.argmax(axis.astype(np.float32) @ D.T.astype(np.float32), axis=1)
            flat = ((vi[:, 0] * shape[1] + vi[:, 1]) * shape[2] + vi[:, 2]) * n_dirs + bins
            c = model.comfort(qk)
            order = np.lexsort((c, flat))
            fs, cs = flat[order], c[order]
            last = np.r_[fs[1:] != fs[:-1], True]            # the best sample of each cell
            idx, val = fs[last], cs[last].astype(np.float16)
            # a comfort of exactly 0 (a joint on its limit) still counts as reached: keep it above 0
            val = np.maximum(val, np.float16(1e-3))
            flat_view[idx] = np.maximum(flat_view[idx], val)
        done += n
        if progress:
            progress(done, samples)
    meta = dict(model_meta(model), samples=int(samples), seed=int(seed), n_dirs=int(n_dirs), voxel=float(voxel),
                lo=[float(v) for v in lo], hi=[float(v) for v in hi])
    return ReachabilityMap(voxel, lo, comfort, D, meta)
