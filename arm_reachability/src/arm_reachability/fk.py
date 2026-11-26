"""Batch forward kinematics of a 6-joint arm from Denavit-Hartenberg parameters (numpy only).

The model is purely mathematical (no URDF, no Gazebo): link lengths and joint limits come from a config, so the same code
serves any UR-like arm. Frames: the result is expressed in the arm's base link (`base_yaw` turns the DH base frame into
it: the UR convention has the DH base turned by pi about z against `base_link`).
"""
import math
from dataclasses import dataclass, field
from typing import List, Sequence

import numpy as np


def _rot_z(a: float) -> np.ndarray:
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0, 0], [s, c, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1.0]])


@dataclass
class ArmModel:
    """DH arm: d, a, alpha per joint (standard DH), joint limits (rad), a tool offset along the flange z axis."""
    d: Sequence[float]
    a: Sequence[float]
    alpha: Sequence[float]
    lower: Sequence[float]
    upper: Sequence[float]
    tool_offset: float = 0.0          # TCP along the flange z axis (m)
    base_yaw: float = math.pi         # DH base frame -> arm base link, rotation about z
    joint_names: List[str] = field(default_factory=lambda: ['shoulder_pan', 'shoulder_lift', 'elbow', 'wrist_1',
                                                            'wrist_2', 'wrist_3'])

    def __post_init__(self):
        self.d, self.a, self.alpha = (np.asarray(v, float) for v in (self.d, self.a, self.alpha))
        self.lower, self.upper = np.asarray(self.lower, float), np.asarray(self.upper, float)
        if not (len(self.d) == len(self.a) == len(self.alpha) == len(self.lower) == len(self.upper)):
            raise ValueError('d, a, alpha and the limits need the same length')
        if np.any(self.lower >= self.upper):
            raise ValueError('every lower limit must be below its upper limit')
        self._base = _rot_z(self.base_yaw)
        self._tool = np.eye(4)
        self._tool[2, 3] = self.tool_offset

    @property
    def n(self) -> int:
        return len(self.d)

    def sample(self, count: int, rng: np.random.Generator) -> np.ndarray:
        """Uniform joint samples inside the limits, (count, n)."""
        return rng.uniform(self.lower, self.upper, size=(count, self.n))

    def comfort(self, q: np.ndarray) -> np.ndarray:
        """Per sample, 0..1: the smallest distance of a joint to its nearest limit, relative to half its range
        (1 = every joint in the middle of its range, 0 = a joint at a limit). q is (N, n)."""
        half = (self.upper - self.lower) / 2.0
        margin = np.minimum(q - self.lower, self.upper - q) / half
        return np.clip(margin.min(axis=1), 0.0, 1.0)

    def fk(self, q: np.ndarray) -> np.ndarray:
        """Poses of the tool frame in the base link, (N, 4, 4), for joint values q (N, n) or (n,)."""
        q = np.atleast_2d(np.asarray(q, float))
        if q.shape[1] != self.n:
            raise ValueError('expected %d joint values per row' % self.n)
        N = q.shape[0]
        T = np.broadcast_to(self._base, (N, 4, 4)).copy()
        for i in range(self.n):
            ct, st = np.cos(q[:, i]), np.sin(q[:, i])
            ca, sa = math.cos(self.alpha[i]), math.sin(self.alpha[i])
            A = np.zeros((N, 4, 4))
            A[:, 0, 0] = ct;  A[:, 0, 1] = -st * ca; A[:, 0, 2] = st * sa;  A[:, 0, 3] = self.a[i] * ct
            A[:, 1, 0] = st;  A[:, 1, 1] = ct * ca;  A[:, 1, 2] = -ct * sa; A[:, 1, 3] = self.a[i] * st
            A[:, 2, 1] = sa;  A[:, 2, 2] = ca;       A[:, 2, 3] = self.d[i]
            A[:, 3, 3] = 1.0
            T = T @ A
        return T @ self._tool

    def signature(self) -> dict:
        """The parts of the model a stored map depends on (compared again when a map is loaded)."""
        return {'joint_lower': [float(v) for v in self.lower], 'joint_upper': [float(v) for v in self.upper],
                'tool_offset': float(self.tool_offset), 'base_yaw': float(self.base_yaw),
                'd': [float(v) for v in self.d], 'a': [float(v) for v in self.a],
                'alpha': [float(v) for v in self.alpha]}

    def tool_axes(self, q: np.ndarray):
        """(positions (N,3), approach axes (N,3)): the TCP and the flange z axis (the tool's approach direction)."""
        T = self.fk(q)
        return T[:, :3, 3], T[:, :3, 2]


def ur5_model(lower_deg=None, upper_deg=None, tool_offset: float = 0.243) -> ArmModel:
    """UR5 (CB3) standard DH values with the Mobipick joint limits (mobipick_description/config/joint_limits.yaml:
    shoulder_lift -180..42.4, elbow 0..167.88, wrist_1 -180..0, wrist_3 30..275 deg) and the 0.243 m gripper TCP."""
    lower_deg = lower_deg if lower_deg is not None else [-180.0, -180.0, 0.0, -180.0, -180.0, 30.0]
    upper_deg = upper_deg if upper_deg is not None else [180.0, 42.4, 167.88, 0.0, 180.0, 275.0]
    return ArmModel(d=[0.089159, 0, 0, 0.10915, 0.09465, 0.0823], a=[0, -0.425, -0.39225, 0, 0, 0],
                    alpha=[math.pi / 2, 0, 0, math.pi / 2, -math.pi / 2, 0],
                    lower=np.radians(lower_deg), upper=np.radians(upper_deg), tool_offset=tool_offset)
