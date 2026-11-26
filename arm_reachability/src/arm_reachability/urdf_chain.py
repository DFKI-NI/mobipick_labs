"""Forward kinematics straight from a robot description: the joint origins (xyz, rpy) and axes between a base link and a
tip link, exactly as the URDF states them (calibrated link values included), instead of nominal DH values."""
import xml.etree.ElementTree as ET
from typing import List, Optional, Sequence, Tuple

import numpy as np

from .fk import ArmModel


def _rpy(r: float, p: float, y: float) -> np.ndarray:
    cr, sr, cp, sp, cy, sy = np.cos(r), np.sin(r), np.cos(p), np.sin(p), np.cos(y), np.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def _origin(joint) -> np.ndarray:
    o = joint.find('origin')
    xyz = [float(v) for v in (o.get('xyz', '0 0 0') if o is not None else '0 0 0').split()]
    rpy = [float(v) for v in (o.get('rpy', '0 0 0') if o is not None else '0 0 0').split()]
    T = np.eye(4)
    T[:3, :3] = _rpy(*rpy)
    T[:3, 3] = xyz
    return T


def _axis_rot(axis: np.ndarray, q: np.ndarray) -> np.ndarray:
    """Rodrigues rotation matrices (N, 3, 3) about a unit axis."""
    x, y, z = axis
    c, s = np.cos(q), np.sin(q)
    C = 1.0 - c
    R = np.empty((len(q), 3, 3))
    R[:, 0, 0] = c + x * x * C;      R[:, 0, 1] = x * y * C - z * s;  R[:, 0, 2] = x * z * C + y * s
    R[:, 1, 0] = y * x * C + z * s;  R[:, 1, 1] = c + y * y * C;      R[:, 1, 2] = y * z * C - x * s
    R[:, 2, 0] = z * x * C - y * s;  R[:, 2, 1] = z * y * C + x * s;  R[:, 2, 2] = c + z * z * C
    return R


class ChainArmModel(ArmModel):
    """An ArmModel whose forward kinematics come from the URDF joint chain `base_link` -> `tip_link`. The approach axis of
    the tool is the +x axis of the tip frame unless `approach_axis` says otherwise."""

    def __init__(self, fixed: List[np.ndarray], axes: List[np.ndarray], tail: np.ndarray, lower: Sequence[float],
                 upper: Sequence[float], joint_names: Sequence[str], approach_axis: Sequence[float] = (1.0, 0.0, 0.0)):
        n = len(axes)
        super().__init__(d=np.zeros(n), a=np.zeros(n), alpha=np.zeros(n), lower=lower, upper=upper,
                         joint_names=list(joint_names))
        self.fixed, self.axes, self.tail = fixed, axes, tail
        self.approach_axis = np.asarray(approach_axis, float)

    def fk(self, q: np.ndarray) -> np.ndarray:
        q = np.atleast_2d(np.asarray(q, float))
        if q.shape[1] != self.n:
            raise ValueError('expected %d joint values per row' % self.n)
        T = np.broadcast_to(np.eye(4), (q.shape[0], 4, 4)).copy()
        for i in range(self.n):
            T = T @ self.fixed[i]
            J = np.zeros((q.shape[0], 4, 4))
            J[:, :3, :3] = _axis_rot(self.axes[i], q[:, i])
            J[:, 3, 3] = 1.0
            T = T @ J
        return T @ self.tail

    def tool_axes(self, q: np.ndarray):
        T = self.fk(q)
        return T[:, :3, 3], T[:, :3, :3] @ self.approach_axis

    def signature(self) -> dict:
        return {'joint_lower': [float(v) for v in self.lower], 'joint_upper': [float(v) for v in self.upper],
                'chain_fixed': np.concatenate([f.ravel() for f in self.fixed]).tolist(),
                'chain_axes': np.concatenate(self.axes).tolist(), 'chain_tail': self.tail.ravel().tolist(),
                'approach_axis': self.approach_axis.tolist()}


def chain_model_from_urdf(urdf_xml: str, base_link: str, tip_link: str,
                          approach_axis: Sequence[float] = (1.0, 0.0, 0.0), joint_prefix: str = '') -> ChainArmModel:
    """Walk from `tip_link` up to `base_link` (names as in the URDF); every revolute joint with limits on the way becomes
    one joint of the model, every fixed joint folds into the transform before the next one. Raises ValueError when the
    base link is not an ancestor of the tip or the chain holds a joint type that is not revolute or fixed."""
    root = ET.fromstring(urdf_xml)
    by_child = {j.find('child').get('link'): j for j in root.findall('joint')}
    chain, link = [], tip_link
    while link != base_link:
        if link not in by_child:
            raise ValueError('%s is not an ancestor of %s in the robot description' % (base_link, tip_link))
        j = by_child[link]
        chain.append(j)
        link = j.find('parent').get('link')
    chain.reverse()
    fixed, axes, lower, upper, names = [], [], [], [], []
    pending = np.eye(4)
    for j in chain:
        pending = pending @ _origin(j)
        kind = j.get('type')
        if kind == 'fixed':
            continue
        if kind != 'revolute':
            raise ValueError('joint %s has type %s, only revolute and fixed joints are supported' % (j.get('name'), kind))
        lim = j.find('limit')
        ax = j.find('axis')
        a = np.array([float(v) for v in (ax.get('xyz') if ax is not None else '1 0 0').split()])
        axes.append(a / np.linalg.norm(a))
        fixed.append(pending)
        pending = np.eye(4)
        lower.append(float(lim.get('lower'))); upper.append(float(lim.get('upper')))
        names.append(j.get('name'))
    return ChainArmModel(fixed, axes, pending, lower, upper, names, approach_axis)
