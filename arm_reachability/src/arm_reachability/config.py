"""Arm model and map parameters from a YAML config; joint limits optionally from a URDF string."""
import math
import xml.etree.ElementTree as ET
from typing import Dict, Optional

import numpy as np

from .fk import ArmModel
from .urdf_chain import chain_model_from_urdf


class ChainUnavailable(ValueError):
    """The robot description chain is required (allow_dh=False) but missing or unusable."""


def model_from_config(cfg: Dict, urdf_xml: Optional[str] = None, joint_prefix: str = '',
                      allow_dh: bool = True) -> ArmModel:
    """ArmModel from the config dict. With `urdf_xml`, the joint limits are read from the URDF's `<limit>` of
    `joint_prefix + cfg['joint_names'][i]` (the real robot's description) and replace the config's; a joint that is
    missing there or has no limit keeps the config value. With `tip_frame` in the config the whole forward kinematics
    come from the description's joint chain `joint_prefix + base_frame` -> `joint_prefix + tip_frame`; when that chain
    is not found the DH model is used, unless `allow_dh` is False: then ChainUnavailable is raised (the DH values are nominal,
    a few mm off the real arm)."""
    if urdf_xml and cfg.get('tip_frame'):
        try:     # the robot description's own chain beats the nominal DH values
            return chain_model_from_urdf(urdf_xml, joint_prefix + cfg['base_frame'], joint_prefix + cfg['tip_frame'])
        except (ValueError, ET.ParseError) as e:
            if not allow_dh:
                raise ChainUnavailable('robot description chain not usable: %s' % e)
            import logging
            logging.getLogger(__name__).warning('robot description chain not usable (%s), using the DH values', e)
    if not allow_dh:
        raise ChainUnavailable('no robot description with a chain %s -> %s' % (cfg.get('base_frame'), cfg.get('tip_frame')))
    lower = [math.radians(v) for v in cfg['lower_deg']]
    upper = [math.radians(v) for v in cfg['upper_deg']]
    if urdf_xml:
        limits = urdf_limits(urdf_xml)
        for i, name in enumerate(cfg['joint_names']):
            if joint_prefix + name in limits:
                lower[i], upper[i] = limits[joint_prefix + name]
    return ArmModel(d=cfg['d'], a=cfg['a'], alpha=[math.radians(v) for v in cfg['alpha_deg']], lower=lower, upper=upper,
                    tool_offset=float(cfg.get('tool_offset', 0.0)), base_yaw=float(cfg.get('base_yaw', math.pi)))


def urdf_limits(urdf_xml: str) -> Dict[str, tuple]:
    """{joint name: (lower, upper)} of the revolute joints of a URDF string."""
    out = {}
    for j in ET.fromstring(urdf_xml).findall('joint'):
        lim = j.find('limit')
        if j.get('type') == 'revolute' and lim is not None and lim.get('lower') is not None:
            out[j.get('name')] = (float(lim.get('lower')), float(lim.get('upper')))
    return out
