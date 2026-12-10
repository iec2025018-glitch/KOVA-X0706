"""Nominal robot geometry from the URDF (xacro processed with calibration:='' so the nominal CAD values are used).

All tools take their prior / nominal values from here, never from a running TF tree: in a validation run the TF tree
carries the perturbed (true) geometry, and on the real robot it may already carry an older calibration.
"""
import functools
import math
import os
import xml.etree.ElementTree as ET

import numpy as np

from .geom import rpy_to_R, T_from

NAMES = ['front_left', 'front_right', 'rear_left', 'rear_right']
SIGNS = [(1, 1), (1, -1), (-1, 1), (-1, -1)]
G = 9.80665

# BMI088 plate: unit -> body (base_link) mounting rotations, as imu_fusion.py and the URDF
IMU_UNITS = ['a', 'b', 'c']
# encoder: JGB37-520 11 PPR hall x 4 edges x 1:18.8 gearbox
WHEEL_COUNTS_PER_REV = 11 * 4 * 18.8


def _xacro_path():
    try:
        from ament_index_python.packages import get_package_share_directory
        return os.path.join(get_package_share_directory('masqiller_description'), 'urdf', 'masqiller.urdf.xacro')
    except Exception:
        return os.path.expanduser('~/ros2_ws/src/masqiller_description/urdf/masqiller.urdf.xacro')


@functools.lru_cache(maxsize=4)
def urdf_xml(sim=False):
    import xacro
    env = os.environ.pop('MASQILLER_CALIBRATION', None)
    try:
        doc = xacro.process_file(_xacro_path(), mappings={'sim': 'true' if sim else 'false', 'calibration': ''})
    finally:
        if env is not None:
            os.environ['MASQILLER_CALIBRATION'] = env
    return doc.toxml()


@functools.lru_cache(maxsize=4)
def joints(sim=False):
    """{joint: dict(parent, child, xyz, rpy, type)} from the nominal URDF."""
    root = ET.fromstring(urdf_xml(sim))
    out = {}
    for j in root.findall('joint'):
        o = j.find('origin')
        xyz = [float(v) for v in o.get('xyz', '0 0 0').split()] if o is not None else [0.0] * 3
        rpy = [float(v) for v in o.get('rpy', '0 0 0').split()] if o is not None else [0.0] * 3
        out[j.get('name')] = dict(parent=j.find('parent').get('link'), child=j.find('child').get('link'),
                                  xyz=np.array(xyz), rpy=np.array(rpy), type=j.get('type'))
    return out


def T_parent_child(jname, sim=False):
    j = joints(sim)[jname]
    return T_from(j['xyz'], rpy_to_R(j['rpy']))


def T_base(frame, base='base_link', sim=False):
    """transform frame -> base at all movable joints = 0 (chain of joint origins)."""
    J = joints(sim)
    by_child = {j['child']: n for n, j in J.items()}
    T = np.eye(4); f = frame
    while f != base:
        if f not in by_child:
            raise KeyError(f'{frame} is not below {base}')
        n = by_child[f]; T = T_parent_child(n, sim) @ T; f = J[n]['parent']
    return T


def sensor_joint(jname):
    j = joints()[jname]
    return dict(xyz=[float(v) for v in j['xyz']], rpy=[float(v) for v in j['rpy']], parent=j['parent'])


def imu_mount(unit):
    """nominal (R unit->base_link, xyz in base_link) of BMI088 unit 'a'|'b'|'c'."""
    T = T_base(f'imu_{unit}_link')
    return T[:3, :3], T[:3, 3]


def module_xy(width=0.0, hx=0.1403, hy0=0.238):
    return np.array([[sx * hx, sy * (hy0 + width)] for sx, sy in SIGNS])


def wheel_radius_nominal():
    root = ET.fromstring(urdf_xml())
    for link in root.findall('link'):
        if link.get('name') == 'front_left_wheel':
            c = link.find('collision/geometry/cylinder')
            return float(c.get('radius'))
    return 0.04


def deg(x):
    return float(np.degrees(x))


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi
