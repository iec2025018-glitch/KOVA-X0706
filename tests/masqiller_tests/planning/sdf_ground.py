"""Ground-truth surface height of a Gazebo world made of static boxes / cylinders on a ground plane.

height(x, y) = highest top of any static box (any orientation: vertical ray vs oriented box) or upright
cylinder covering (x, y), else 0 (ground plane). Robot models are not in the world SDF, so they are ignored.
"""
import math
import xml.etree.ElementTree as ET

import numpy as np


def rpy_R(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


class Ground:
    def __init__(self, sdf_path, skip=('ground_plane',)):
        self.boxes, self.cyls = [], []
        root = ET.parse(sdf_path).getroot()
        for m in root.iter('model'):
            name = m.get('name')
            if name in skip or (m.findtext('static') or '').strip() != 'true':
                continue
            pose = [float(v) for v in (m.findtext('pose') or '0 0 0 0 0 0').split()]
            for col in m.iter('collision'):
                g = col.find('geometry')
                if g is None:
                    continue
                if g.find('box') is not None:
                    size = [float(v) for v in g.find('box').findtext('size').split()]
                    self.boxes.append((name, np.array(pose[:3]), rpy_R(*pose[3:]), np.array(size)))
                elif g.find('cylinder') is not None:
                    c = g.find('cylinder')
                    self.cyls.append((name, pose[0], pose[1], pose[2], float(c.findtext('radius')),
                                      float(c.findtext('length'))))

    def height(self, x, y, return_name=False):
        x, y = np.asarray(x, float), np.asarray(y, float)
        h = np.zeros_like(x)
        who = np.full(x.shape, '', dtype=object)
        for name, c, R, s in self.boxes:
            # ray (x, y, t) in box frame: p0 + t d
            q = np.stack([x - c[0], y - c[1], -c[2] * np.ones_like(x)], -1) @ R   # = R^T (q - c)
            d = R[2, :]                                                            # R^T e_z
            tlo = np.full(x.shape, -np.inf)
            thi = np.full(x.shape, np.inf)
            ok = np.ones(x.shape, bool)
            for k in range(3):
                if abs(d[k]) < 1e-9:
                    ok &= np.abs(q[..., k]) <= s[k] / 2
                else:
                    a, b = (-s[k] / 2 - q[..., k]) / d[k], (s[k] / 2 - q[..., k]) / d[k]
                    tlo = np.maximum(tlo, np.minimum(a, b))
                    thi = np.minimum(thi, np.maximum(a, b))
            hit = ok & (tlo <= thi) & (thi > h)
            h = np.where(hit, thi, h)
            who = np.where(hit, name, who)
        for name, cx, cy, cz, r, L in self.cyls:
            hit = (np.hypot(x - cx, y - cy) <= r) & (cz + L / 2 > h)
            h = np.where(hit, cz + L / 2, h)
            who = np.where(hit, name, who)
        return (h, who) if return_name else h
