#!/usr/bin/env python3
"""Sensor-mount audit for masqiller: frames, CAD cross-checks and field-of-view sanity from the URDF + CAD meshes.

Runs forward kinematics on the masqiller_description xacro (sim:=false) with its CAD visual meshes, for track
widths -0.120 / 0 / +0.108 m and ride heights 0 / 0.080 m, and prints the numbers used in docs/SENSOR_MOUNTS.md:
  1. every sensor frame relative to base_link (xyz mm, rpy deg) and its height above the ground;
  2. imu_link vs the IMU_1 / IMU_mount_hardware_1 meshes, and vs the robot CoG for every configuration;
  3. LiDAR self-occlusion (robot parts above the lowest beam, -6 deg) and its ground blind radius;
  4. camera: parts inside the D435i field of view (depth 87x58 deg, colour 69x42 deg) and the ground in view;
  5. ToF: ground hit of every beam (axis and cone edges), position relative to the wheels, robot parts in the cone.
Usage: python3 sensor_audit.py [--json out.json]
"""
import json
import math
import os
import sys
import xml.etree.ElementTree as ET

import numpy as np
import xacro
from ament_index_python.packages import get_package_share_directory

DESC = get_package_share_directory('masqiller_description')
CORNERS = ['fl', 'fr', 'bl', 'br']
LEG = {'fl': 'front_left', 'fr': 'front_right', 'bl': 'rear_left', 'br': 'rear_right'}
TOF_HALF = 0.2356           # rad, sim ToF grid half-angle (27 deg FoV)
LIDAR_VMIN = -0.1047        # rad, sim L2 lowest beam
CAM = {'depth/sim': (math.radians(87), math.radians(58)), 'colour': (math.radians(69), math.radians(42))}
WIDTHS = (-0.120, 0.0, 0.108)
HEIGHTS = (0.0, 0.080)
WHEEL_R = 0.040


def rpy_matrix(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def tf(xyz, rpy):
    T = np.eye(4)
    T[:3, :3] = rpy_matrix(*rpy)
    T[:3, 3] = xyz
    return T


def rpy_of(R):
    return (math.atan2(R[2, 1], R[2, 2]), math.atan2(-R[2, 0], math.hypot(R[2, 1], R[2, 2])), math.atan2(R[1, 0], R[0, 0]))


def vals(e, attr, default='0 0 0'):
    return [float(v) for v in (e.get(attr, default) if e is not None else default).split()]


def load_stl(path):
    data = open(path, 'rb').read()
    n = int.from_bytes(data[80:84], 'little')
    arr = np.frombuffer(data[84:84 + n * 50], dtype=np.dtype([('n', '<f4', 3), ('v', '<f4', (3, 3)), ('a', '<u2')]))
    return arr['v'].astype(float)          # (n, 3, 3) triangles


class Robot:
    def __init__(self, mount=None):
        # sensor_mount: v1 = the CAD mount this audit documents (default here); v2 = the mount-study default of the
        # xacro. Override with the env AUDIT_SENSOR_MOUNT=v2 or Robot(mount='v2').
        mount = mount or os.environ.get('AUDIT_SENSOR_MOUNT', 'v1')
        xml = xacro.process_file(os.path.join(DESC, 'urdf', 'masqiller.urdf.xacro'),
                                 mappings={'sim': 'false', 'sensor_mount': mount}).toxml()
        self.root = ET.fromstring(xml)
        self.joints = {}
        self.child_of = {}
        for j in self.root.findall('joint'):
            o = j.find('origin')
            m = j.find('mimic')
            self.joints[j.get('name')] = dict(
                type=j.get('type'), parent=j.find('parent').get('link'), child=j.find('child').get('link'),
                T=tf(vals(o, 'xyz'), vals(o, 'rpy')), axis=np.array(vals(j.find('axis'), 'xyz', '1 0 0')),
                mimic=(m.get('joint'), float(m.get('multiplier', 1)), float(m.get('offset', 0))) if m is not None else None)
            self.child_of[j.find('child').get('link')] = j.get('name')
        self.links = {l.get('name'): l for l in self.root.findall('link')}
        self.mesh_cache = {}

    def fk(self, q):
        q = dict(q)
        for n, j in self.joints.items():
            if j['mimic'] and n not in q:
                m, k, off = j['mimic']
                q[n] = off + k * q.get(m, 0.0)
        out = {'base_footprint': np.eye(4)}

        def get(link):
            if link in out:
                return out[link]
            j = self.joints[self.child_of[link]]
            T = get(j['parent']) @ j['T']
            v = q.get(self.child_of[link], 0.0)
            M = np.eye(4)
            if j['type'] == 'prismatic':
                M[:3, 3] = j['axis'] * v
            elif j['type'] in ('revolute', 'continuous'):
                a = j['axis'] / np.linalg.norm(j['axis'])
                K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
                M[:3, :3] = np.eye(3) + math.sin(v) * K + (1 - math.cos(v)) * K @ K
            out[link] = T @ M
            return out[link]
        for l in self.links:
            get(l)
        return out

    def meshes(self, T):
        """yield (link, visual name, triangles (n,3,3) in base_footprint)."""
        for name, l in self.links.items():
            for v in l.findall('visual'):
                g = v.find('geometry/mesh')
                if g is None:
                    continue
                fn = g.get('filename').split('/')[-1]
                path = os.path.join(DESC, 'meshes', 'visual', fn)
                if not os.path.exists(path):
                    continue
                if fn not in self.mesh_cache:
                    self.mesh_cache[fn] = load_stl(path) * 0.001
                o = v.find('origin')
                M = T[name] @ tf(vals(o, 'xyz'), vals(o, 'rpy'))
                tri = self.mesh_cache[fn] @ M[:3, :3].T + M[:3, 3]
                yield name, v.get('name'), tri

    def cog(self, T):
        m_tot, c = 0.0, np.zeros(3)
        for name, l in self.links.items():
            i = l.find('inertial')
            if i is None:
                continue
            m = float(i.find('mass').get('value'))
            p = (T[name] @ np.append(vals(i.find('origin'), 'xyz'), 1))[:3]
            m_tot += m
            c += m * p
        return m_tot, c / m_tot


def q_of(width, lift, steer=0.0):
    q = {'width_left_joint': width, 'width_right_joint': width}
    for c in LEG.values():
        q[f'{c}_lift_joint'] = lift
        q[f'{c}_steer_joint'] = steer
    return q


def fmt(v, k=1):
    return ' '.join(f'{x:{8}.{k}f}' for x in v)


def main():
    rob = Robot()
    report = {}
    sensors = ['lidar_link', 'imu_link', 'camera_link', 'camera_optical_frame'] + \
        [f'tof_{c}_{k}_link' for c in CORNERS for k in ('obstacle', 'cliff', 'side')]
    T0 = rob.fk(q_of(0.0, 0.0))
    B = T0['base_link']
    Binv = np.linalg.inv(B)

    print('== 1. sensor frames relative to base_link (width 0, lift 0) ==')
    print(f'{"frame":24s} {"x mm":>8s} {"y mm":>8s} {"z mm":>8s} {"roll":>8s} {"pitch":>8s} {"yaw deg":>8s}  z above ground mm (lift 0 / 0.08)')
    T8 = rob.fk(q_of(0.0, 0.08))
    report['frames'] = {}
    for s in sensors:
        R = Binv @ T0[s]
        r = [math.degrees(a) for a in rpy_of(R[:3, :3])]
        g0 = T0[s][2, 3] - 0.0
        g8 = T8[s][2, 3] - (-0.08)
        print(f'{s:24s} {fmt(R[:3, 3] * 1000)} {fmt(r)}  {g0 * 1000:7.1f} / {g8 * 1000:7.1f}')
        report['frames'][s] = dict(xyz_mm=list(R[:3, 3] * 1000), rpy_deg=r, ground_mm=[g0 * 1000, g8 * 1000])
    print('  ToF frames hang off left_arm/right_arm: y moves with the width joint (+/-w).')
    for w in WIDTHS:
        T = rob.fk(q_of(w, 0.0))
        p = (Binv @ T['tof_fl_cliff_link'])[:3, 3] * 1000
        print(f'  width {w:+.3f}: tof_fl_cliff_link y = {p[1]:.1f} mm')

    # ---------------- 2. IMU
    print('\n== 2. IMU ==')
    meshes0 = list(rob.meshes(T0))
    for want in ('IMU_1', 'IMU_mount_hardware_1'):
        tri = [t for _, n, t in meshes0 if n == want][0].reshape(-1, 3)
        lo, hi = tri.min(0), tri.max(0)
        c = (lo + hi) / 2
        imu = T0['imu_link'][:3, 3]
        print(f'  {want}: bbox {fmt((hi - lo) * 1000)} mm, centre in base_link {fmt((Binv @ np.append(c, 1))[:3] * 1000)} mm;'
              f' imu_link - centre = {fmt((imu - c) * 1000, 2)} mm')
        report[f'imu_vs_{want}'] = list((imu - c) * 1000)
    # in-plane orientation of the board: angle of the minimum-area bounding rectangle (0 = edges along base_link x/y)
    tri = [t for _, n, t in meshes0 if n == 'IMU_1'][0].reshape(-1, 3)
    xy = tri[:, :2] - tri[:, :2].mean(0)
    area, ang = min((np.ptp(xy @ np.array([[math.cos(a), -math.sin(a)], [math.sin(a), math.cos(a)]]), axis=0).prod(),
                     math.degrees(a)) for a in np.radians(np.arange(0, 90, 0.5)))
    print(f'  IMU_1 board edges at {ang:.1f} deg (mod 90) to base_link x, top face normal +z; imu_link rpy = 0 0 0')
    report['imu_board_yaw_mod90_deg'] = ang
    print('  robot CoG (URDF inertials) relative to imu_link, mm:')
    report['cog'] = {}
    for w in WIDTHS:
        for h in HEIGHTS:
            T = rob.fk(q_of(w, h))
            m, c = rob.cog(T)
            d = (np.linalg.inv(T['imu_link']) @ np.append(c, 1))[:3] * 1000
            cb = (np.linalg.inv(T['base_link']) @ np.append(c, 1))[:3] * 1000
            print(f'    width {w:+.3f} lift {h:.2f}: mass {m:.3f} kg, CoG in base_link {fmt(cb)}, CoG - imu_link {fmt(d)}  |d| {np.linalg.norm(d):.1f}')
            report['cog'][f'{w:+.3f}/{h:.2f}'] = dict(cog_base_mm=list(cb), cog_minus_imu_mm=list(d))

    # ---------------- 3. LiDAR
    print('\n== 3. LiDAR L2 (lidar_link = body centre, sim vertical FoV -6 .. +90 deg) ==')
    report['lidar'] = {}
    for w in WIDTHS:
        for h in HEIGHTS:
            T = rob.fk(q_of(w, h, 0.0))
            L = T['lidar_link']
            Li = np.linalg.inv(L)
            occl = {}
            for steer in (0.0, math.pi / 2):
                Ts = rob.fk(q_of(w, h, steer)) if steer else T
                for link, name, tri in rob.meshes(Ts):
                    if name.startswith('Lidar_L2'):
                        continue
                    p = tri.reshape(-1, 3) @ Li[:3, :3].T + Li[:3, 3]
                    rng = np.linalg.norm(p, axis=1)
                    el = np.degrees(np.arctan2(p[:, 2], np.hypot(p[:, 0], p[:, 1])))
                    sel = (el >= math.degrees(LIDAR_VMIN)) & (rng > 0.05)
                    if sel.any():
                        az = np.degrees(np.arctan2(p[sel, 1], p[sel, 0]))
                        o = occl.setdefault(name, [1e9, -1e9, -1e9, 1e9])
                        o[0] = min(o[0], az.min()); o[1] = max(o[1], az.max())
                        o[2] = max(o[2], el[sel].max()); o[3] = min(o[3], rng[sel].min())
            hgt = L[2, 3] + h       # above ground (ground at z = -h in base_footprint)
            blind = hgt / math.tan(-LIDAR_VMIN)
            print(f'  width {w:+.3f} lift {h:.2f}: lidar {hgt * 1000:.0f} mm above ground, ground blind radius {blind:.2f} m;'
                  f' parts above the -6 deg beam: {len(occl)}')
            for n, (a0, a1, e, r) in sorted(occl.items()):
                print(f'      {n:28s} azimuth {a0:7.1f} .. {a1:7.1f} deg, up to {e:5.1f} deg elevation, from {r * 1000:.0f} mm')
            report['lidar'][f'{w:+.3f}/{h:.2f}'] = dict(height_mm=hgt * 1000, blind_m=blind, occluders=occl)
    hg = T0['lidar_link'][2, 3]
    for d in (0.5, 1.0, 2.0, 3.0, 4.0):
        print(f'  lowest beam at {d:.1f} m: {max(0, hg - d * math.tan(-LIDAR_VMIN)) * 1000:.0f} mm above ground (lift 0)')

    # ---------------- 4. Camera
    print('\n== 4. Camera (camera_link: x = optical axis, pitched 15 deg down) ==')
    report['camera'] = {}
    for w in WIDTHS:
        for h in HEIGHTS:
            T = rob.fk(q_of(w, h))
            C = T['camera_link']
            Ci = np.linalg.inv(C)
            hgt = C[2, 3] + h
            res = {}
            for key, (hf, vf) in CAM.items():
                nx, ny = 120, 80
                occ = np.zeros((ny, nx), bool)
                parts = {}
                for link, name, tri in rob.meshes(T):
                    t = tri @ Ci[:3, :3].T + Ci[:3, 3]
                    # sample each triangle (vertices + centroid + edge midpoints)
                    s = np.concatenate([t, t.mean(1, keepdims=True), (t + np.roll(t, 1, 1)) / 2], 1).reshape(-1, 3)
                    s = s[s[:, 0] > 0.01]
                    if not len(s):
                        continue
                    az = np.arctan2(s[:, 1], s[:, 0])
                    el = np.arctan2(s[:, 2], s[:, 0])
                    sel = (np.abs(az) < hf / 2) & (np.abs(el) < vf / 2)
                    if sel.any():
                        u = ((hf / 2 - az[sel]) / hf * nx).astype(int).clip(0, nx - 1)
                        v = ((vf / 2 - el[sel]) / vf * ny).astype(int).clip(0, ny - 1)
                        occ[v, u] = True
                        parts[name] = int(sel.sum())
                # fill columns below the topmost hit (solid parts seen from above)
                filled = occ.copy()
                for u in range(nx):
                    rows = np.where(occ[:, u])[0]
                    if len(rows):
                        filled[rows.min():, u] = True
                frac = filled.mean()
                bottom = -(math.radians(15) + vf / 2)
                near = hgt / math.tan(-bottom)
                rows_blocked = filled[:, nx // 2].sum() / ny
                res[key] = dict(frac=frac, centre_rows=rows_blocked, parts=parts, near_ground=near)
                print(f'  width {w:+.3f} lift {h:.2f} {key:9s}: camera {hgt * 1000:.0f} mm high; robot covers ~{frac * 100:.1f} % of the image'
                      f' ({rows_blocked * 100:.0f} % of the centre column); unobstructed ground starts {near:.2f} m ahead'
                      f'; parts: {", ".join(sorted(parts, key=lambda k: -parts[k])[:6]) or "none"}')
            report['camera'][f'{w:+.3f}/{h:.2f}'] = res
    # chassis front edge geometric check
    fx = max(t.reshape(-1, 3)[:, 0].max() for _, n, t in meshes0 if n == 'fixed_1')
    ftop = max(t.reshape(-1, 3)[:, 2].max() for _, n, t in meshes0 if n == 'fixed_1')
    cp = T0['camera_link'][:3, 3]
    ang = math.degrees(math.atan2(cp[2] - ftop, fx - cp[0]))
    print(f'  chassis (fixed_1) front edge x={fx * 1000:.0f} mm, top z={ftop * 1000:.0f} mm (base_footprint): seen {ang:.1f} deg below horizontal'
          f' (depth FoV bottom {15 + 29:.0f} deg, colour {15 + 21:.0f} deg)')

    # ---------------- 5. ToF
    print('\n== 5. VL53L1X ToF beams (27 deg cone, x = beam axis) ==')
    report['tof'] = {}
    for h in HEIGHTS:
        for w in WIDTHS:
            T = rob.fk(q_of(w, h))
            for c in CORNERS:
                wheel = T[f'{LEG[c]}_wheel'][:3, 3]
                contact = wheel - np.array([0, 0, WHEEL_R])
                for kind in ('cliff', 'obstacle'):
                    S = T[f'tof_{c}_{kind}_link']
                    p, ax = S[:3, 3], S[:3, 0]
                    zg = -h
                    out = {}
                    for lab, pitch_off in (('axis', 0.0), ('near edge', TOF_HALF), ('far edge', -TOF_HALF)):
                        # rotate the axis about the sensor's y axis by pitch_off (down = +)
                        R = S[:3, :3] @ rpy_matrix(0, pitch_off, 0)
                        d = R[:, 0]
                        if d[2] >= -1e-6:
                            out[lab] = None
                            continue
                        t = (zg - p[2]) / d[2]
                        g = p + t * d
                        out[lab] = (t, g)
                    key = f'{c}_{kind} w{w:+.3f} h{h:.2f}'
                    a = out['axis']
                    if a is None:
                        continue
                    t, g = a
                    dx = (g - contact)[:2]
                    sx = 1 if c[0] == 'f' else -1
                    sy = 1 if c[1] == 'l' else -1
                    rec = dict(height_mm=(p[2] - zg) * 1000, slant_axis_m=t, hit_xy_m=list(g[:2]),
                               ahead_of_wheel_m=sx * dx[0], outboard_of_wheel_m=sy * dx[1],
                               near_edge_slant_m=out['near edge'][0] if out['near edge'] else None,
                               far_edge_slant_m=out['far edge'][0] if out['far edge'] else None)
                    report['tof'][key] = rec
                    if w == 0.0 or kind == 'cliff':
                        ne = rec['near_edge_slant_m']; fe = rec['far_edge_slant_m']
                        print(f'  {key:28s} sensor {rec["height_mm"]:5.0f} mm up; axis hits ground {t:.3f} m slant at'
                              f' ({g[0]:+.3f}, {g[1]:+.3f}) = {rec["ahead_of_wheel_m"]:+.3f} m ahead / {rec["outboard_of_wheel_m"]:+.3f} m outboard of the wheel contact;'
                              f' cone ground slant {ne:.3f} .. {fe:.3f} m' if fe else
                              f'  {key:28s} sensor {rec["height_mm"]:5.0f} mm up; axis hits ground {t:.3f} m slant; cone near edge {ne:.3f} m, far edge never (>{4.0} m)')
        # parts inside the cones (lift h, width 0, steer 0 and 90 deg)
    print('  robot parts inside a ToF cone (closer than the ground), any width, lift 0/0.08, steer 0/90 deg:')
    hits = {}
    for h in HEIGHTS:
        for w in WIDTHS:
            for steer in (0.0, math.pi / 2, -math.pi / 2):
                T = rob.fk(q_of(w, h, steer))
                ms = list(rob.meshes(T))
                for c in CORNERS:
                    for kind in ('cliff', 'obstacle'):
                        S = T[f'tof_{c}_{kind}_link']
                        Si = np.linalg.inv(S)
                        for link, name, tri in ms:
                            pts = tri.reshape(-1, 3) @ Si[:3, :3].T + Si[:3, 3]
                            r = np.linalg.norm(pts, axis=1)
                            ang = np.arccos(np.clip(pts[:, 0] / np.maximum(r, 1e-9), -1, 1))
                            sel = (ang < TOF_HALF * math.sqrt(2)) & (r > 0.005) & (r < 1.0)
                            if sel.any():
                                k = (c, kind, name)
                                hits[k] = min(hits.get(k, 9), r[sel].min())
    if not hits:
        print('    none')
    for (c, kind, name), r in sorted(hits.items()):
        print(f'    tof_{c}_{kind}: {name} at {r * 1000:.0f} mm')
    report['tof_cone_hits'] = {f'{c}_{k}:{n}': r for (c, k, n), r in hits.items()}

    if '--json' in sys.argv:
        json.dump(report, open(sys.argv[sys.argv.index('--json') + 1], 'w'), indent=1, default=float)


if __name__ == '__main__':
    main()
