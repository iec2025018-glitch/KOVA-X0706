#!/usr/bin/env python3
"""L2 LiDAR mount study for masqiller (decisions 1 and 2 of MOUNT_STUDY.md).

Geometry only: the robot's CAD visual meshes (masqiller_description, sim:=false, via sensor_audit.Robot) are
rasterised into a spherical image (0.25 deg) as seen from the L2 optical origin (= lidar_link, the L2 body centre).
For each mount option (raise N mm, forward tilt k deg, upright / inverted, camera moved) it reports
  * camera-cradle shadow (azimuth span of VISION_* parts inside the L2 FoV),
  * self-hits (robot parts inside the FoV, % of the FoV solid angle, per part),
  * ground blind radius forward / side / rear (closest ground point seen, from the robot centre), contiguous
    from the horizon down (i.e. the ground is seen from that radius out to the 30 m range),
  * far-range coverage: lowest and highest height seen at 10 m, and the azimuth fraction in which the L2
    horizon (a horizontal slice through the sensor) is free (what a 2D scan / slam_toolbox uses).
L2 FoV (repo value, swerve_sim_env sensor_noise.yaml + masqiller_gazebo.xacro): 360 x 96 deg, sensor elevation
-6 .. +90 deg, 0.05 .. 30 m. Inverted mount = same sensor rolled 180 deg (FoV -90 .. +6 deg in the robot frame).
Usage: python3 lidar_study.py [--quick]
"""
import json
import math
import os
import sys

import cv2
import numpy as np

sys.path.insert(0, os.path.expanduser('~/ros2_ws/src/masqiller_bringup/tools'))
from sensor_audit import Robot, q_of, rpy_matrix  # noqa: E402

RES = 0.25                       # deg per pixel
NA, NE = int(360 / RES), int(180 / RES)
VMIN = math.degrees(-0.1047)     # -6.0 deg, sensor frame
RMIN = 0.05
OUT = os.path.dirname(os.path.abspath(__file__))
L2_XYZ = np.array([-0.06, 0.0, 0.3585])   # lidar_link in base_link

el_c = 90 - (np.arange(NE) + 0.5) * RES          # row centres
az_c = -180 + (np.arange(NA) + 0.5) * RES        # column centres
EL, AZ = np.meshgrid(np.radians(el_c), np.radians(az_c), indexing='ij')
DIRS = np.stack([np.cos(EL) * np.cos(AZ), np.cos(EL) * np.sin(AZ), np.sin(EL)], -1)   # (NE, NA, 3)
W_SA = np.cos(EL)                                 # solid-angle weight per pixel
I0 = NE // 2                                      # first row below the horizon (el centre -0.125)


def sensor_R(tilt_deg, inverted):
    """rotation base -> sensor: pitch k nose-down (forward tilt), then roll 180 for inverted."""
    R = rpy_matrix(0, math.radians(tilt_deg), 0)
    if inverted:
        R = R @ rpy_matrix(math.pi, 0, 0)
    return R


def fov_mask(R):
    d = DIRS @ R            # direction in the sensor frame (R^T d)
    el_s = np.degrees(np.arcsin(np.clip(d[..., 2], -1, 1)))
    return el_s >= VMIN - 1e-9


def raster(tri, origin):
    """tri (n,3,3) in base_footprint -> bool (NE, NA) mask of directions blocked, seen from origin."""
    img = np.zeros((NE, 2 * NA), np.uint8)
    p = tri - origin
    rng = np.linalg.norm(p, axis=2)
    keep = rng.max(1) > RMIN
    p = p[keep]
    if not len(p):
        return img[:, :NA].astype(bool)
    # subdivide triangles spanning more than 2 deg: in (az, el) a triangle edge is a great-circle arc, not a
    # straight line, so a large near triangle filled as a straight polygon covers the wrong directions
    for _ in range(10):
        u = p / np.linalg.norm(p, axis=2, keepdims=True)
        ang = np.degrees(np.arccos(np.clip(np.stack([(u[:, 0] * u[:, 1]).sum(1), (u[:, 1] * u[:, 2]).sum(1),
                                                     (u[:, 2] * u[:, 0]).sum(1)], 1), -1, 1))).max(1)
        big = ang > 2.0
        if not big.any():
            break
        q = p[big]
        m01, m12, m20 = (q[:, 0] + q[:, 1]) / 2, (q[:, 1] + q[:, 2]) / 2, (q[:, 2] + q[:, 0]) / 2
        sub = np.concatenate([np.stack([q[:, 0], m01, m20], 1), np.stack([m01, q[:, 1], m12], 1),
                              np.stack([m20, m12, q[:, 2]], 1), np.stack([m01, m12, m20], 1)])
        p = np.concatenate([p[~big], sub])
    hor = np.hypot(p[..., 0], p[..., 1])
    az = np.degrees(np.arctan2(p[..., 1], p[..., 0]))
    el = np.degrees(np.arctan2(p[..., 2], hor))
    # triangles containing the vertical axis (directly above / below the sensor): fill a cap
    a, b, c = p[:, 0, :2], p[:, 1, :2], p[:, 2, :2]

    def cross(u, v):
        return u[:, 0] * v[:, 1] - u[:, 1] * v[:, 0]
    s1, s2, s3 = cross(b - a, -a), cross(c - b, -b), cross(a - c, -c)
    cap = ((s1 >= 0) & (s2 >= 0) & (s3 >= 0)) | ((s1 <= 0) & (s2 <= 0) & (s3 <= 0))
    for k in np.where(cap)[0]:
        e = el[k]
        if e.max() < 0:
            img[int((90 - e.min()) / RES):, :] = 1
        else:
            img[:int((90 - e.max()) / RES) + 1, :] = 1
    span = az.max(1) - az.min(1)
    wrap = span > 180
    az[wrap] = np.where(az[wrap] < 0, az[wrap] + 360, az[wrap])
    x = (az + 180) / RES
    y = (90 - el) / RES
    small = (np.ptp(x, 1) < 1) & (np.ptp(y, 1) < 1) & ~cap
    xs = np.clip(x[small].mean(1).astype(int), 0, 2 * NA - 1)
    ys = np.clip(y[small].mean(1).astype(int), 0, NE - 1)
    img[ys, xs] = 1
    big = np.where(~small & ~cap)[0]
    pts = np.round(np.stack([x[big], y[big]], -1) * 16).astype(np.int32)
    for q in pts:
        cv2.fillConvexPoly(img, q, 1, lineType=cv2.LINE_8, shift=4)
    m = img[:, :NA] | img[:, NA:]
    m = cv2.morphologyEx(m, cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8))   # close raster cracks
    return m.astype(bool)


class Study:
    def __init__(self):
        self.rob = Robot()
        self.cache = {}

    def parts(self, width, lift, steer=0.0, cam_shift=(0.0, 0.0)):
        key = (width, lift, steer, cam_shift)
        if key not in self.cache:
            T = self.rob.fk(q_of(width, lift, steer))
            ps = []
            for link, name, tri in self.rob.meshes(T):
                if name.startswith('Lidar_L2'):
                    continue
                if name.startswith('VISION') and cam_shift != (0.0, 0.0):
                    tri = tri + np.array([cam_shift[0], 0.0, cam_shift[1]])
                ps.append((name, tri))
            self.cache = {key: (T, ps)}       # keep one configuration in memory
        return self.cache[key]

    def run(self, raise_mm=0.0, tilt=0.0, inverted=False, width=0.0, lift=0.0, steer=0.0, cam_shift=(0.0, 0.0),
            dx=0.0, per_part=True):
        T, ps = self.parts(width, lift, steer, cam_shift)
        origin = (T['base_link'] @ np.append(L2_XYZ + np.array([dx, 0, raise_mm / 1000]), 1))[:3]
        h = origin[2] + lift                      # above ground (ground at z = -lift)
        R = sensor_R(tilt, inverted)
        F = fov_mask(R)
        Bm = np.zeros((NE, NA), bool)
        part_sa = {}
        cam = np.zeros((NE, NA), bool)
        fov_sa = (W_SA * F).sum()
        for name, tri in ps:
            # cheap reject: nothing of this part inside the FoV half-space bound
            m = raster(tri, origin)
            if not m.any():
                continue
            Bm |= m
            mf = m & F
            if mf.any():
                part_sa[name] = 100 * (W_SA * mf).sum() / fov_sa
                if name.startswith('VISION'):
                    cam |= mf
        free = F & ~Bm
        # ground: per column, contiguous free run from the horizon row down
        r_contig = np.full(NA, np.inf)
        r_any = np.full(NA, np.inf)
        below = free[I0:, :]                       # rows with el < 0
        for j in range(NA):
            col = below[:, j]
            if col[0]:
                stop = np.argmin(col) if not col.all() else len(col)
                e = el_c[I0 + stop - 1]
                r_contig[j] = h / math.tan(math.radians(-e)) if e < 0 else np.inf
            idx = np.where(col)[0]
            if len(idx):
                e = el_c[I0 + idx.max()]
                r_any[j] = h / math.tan(math.radians(-e))
        # distance of the ground point from the robot centre (base_link z axis), along the column azimuth
        off = origin[:2] - T['base_link'][:2, 3]
        ca, sa = np.cos(np.radians(az_c)), np.sin(np.radians(az_c))

        def from_centre(r):
            with np.errstate(invalid='ignore'):
                return np.where(np.isfinite(r), np.hypot(off[0] + r * ca, off[1] + r * sa), np.inf)
        rc, ra = from_centre(r_contig), from_centre(r_any)

        def sector(arr, a0, a1):
            sel = (az_c >= a0) & (az_c <= a1)
            return float(np.min(arr[sel]))

        def sec(arr):
            return dict(fwd=sector(arr, -2, 2), fwd30=sector(arr, -30, 30),
                        left=sector(arr, 88, 92), right=sector(arr, -92, -88),
                        side=max(sector(arr, 88, 92), sector(arr, -92, -88)),
                        rear=min(sector(arr, 178, 180), sector(arr, -180, -178)),
                        median=float(np.median(arr)), within2m=float(np.mean(arr <= 2.0) * 100),
                        within3m=float(np.mean(arr <= 3.0) * 100))
        # camera shadow
        cols = np.where(cam.any(0))[0]
        if len(cols):
            shadow = (float(az_c[cols].min() - RES / 2), float(az_c[cols].max() + RES / 2))
            cam_el = float(el_c[np.where(cam.any(1))[0].min()] + RES / 2)
            cam_deg = float(len(cols) * RES)
        else:
            shadow, cam_el, cam_deg = None, None, 0.0
        # far range at 10 m: lowest / highest free height per azimuth (FoV and self-occlusion)
        lo10 = np.full(NA, np.nan)
        hi10 = np.full(NA, np.nan)
        for j in range(NA):
            idx = np.where(free[:, j])[0]
            if len(idx):
                lo10[j] = h + 10 * math.tan(math.radians(max(el_c[idx.max()], -89)))
                hi10[j] = h + 10 * math.tan(math.radians(min(el_c[idx.min()], 89)))

        def s10(v, fn):
            return float(fn(v)) if np.isfinite(v).any() else None
        F2 = (az_c >= -2) & (az_c <= 2)
        L2s = (az_c >= 88) & (az_c <= 92)
        RR = (az_c >= 178) | (az_c <= -178)
        horizon_free = float(np.mean(free[I0 - 1, :] | free[I0, :]) * 100)
        band = []   # azimuth fraction where the 0.1..1.0 m band (/scan height band) is seen at 5 m
        for j in range(NA):
            idx = np.where(free[:, j])[0]
            if not len(idx):
                band.append(False)
                continue
            zlo = h + 5 * math.tan(math.radians(max(el_c[idx.max()], -89)))
            zhi = h + 5 * math.tan(math.radians(min(el_c[idx.min()], 89)))
            band.append(zlo <= 0.10 + 1e-6 and zhi >= 1.0)
        res = dict(raise_mm=raise_mm, tilt=tilt, inverted=inverted, width=width, lift=lift, steer=steer,
                   cam_shift=cam_shift, dx=dx, height_m=h,
                   shadow_az=shadow, shadow_deg=cam_deg, cam_top_el=cam_el,
                   self_pct=float(100 * (W_SA * (F & Bm)).sum() / fov_sa),
                   parts={k: round(v, 3) for k, v in sorted(part_sa.items(), key=lambda kv: -kv[1])},
                   ground_contig=sec(rc), ground_any=sec(ra),
                   lo10=dict(fwd=s10(lo10[F2], np.nanmax), side=s10(lo10[L2s], np.nanmax), rear=s10(lo10[RR], np.nanmax)),
                   hi10=dict(fwd=s10(hi10[F2], np.nanmin), side=s10(hi10[L2s], np.nanmin), rear=s10(hi10[RR], np.nanmin)),
                   horizon_free_pct=horizon_free, band5m_pct=float(np.mean(band) * 100))
        if per_part is False:
            res.pop('parts')
        res['_rc'] = rc
        return res


def fmt_r(v):
    return 'none' if not np.isfinite(v) else f'{v:.2f}'


def line(r):
    g = r['ground_contig']
    sh = f"{r['shadow_az'][0]:+.0f}..{r['shadow_az'][1]:+.0f} ({r['shadow_deg']:.0f} deg)" if r['shadow_az'] else 'none'
    return (f"N={r['raise_mm']:4.0f} k={r['tilt']:4.1f} inv={int(r['inverted'])} cam={r['cam_shift']} lift={r['lift']:.2f} "
            f"w={r['width']:+.3f} h={r['height_m']:.3f} | shadow {sh} | self {r['self_pct']:.2f}% | ground fwd {fmt_r(g['fwd'])} "
            f"fwd30 {fmt_r(g['fwd30'])} side {fmt_r(g['side'])} rear {fmt_r(g['rear'])} med {fmt_r(g['median'])} "
            f"<=2m {g['within2m']:.0f}% <=3m {g['within3m']:.0f}% | lo10 {r['lo10']} hi10 {r['hi10']} | horizon {r['horizon_free_pct']:.0f}% band5m {r['band5m_pct']:.0f}%")


if __name__ == '__main__':
    st = Study()
    out = []
    mode = sys.argv[1] if len(sys.argv) > 1 else 'all'
    jobs = []
    if mode in ('raise', 'all'):
        jobs += [dict(raise_mm=n) for n in range(0, 141, 10)]
    if mode in ('tilt', 'all'):
        for k in (0, 5, 10, 15, 20):
            for n in (0, 70, 100, 150, 200, 250, 300):
                jobs.append(dict(raise_mm=n, tilt=k))
    if mode in ('inv', 'all'):
        for n in (0, 100, 200, 300, 400):
            jobs.append(dict(raise_mm=n, inverted=True))
    if mode in ('cam', 'all'):
        for cs in ((0.0, -0.03), (0.0, -0.06), (0.0, -0.08), (0.10, -0.08), (0.12, -0.10)):
            jobs.append(dict(cam_shift=cs))
    for j in jobs:
        r = st.run(**j)
        print(line(r), flush=True)
        r.pop('_rc')
        out.append(r)
    json.dump(out, open(os.path.join(OUT, f'lidar_{mode}.json'), 'w'), indent=1, default=float)
