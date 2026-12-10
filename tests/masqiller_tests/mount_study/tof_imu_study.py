#!/usr/bin/env python3
"""ToF obstacle / cliff and IMU numbers for MOUNT_STUDY.md (decisions 3, 4, 5).

Geometry from masqiller_description via sensor_audit.Robot (sim:=false). Ground plane at z = -lift in
base_footprint (lift 0 .. 0.080 m). VL53L1X FoV per ROI (ST UM2555 / AN: 16x16 SPADs 27 deg, 8x8 20 deg,
4x4 15 deg, full angle). Obstacle consumer (nav2 tof_layer) marks up to 1.5 m, so a floor return closer than
1.5 m is a phantom obstacle.
"""
import json
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.expanduser('~/ros2_ws/src/masqiller_bringup/tools'))
from sensor_audit import Robot, q_of, rpy_matrix, tf  # noqa: E402

OUT = os.path.dirname(os.path.abspath(__file__))
ROI = {'16x16': 27.0, '8x8': 20.0, '4x4': 15.0}
R_MARK = 1.5
H_OBS = {0.0: 0.210, 0.08: 0.290}   # obstacle pod height above ground (SENSOR_MOUNTS 6)
res = {}


def floor_slant(h, depress_deg):
    return h / math.sin(math.radians(depress_deg)) if depress_deg > 0 else math.inf


print('== 3. obstacle ToF: floor hit (slant m) of the cone lower edge, lift 0 / 80 mm ==')
rows = []
for roi, fov in ROI.items():
    a = fov / 2
    for pitch in (15, 10, 5, 2, 0, -2, -4, -6, -8, -10, -12):
        d = pitch + a
        r0, r8 = floor_slant(H_OBS[0.0], d), floor_slant(H_OBS[0.08], d)
        # same, with +2 deg body pitch toward the ground (suspension / braking / uneven floor)
        r0m = floor_slant(H_OBS[0.0], d + 2)
        # robot nose-up 10 deg with flat ground behind -> rear pods +10 deg toward the floor; same for front pods at
        # the foot of a 10 deg up-ramp (transition under the pod: conservative)
        r0s = floor_slant(H_OBS[0.0], d + 10)
        # lowest obstacle seen (lower-edge height above floor) at 0.5 m / 1.0 m horizontally, lift 0 and 80
        lo = {f'{L}@{x}': max(0.0, H_OBS[L] - x * math.tan(math.radians(d))) for L in H_OBS for x in (0.5, 1.0)}
        hi1 = H_OBS[0.0] + 1.0 * math.tan(math.radians(a - pitch))      # upper edge height at 1 m, lift 0
        rows.append(dict(roi=roi, fov=fov, pitch_down=pitch, lower_edge=d, floor0=r0, floor80=r8, floor0_p2=r0m,
                         floor0_slope10=r0s, low=lo, upper_at_1m=hi1,
                         ok=r0 >= R_MARK, ok2=r0m >= R_MARK, ok_slope=r0s >= R_MARK))
        f = lambda v: 'none' if not math.isfinite(v) else f'{v:.2f}'  # noqa: E731
        print(f'  {roi:5s} ({fov:4.1f}) pitch {pitch:+3d} lower edge {d:+5.1f}: floor {f(r0)} / {f(r8)} m;'
              f' +2deg {f(r0m)}; 10deg slope {f(r0s)}; lowest obstacle seen @0.5/1.0 m lift0 '
              f'{lo["0.0@0.5"]*100:.0f}/{lo["0.0@1.0"]*100:.0f} cm, lift80 {lo["0.08@0.5"]*100:.0f}/{lo["0.08@1.0"]*100:.0f} cm;'
              f' upper edge at 1 m {hi1:.2f} m')
res['obstacle'] = rows
for L, h in H_OBS.items():
    print(f'  max lower-edge depression for no floor within {R_MARK} m at lift {L}: {math.degrees(math.asin(h / R_MARK)):.2f} deg'
          f' (within 1.0 m: {math.degrees(math.asin(h / 1.0)):.2f}; within 1.3 m short mode: {math.degrees(math.asin(h / 1.3)):.2f})')
res['max_depress'] = {str(L): math.degrees(math.asin(h / R_MARK)) for L, h in H_OBS.items()}

# ------------------------------------------------------------------ 4. cliff
rob = Robot()
LEG = {'fl': 'front_left', 'fr': 'front_right', 'bl': 'rear_left', 'br': 'rear_right'}


def cone_dirs(R, half, n=41):
    """unit directions of a square-ish ROI cone (n x n grid over +-half deg about the sensor x axis)."""
    a = np.radians(np.linspace(-half, half, n))
    A, B = np.meshgrid(a, a)
    d = np.stack([np.ones_like(A), np.tan(A), np.tan(B)], -1).reshape(-1, 3)
    d /= np.linalg.norm(d, axis=1, keepdims=True)
    return d @ R.T


def footprint(p, R, half, zg):
    d = cone_dirs(R, half)
    d = d[d[:, 2] < -1e-6]
    t = (zg - p[2]) / d[:, 2]
    return p + t[:, None] * d, t


def stop_dist(v, t_lat, a):
    return v * t_lat + v * v / (2 * a)


def vmax(L, t_lat, a, margin=0.02):
    s = max(L - margin, 0)
    return -a * t_lat + math.sqrt((a * t_lat) ** 2 + 2 * a * s)


LAT = {'nominal 65 ms': 0.065, 'worst 150 ms': 0.150}
DEC = {'driver ramp 0.6': 0.6, 'E-stop bypass 2.0': 2.0}
V = 0.30
print('\n== 4. cliff ToF (FL shown; all corners mirror) ==')
cl = []
for w in (-0.120, 0.0, 0.108):
    for lift in (0.0, 0.08):
        T = rob.fk(q_of(w, lift))
        arm = T['left_arm']
        wheel = T['front_left_wheel'][:3, 3]
        contact = wheel - np.array([0, 0, 0.040])
        zg = -lift
        # current: tof_fl_cliff_link; proposed: same x / z on the arm, y = the wheel's y, yaw 0, pitch p
        S = T['tof_fl_cliff_link']
        cur_arm = np.linalg.inv(arm) @ S
        designs = [('current (yaw 45, pitch 60, 27 deg)', S[:3, 3], S[:3, :3], 13.5)]
        for pitch in (50, 55, 60, 65):
            for fov in (27.0, 15.0):
                p = np.array([S[0, 3], contact[1], S[2, 3]])
                designs.append((f'v2 yaw 0 pitch {pitch} ROI {fov:.0f}', p, rpy_matrix(0, math.radians(pitch), 0), fov / 2))
        for name, p, R, half in designs:
            g, t = footprint(p, R, half, zg)
            ax = p + (zg - p[2]) / R[2, 0] * R[:, 0]
            near_x = g[:, 0].min()                  # nearest ground point of the cone in +x (travel direction)
            ywid = (g[:, 1].min(), g[:, 1].max())
            covers = ywid[0] <= contact[1] <= ywid[1]
            # lateral coverage at the near edge row: y extent of the footprint points within 5 mm of near_x
            row = g[np.abs(g[:, 0] - near_x) < 0.01]
            L_axis = ax[0] - contact[0]
            L_near = near_x - contact[0]
            rec = dict(design=name, width=w, lift=lift, sensor_h=p[2] - zg, axis_xy=list(ax[:2]),
                       axis_ahead=L_axis, axis_lateral=ax[1] - contact[1], near_ahead=L_near,
                       foot_y=list(ywid), foot_width=ywid[1] - ywid[0], covers_wheel_line=bool(covers),
                       slant_axis=float(np.linalg.norm(ax - p)), slant_min=float(t.min()), slant_max=float(t.max()))
            for ln, tl in LAT.items():
                for dn, a in DEC.items():
                    rec[f'stop {ln} {dn}'] = stop_dist(V, tl, a)
                    rec[f'margin {ln} {dn}'] = L_near - stop_dist(V, tl, a) if covers else None
                    rec[f'vmax {ln} {dn}'] = vmax(L_near, tl, a) if covers else None
            # crest false-cliff: ground ahead drops away at 10 deg starting under the sensor
            hz = p[2] - zg
            dh = math.hypot(ax[0] - p[0], ax[1] - p[1]) * math.tan(math.radians(10))
            pitch_ax = math.asin(-R[2, 0])
            rec['crest10_extra_range'] = dh / math.sin(pitch_ax) if pitch_ax > 0 else None
            cl.append(rec)
            if w == 0.0 or name.startswith('current'):
                print(f'  w{w:+.3f} lift {lift:.2f} {name:34s}: h {hz:.3f} axis {L_axis:+.3f} ahead {rec["axis_lateral"]:+.3f} lat;'
                      f' near edge {L_near:+.3f} ahead; foot y {ywid[0]:.3f}..{ywid[1]:.3f} (wheel {contact[1]:.3f}) covers={covers};'
                      f' slant {rec["slant_axis"]:.3f}; crest10 +{(rec["crest10_extra_range"] or 0)*1000:.0f} mm;'
                      f' margin nominal/ramp {rec["margin nominal 65 ms driver ramp 0.6"] if covers else "n/a"}')
    if w == 0.0:
        print(f'  stop distance at {V} m/s: ' + ', '.join(f'{ln}+{dn}: {stop_dist(V, tl, a)*1000:.0f} mm'
                                                       for ln, tl in LAT.items() for dn, a in DEC.items()))
res['cliff'] = cl

# proposed cliff pose in the arm frame (for the xacro)
T = rob.fk(q_of(0.0, 0.0))
for c, side in (('fl', 'left'), ('fr', 'right'), ('bl', 'left'), ('br', 'right')):
    arm = T[f'{side}_arm']
    S = T[f'tof_{c}_cliff_link']
    wheel = T[f'{LEG[c]}_wheel'][:3, 3]
    p = np.array([S[0, 3], wheel[1], S[2, 3]])
    pa = (np.linalg.inv(arm) @ np.append(p, 1))[:3]
    print(f'  proposed tof_{c}_cliff_link in {side}_arm: xyz {pa.round(5)}')
    res.setdefault('cliff_arm_xyz', {})[c] = list(pa)

# robot parts inside the proposed cliff cones and the v2 obstacle cones (any width / lift / steer)
print('  robot parts inside the proposed cones (closer than the ground):')
hits = {}
for lift in (0.0, 0.08):
    for w in (-0.120, 0.0, 0.108):
        for steer in (0.0, math.pi / 2, -math.pi / 2):
            T = rob.fk(q_of(w, lift, steer))
            ms = [(n, t.reshape(-1, 3)) for _, n, t in rob.meshes(T)]
            for c in LEG:
                wheel = T[f'{LEG[c]}_wheel'][:3, 3]
                S = T[f'tof_{c}_cliff_link']
                yaw = 0.0 if c[0] == 'f' else math.pi
                Rb = T['base_link'][:3, :3]
                for kind, p, R, half in (
                        ('cliff_v2', np.array([S[0, 3], wheel[1], S[2, 3]]), Rb @ rpy_matrix(0, math.radians(60), yaw), 7.5),
                        ('obstacle_v2', T[f'tof_{c}_obstacle_link'][:3, 3],
                         T[f'tof_{c}_obstacle_link'][:3, :3] @ rpy_matrix(0, math.radians(-4 - 15), 0), 10.0)):
                    for n, pts in ms:
                        q = (pts - p) @ R
                        r = np.linalg.norm(q, axis=1)
                        ang = np.degrees(np.arccos(np.clip(q[:, 0] / np.maximum(r, 1e-9), -1, 1)))
                        sel = (ang < half * math.sqrt(2)) & (r > 0.01) & (r < 1.0)
                        if sel.any():
                            k = (c, kind, n)
                            hits[k] = min(hits.get(k, 9), float(r[sel].min()))
for k, v in sorted(hits.items()):
    print(f'    {k}: {v*1000:.0f} mm')
if not hits:
    print('    none')
res['cone_hits'] = {f'{a}_{b}:{n}': v for (a, b, n), v in hits.items()}

# ------------------------------------------------------------------ 5. IMU
print('\n== 5. IMU lever arms ==')
T0 = rob.fk(q_of(0.0, 0.0))
Bi = np.linalg.inv(T0['base_link'])
imu = (Bi @ T0['imu_link'])[:3, 3]
ms = {n: t.reshape(-1, 3) for _, n, t in rob.meshes(T0)}
src = {}
for n, pts in ms.items():
    if any(k in n for k in ('_drive_', 'leadscrew', 'E_stop', 'Lidar_L2', 'legFL_steer', 'legBR_steer')):
        c = (Bi @ np.append(pts.mean(0), 1))[:3]
        dmin = np.linalg.norm((Bi[:3, :3] @ pts.T).T + Bi[:3, 3] - imu, axis=1).min()
        src[n] = dict(centroid_mm=list(c * 1000), min_dist_mm=float(dmin * 1000))
        print(f'  {n:24s} centroid {np.round(c*1000)} mm, nearest point {dmin*1000:.0f} mm from imu_link')
res['imu_sources'] = src
cog = {}
for lift in (0.0, 0.08):
    T = rob.fk(q_of(0.0, lift))
    m, c = rob.cog(T)
    cog[lift] = (np.linalg.inv(T['base_link']) @ np.append(c, 1))[:3]
print(f'  CoG in base_link: lift 0 {np.round(cog[0.0]*1000,1)}, lift 80 {np.round(cog[0.08]*1000,1)} mm')
spots = {'current (under-tray)': np.array([0, 0, -0.0495]), 'base_link (chassis floor plate)': np.array([0, 0, 0.0]),
         'proposed: floor plate + 30 mm stand-off': np.array([0, 0, 0.030])}
# rigid body: a_imu = a_ref + alpha x r + w x (w x r); gyro rates are the same everywhere on a rigid body.
cases = {'yaw 2 rad/s steady': (np.array([0, 0, 2.0]), np.zeros(3)),
         'roll/pitch 1 rad/s': (np.array([1.0, 1.0, 0]) / math.sqrt(2), np.zeros(3)),
         'bump: pitch accel 20 rad/s^2': (np.zeros(3), np.array([0, 20.0, 0])),
         'step-down: roll accel 20 rad/s^2': (np.zeros(3), np.array([20.0, 0, 0]))}
imu_tab = []
for sn, s in spots.items():
    for lift in (0.0, 0.08):
        for ref_n, ref in (('CoG', cog[lift]), ('base_link', np.zeros(3))):
            r = s - ref
            row = dict(spot=sn, lift=lift, ref=ref_n, r_mm=list(r * 1000))
            for cn, (wv, al) in cases.items():
                a = np.cross(al, r) + np.cross(wv, np.cross(wv, r))
                row[cn] = float(np.linalg.norm(a))
                row[cn + ' tilt_deg'] = math.degrees(math.atan2(np.linalg.norm(a[:2]), 9.81))
            imu_tab.append(row)
            print(f'  {sn:40s} lift {lift:.2f} vs {ref_n:9s} r={np.round(r*1000,1)} mm: ' +
                  ', '.join(f'{cn} {row[cn]:.3f} m/s^2 ({row[cn + " tilt_deg"]:.2f} deg)' for cn in cases))
res['imu'] = imu_tab
json.dump(res, open(os.path.join(OUT, 'tof_imu.json'), 'w'), indent=1, default=float)
