#!/usr/bin/env python3
"""Triple BMI088 placement: lever arm of each unit from the CoG (all widths, lift 0 / 80 mm), rigid-body
acceleration error at typical rates, and distance to the drive / steer / lift motors and the E-stop."""
import json, math, os, sys
import numpy as np
sys.path.insert(0, os.path.expanduser('~/ros2_ws/src/masqiller_bringup/tools'))
from sensor_audit import Robot, q_of  # noqa: E402
IMU = {'a (identity)': (0.0, 0.0, 0.030), 'b (90 deg about z)': (0.0, 0.030, 0.030), 'c (x->z, y->x, z->y)': (0.0, -0.030, 0.030),
       'old imu_link (under-tray)': (0.0, 0.0, -0.0495)}
rob = Robot(); res = {}
cases = {'yaw 2 rad/s': (np.array([0, 0, 2.0]), np.zeros(3)), 'roll+pitch 1 rad/s': (np.array([1.0, 1.0, 0]) / math.sqrt(2), np.zeros(3)),
         'bump 20 rad/s^2 pitch': (np.zeros(3), np.array([0, 20.0, 0])), 'bump 20 rad/s^2 roll': (np.zeros(3), np.array([20.0, 0, 0]))}
for w in (-0.120, 0.0, 0.108):
    for lift in (0.0, 0.08):
        T = rob.fk(q_of(w, lift)); Bi = np.linalg.inv(T['base_link'])
        m, c = rob.cog(T); cog = (Bi @ np.append(c, 1))[:3]
        for k, p in IMU.items():
            r = np.array(p) - cog
            row = dict(r_mm=list(r * 1000), norm_mm=float(np.linalg.norm(r) * 1000))
            for cn, (wv, al) in cases.items():
                row[cn] = float(np.linalg.norm(np.cross(al, r) + np.cross(wv, np.cross(wv, r))))
            res[f'{k}|w{w:+.3f}|lift{lift:.2f}'] = row
            if w == 0.0:
                print(f'{k:28s} lift {lift:.2f}: r = {np.round(r*1000,1)} mm |r| {row["norm_mm"]:.1f} mm; ' +
                      ', '.join(f'{cn} {row[cn]:.3f} m/s^2' for cn in cases))
T = rob.fk(q_of(0.0, 0.0)); Bi = np.linalg.inv(T['base_link'])
pts = {n: (t.reshape(-1, 3) @ Bi[:3, :3].T + Bi[:3, 3]) for _, n, t in rob.meshes(T)}
for k, p in IMU.items():
    d = {grp: min(np.linalg.norm(v - np.array(p), axis=1).min() for n, v in pts.items() if key in n)
         for grp, key in (('drive motor', '_drive_'), ('steer module', '_steer_'), ('lift leadscrew', 'leadscrew'), ('E-stop', 'E_stop'))}
    res[f'dist|{k}'] = d
    print(f'{k:28s} nearest: ' + ', '.join(f'{g} {v*1000:.0f} mm' for g, v in d.items()))
json.dump(res, open(os.path.join(os.path.dirname(os.path.abspath(__file__)), 'imu3.json'), 'w'), indent=1)
