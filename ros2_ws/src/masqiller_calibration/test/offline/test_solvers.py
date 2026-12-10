#!/usr/bin/env python3
"""Offline self-test of the calibration solvers on synthetic data with known truth (no ROS, no Gazebo).
  python3 test_solvers.py      -> one line per solver, PASS/FAIL"""
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.realpath(__file__)), '..', '..'))
from masqiller_calibration import imu as I  # noqa: E402
from masqiller_calibration.geom import exp_so3, rot_angle_deg, rpy_to_R, se2, se2_log  # noqa: E402
from masqiller_calibration.nominal import G, imu_mount  # noqa: E402

rng = np.random.default_rng(3)
ok_all = True


def report(name, ok, msg):
    global ok_all
    ok_all &= ok
    print(f'{"PASS" if ok else "FAIL"} {name}: {msg}')


def t_imu():
    truth = {}
    for u in 'abc':
        R_nom, _ = imu_mount(u)
        R_mis = exp_so3(np.radians(rng.normal(0, 1.0, 3)))
        truth[u] = dict(b=rng.uniform(-0.25, 0.25, 3), s=1 + rng.uniform(-0.01, 0.01, 3), gb=np.radians(rng.uniform(-1, 1, 3)),
                        R_bu=R_mis @ R_nom, R_nom=R_nom)
    # bench: plate axis up, the chip misalignment is part of R_bu (plate = body)
    poses = {}
    for k, (ax, sg) in I.AXES.items():
        poses[k] = {}
        for u, t in truth.items():
            g_u = t['R_bu'].T @ (sg * G * np.eye(3)[ax])
            poses[k][u] = dict(acc=t['s'] * g_u + t['b'] + rng.normal(0, 0.0005, 3), gyro=t['gb'] + rng.normal(0, 1e-5, 3))
    B = I.bench_solve(poses)
    eb = max(np.abs(B[u]['acc_bias'] - truth[u]['b']).max() for u in 'abc')
    es = max(np.abs(B[u]['acc_scale'] - truth[u]['s']).max() for u in 'abc')
    report('imu bench', eb < 0.003 and es < 0.0005, f'max bias err {eb * 1000:.2f} mm/s2, max scale err {es:.5f}')
    # body: static tilts + spin + transitions
    states = [('level', 0, 0), ('nd', 0, 0.28), ('nu', 0, -0.28), ('rr', 0.166, 0), ('rl', -0.166, 0)]
    static = []
    for n, r, p in states:
        units = {}
        for u, t in truth.items():
            f_b = I.body_gravity(r, p) * G
            units[u] = dict(acc=t['s'] * (t['R_bu'].T @ f_b) + t['b'] + rng.normal(0, 0.001, 3), gyro=t['gb'] + rng.normal(0, 1e-5, 3))
        static.append(dict(name=n, roll=r, pitch=p, units=units))
    motions = []
    tt = np.arange(0, 21, 0.005)
    units = {u: dict(t=tt, gyro=np.array([t['R_bu'].T @ np.array([0, 0, 0.3]) + t['gb'] for _ in tt]) + rng.normal(0, 0.003, (len(tt), 3)))
             for u, t in truth.items()}
    motions.append(dict(name='spin', body_axis=np.array([0, 0, 1.0]), units=units))
    res = I.body_solve(static, motions, {u: dict(acc_bias=B[u]['acc_bias'], acc_scale=B[u]['acc_scale']) for u in 'abc'})
    ea = max(rot_angle_deg(res[u]['R_bu'].T @ truth[u]['R_bu']) for u in 'abc')
    report('imu body', ea < 0.05, f'max mounting error {ea:.4f} deg')


def t_steer():
    sys.path.insert(0, os.path.join(os.path.dirname(os.path.realpath(__file__)), '..', '..', 'scripts'))
    import calib_steer_zero as C
    from masqiller_calibration.geom import gauss_newton
    from masqiller_calibration.nominal import module_xy
    d_true = np.radians([1.5, -1.0, -0.5, 2.0]); P = module_xy(0.0)
    legs = []
    for name, (vx, vy, wz), _dur in C.maneuvers(0.15, 0.3):
        th, om = [], []
        for (x, y) in P:
            mx, my = vx - wz * y, vy + wz * x
            a = math.atan2(my, mx); v = math.hypot(mx, my)
            if a > math.pi / 2: a, v = a - math.pi, -v
            if a < -math.pi / 2: a, v = a + math.pi, -v
            th.append(a); om.append(v)
        xi = 1.02 * C.model_twist(th, om, P, d_true) + rng.normal(0, 0.0003, 3)   # 0.3 mm/s twist noise
        legs.append(dict(xi=xi, theta=np.array(th), omr=np.array(om), P=P))

    B = np.array([[1, 1, 1, 1], [1, 1, -1, -1], [1, -1, 1, -1], [1, -1, -1, 1]], float).T
    toe = d_true @ B[:, 3] / 4

    def resid(x):
        r = []
        d = B[:, :3] @ x[:3]
        for k, L in enumerate(legs):
            e = L['xi'] - x[3 + k] * C.model_twist(L['theta'], L['omr'], L['P'], d); r += [e[0], e[1], 0.3 * e[2]]
        return np.array(r)
    x, _c, _r = gauss_newton(resid, np.concatenate([np.zeros(3), np.ones(len(legs))]))
    err = np.degrees(np.abs(B[:, :3] @ x[:3] + B[:, 3] * toe - d_true)).max()
    report('steer model', err < 0.2, f'max offset error {err:.3f} deg with the toe mode given ({math.degrees(toe):.2f} deg; '
           f'driving alone cannot see it)')


def t_width():
    c = np.array(list(np.arange(-0.09, 0.0901, 0.03)) + list(np.arange(0.06, -0.0901, -0.03)))
    d = np.array([1] * 7 + [-1] * 6)
    s, o, b = 1.05, 0.003, 0.004
    y = 0.6 + 2 * (s * c + o) - b * d + rng.normal(0, 0.001, len(c))
    A = np.stack([np.ones_like(c), c, d], 1); sol = np.linalg.lstsq(A, y, rcond=None)[0]
    es, eo, eb = abs(sol[1] / 2 - s), abs((sol[0] - 0.6) / 2 - o), abs(-sol[2] - b)
    report('width fit', es < 0.01 and eo < 0.001 and eb < 0.001, f'scale err {es:.4f}, offset err {eo * 1000:.2f} mm, backlash err {eb * 1000:.2f} mm')


def t_camera():
    import cv2
    from masqiller_calibration.camera import Target, calibrate
    tgt = Target('chessboard', 8, 5, 0.05); obj = tgt.object_points()
    for model, K, D in (('pinhole', np.array([[465.0, 0, 320], [0, 465.0, 240], [0, 0, 1]]), np.array([0.05, -0.1, 0.001, -0.001, 0.0])),
                        ('fisheye', np.array([[286.5, 0, 320], [0, 286.5, 240], [0, 0, 1]]), np.array([0.02, -0.01, 0.003, -0.001]))):
        views = []
        for _k in range(25):
            rv = rng.normal(0, 0.35, 3); rv[2] = rng.normal(0, 0.2)
            tv = np.array([rng.uniform(-0.3, 0.1), rng.uniform(-0.2, 0.05), rng.uniform(0.5, 1.0)])
            if model == 'fisheye':
                ip, _ = cv2.fisheye.projectPoints(obj.reshape(-1, 1, 3).astype(np.float64), rv, tv, K, D.reshape(4, 1))
            else:
                ip, _ = cv2.projectPoints(obj, rv, tv, K, D)
            ip = ip.reshape(-1, 1, 2) + rng.normal(0, 0.1, (len(obj), 1, 2))
            if (ip[..., 0] > 0).all() and (ip[..., 0] < 640).all() and (ip[..., 1] > 0).all() and (ip[..., 1] < 480).all():
                views.append((ip.astype(np.float32), obj))
        res = calibrate(views, (640, 480), model)
        ef = abs(res['K'][0, 0] - K[0, 0]); ec = abs(res['K'][0, 2] - K[0, 2])
        report(f'camera {model}', ef < 2 and ec < 2, f'{len(views)} views, fx err {ef:.2f} px, cx err {ec:.2f} px, rms {res["rms"]:.3f}')


def t_se2():
    T = se2(0.3, -0.1, 0.7); xi = se2_log(T)
    # integrate the constant twist and compare
    x = np.zeros(3); n = 2000
    for _ in range(n):
        c, s = math.cos(x[2]), math.sin(x[2])
        x += np.array([c * xi[0] - s * xi[1], s * xi[0] + c * xi[1], xi[2]]) / n
    report('se2 log', np.abs(x - [0.3, -0.1, 0.7]).max() < 1e-3, f'{x}')


if __name__ == '__main__':
    t_se2(); t_imu(); t_steer(); t_width(); t_camera()
    print('ALL PASS' if ok_all else 'SOME FAILED')
    sys.exit(0 if ok_all else 1)
