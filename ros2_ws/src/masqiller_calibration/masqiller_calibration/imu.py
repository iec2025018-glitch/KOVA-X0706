"""IMU calibration maths (3 x BMI088 on the IMU plate).

Bench (plate on a cube jig, 6 static positions, each plate axis up and down):
    a = S R_mis R_nom^T g_plate + b       (S = diag accel scale, R_mis = small chip misalignment on the plate)
    per plate axis k: A_k = (a(+k) - a(-k)) / 2g = S R_mis R_nom^T e_k ;  M = [A_x A_y A_z] R_nom = S R_mis
    -> scale s_i = |row i of M|, R_mis = S^-1 M (orthonormalised), bias b = mean_k (a(+k) + a(-k)) / 2
    gyro bias = mean over the 6 positions (the Earth rate cancels between opposite positions).
Body (IMU plate on the robot): static poses with chassis roll/pitch (inclinometer) + slow rotations (spin in place,
lift tilts) -> per unit a Wahba problem  b_k = R_bu u_k  for gravity directions and integrated rotation vectors.
"""
import math

import numpy as np

from .geom import exp_so3, log_so3, rpy_to_R, R_to_rpy, wahba, rot_angle_deg
from .nominal import G, IMU_UNITS, imu_mount

AXES = {'+x': (0, 1), '-x': (0, -1), '+y': (1, 1), '-y': (1, -1), '+z': (2, 1), '-z': (2, -1)}


def bench_solve(poses):
    """poses: {'+x': {unit: dict(acc=(3,), gyro=(3,), acc_std=(3,), n=int)}, ...} (all six needed).
    Returns {unit: dict(acc_bias, acc_scale, gyro_bias, R_mis (unit->plate correction), residual)}"""
    out = {}
    for u in IMU_UNITS:
        R_nom, _ = imu_mount(u)
        A = np.zeros((3, 3)); bs = []
        for ax in range(3):
            up = poses['+' + 'xyz'[ax]][u]['acc']; dn = poses['-' + 'xyz'[ax]][u]['acc']
            A[:, ax] = (np.asarray(up) - np.asarray(dn)) / (2 * G)
            bs.append((np.asarray(up) + np.asarray(dn)) / 2)
        M = A @ R_nom
        s = np.linalg.norm(M, axis=1)
        U, _S, Vt = np.linalg.svd(M / s[:, None]); R_mis = U @ Vt
        b = np.mean(bs, axis=0)
        gyro = np.mean([poses[k][u]['gyro'] for k in AXES], axis=0)
        # residual of the 6 positions with the fitted model
        res = []
        for k, (ax, sg) in AXES.items():
            g_unit = R_nom.T @ (sg * G * np.eye(3)[ax])
            pred = s * (R_mis @ g_unit) + b
            res.append(np.asarray(poses[k][u]['acc']) - pred)
        out[u] = dict(acc_bias=b, acc_scale=s, gyro_bias=gyro, R_mis=R_mis,
                      mis_deg=rot_angle_deg(R_mis), residual_rms=float(np.sqrt(np.mean(np.square(res)))),
                      bias_spread=float(np.max(np.std(bs, axis=0))))
    return out


def correct_acc(a, bias, scale):
    return (np.asarray(a) - bias) / scale


def body_gravity(roll, pitch):
    """specific force direction (unit, 'up') in the body frame for chassis roll / pitch."""
    return np.array([-math.sin(pitch), math.sin(roll) * math.cos(pitch), math.cos(roll) * math.cos(pitch)])


def integrate_gyro(t, w, bias):
    """rotation (start -> end, in the unit frame) from gyro samples; returns the rotation vector."""
    R = np.eye(3)
    for i in range(1, len(t)):
        dt = t[i] - t[i - 1]
        if dt <= 0 or dt > 0.1:
            continue
        R = R @ exp_so3(0.5 * (w[i] + w[i - 1] - 2 * bias) * dt)
    return log_so3(R)


def body_solve(static, motions, bench=None, w_rot=1.0):
    """static: list of dict(name, roll, pitch, units={u: dict(acc, gyro, n)}); the gyro bias comes from the static poses.
    motions: list of dict(name, body_rotvec (3,) or None, body_axis (3,) or None, units={u: dict(t, gyro)}).
    bench: bench_solve() result (accel bias/scale applied) or None.
    Returns per unit dict(R_bu, rpy, gyro_bias, mis_vs_nominal_deg, residual_deg, sv)."""
    out = {}
    for u in IMU_UNITS:
        R_nom, xyz = imu_mount(u)
        bb = bench[u] if bench else dict(acc_bias=np.zeros(3), acc_scale=np.ones(3))
        gb = np.mean([s['units'][u]['gyro'] for s in static], axis=0)
        B, U, W, kinds = [], [], [], []
        for s in static:
            f = correct_acc(s['units'][u]['acc'], bb['acc_bias'], bb['acc_scale'])
            B.append(body_gravity(s['roll'], s['pitch'])); U.append(f / np.linalg.norm(f)); W.append(1.0); kinds.append(s['name'])
        for m in motions:
            phi_u = integrate_gyro(m['units'][u]['t'], m['units'][u]['gyro'], gb)
            ang = np.linalg.norm(phi_u)
            if ang < math.radians(3):
                continue
            if m.get('body_rotvec') is not None:
                pb = np.asarray(m['body_rotvec'], float)
            else:                                   # axis known, sign / size from the data (spin about the vertical)
                ax = np.asarray(m['body_axis'], float); ax /= np.linalg.norm(ax)
                pb = ax * np.sign(ax @ (R_nom @ phi_u)) * ang
            if np.linalg.norm(pb) < 1e-6:
                continue
            B.append(pb / np.linalg.norm(pb)); U.append(phi_u / ang)
            W.append(w_rot * min(ang / 0.3, 3.0)); kinds.append(m['name'])
        R, sv = wahba(B, U, W)
        res = [math.degrees(math.acos(max(-1, min(1, float(b @ (R @ uu)))))) for b, uu in zip(B, U)]
        out[u] = dict(R_bu=R, rpy=R_to_rpy(R), xyz=xyz, gyro_bias=gb, sv=sv,
                      mis_vs_nominal_deg=rot_angle_deg(R_nom.T @ R),
                      mis_vs_nominal_rpy_deg=np.degrees(R_to_rpy(R_nom.T @ R)),
                      residual_deg=dict(zip(kinds, [round(r, 4) for r in res])))
    # relative misalignment between units (what the fusion's voting sees)
    for u in IMU_UNITS:
        out[u]['rel_to_a_deg'] = rot_angle_deg(out['a']['R_bu'].T @ out[u]['R_bu'])
    return out


def rpy_list(R):
    return [float(v) for v in R_to_rpy(R)]


def R_of(rpy):
    return rpy_to_R(rpy)


def chassis_attitude(arr, imu_cal, units=None):
    """chassis (roll, pitch) [rad] from the mean accelerometer of a still recording (rosio.imu_arrays layout:
    imu_<u>_a) and a calib_imu.py robot-solve result (imu.yaml: per unit rpy = mount in base_link, acc_bias, acc_scale).
    The calibrated IMU is the robot's own inclinometer once its mount is known.  Returns (roll, pitch, per-unit spread deg)."""
    ups = []
    for u, cal in imu_cal['units'].items():
        if units and u not in units:
            continue
        a = np.asarray(arr.get(f'imu_{u}_a', np.zeros((0, 3))), float).reshape(-1, 3)
        if len(a) < 10:
            continue
        f = correct_acc(a.mean(0), np.asarray(cal.get('acc_bias', np.zeros(3)), float), np.asarray(cal.get('acc_scale', np.ones(3)), float))
        ups.append(rpy_to_R(cal['rpy']) @ (f / np.linalg.norm(f)))
    if not ups:
        raise ValueError('no IMU samples in the recording')
    U = np.array(ups); up = U.mean(0); up /= np.linalg.norm(up)
    spread = max(math.degrees(math.acos(max(-1.0, min(1.0, float(v @ up))))) for v in U)
    return math.atan2(up[1], up[2]), math.atan2(-up[0], math.hypot(up[1], up[2])), spread
