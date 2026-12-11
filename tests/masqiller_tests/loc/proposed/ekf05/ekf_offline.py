#!/usr/bin/env python3
"""Offline replay of robot_localization's EKF (ekf_node, two_d_mode) on recorded loc runs, for config studies.

  python3 -B ekf_offline.py <TAG> [--validate] [--study] [--json out.json]

Re-implements what ekf_node does with our configs (robot_localization 3.x, ekf.cpp / filter_base.cpp / ros_filter.cpp):
  * state in 2D mode: x y yaw vx vy vyaw ax ay (z, roll, pitch, vz, vroll, vpitch, az pinned to 0, as forceTwoD does);
  * predict: omnidirectional model with acceleration, Jacobian incl. the yaw partials, P = F P F' + Q * dt;
  * correct: measured sub-vector of each message, its covariance sub-block (diagonal < 1e-9 clamped to 1e-9, negative
    -> abs), Mahalanobis gate innov' (HPH'+R)^-1 innov >= thr^2 -> rejected, Joseph-form update;
  * messages processed in stamp order (= smooth_lagged_data with a 1 s history; no message in these runs is later);
  * pose measurements: yaw innovation wrapped; differential=false, relative=false (pose taken as is).
Inputs: cache/<TAG>_ekfin.npz from extract_bag.py (bags have every EKF input). dev1 has no bag: --synthetic builds
it from data/dev1.jsonl (/odom_slip twist logged at 10 Hz, repeated to 100 Hz; /lidar_odom twist+pose) plus a gyro
= ground-truth yaw rate + the measured fused-gyro bias (+0.00402 rad/s) + BMI088 white noise at 200 Hz.
Metrics: analyze.metrics (the loc study's drift10 / yaw10 / yaw_end), window SEG:main.
"""
import json
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
LOC = os.path.abspath(os.path.join(HERE, '..', '..'))
sys.path.insert(0, LOC)
import analyze  # noqa: E402

# 15-state process noise diagonal of ekf.yaml / ekf_fused.yaml, reduced to the 2D states
Q_DIAG = dict(x=0.05, y=0.05, yaw=0.06, vx=0.025, vy=0.025, vyaw=0.02, ax=0.01, ay=0.01)
S = ['x', 'y', 'yaw', 'vx', 'vy', 'vyaw', 'ax', 'ay']
I_ = {k: i for i, k in enumerate(S)}
N = len(S)


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


class EKF:
    def __init__(self, q=None):
        self.x = np.zeros(N)
        self.P = np.eye(N) * 1e-9
        qd = dict(Q_DIAG, **(q or {}))
        self.Q = np.diag([qd[k] for k in S])
        self.t = None
        self.rej = {}
        self.n = {}

    def predict(self, t):
        if self.t is None:
            self.t = t
            return
        dt = t - self.t
        if dt <= 0:
            return
        x = self.x
        yaw, vx, vy, ax, ay = x[2], x[3], x[4], x[6], x[7]
        c, s = math.cos(yaw), math.sin(yaw)
        F = np.eye(N)
        F[0, 3], F[0, 4], F[0, 6], F[0, 7] = c * dt, -s * dt, 0.5 * c * dt * dt, -0.5 * s * dt * dt
        F[1, 3], F[1, 4], F[1, 6], F[1, 7] = s * dt, c * dt, 0.5 * s * dt * dt, 0.5 * c * dt * dt
        F[2, 5] = dt
        F[3, 6] = dt
        F[4, 7] = dt
        J = F.copy()
        J[0, 2] = (-s * vx - c * vy) * dt + 0.5 * (-s * ax - c * ay) * dt * dt
        J[1, 2] = (c * vx - s * vy) * dt + 0.5 * (c * ax - s * ay) * dt * dt
        self.x = F @ x
        self.x[2] = wrap(self.x[2])
        self.P = J @ self.P @ J.T + self.Q * dt
        self.t = t

    def correct(self, name, idx, z, R, thr=None):
        R = np.array(R, float).copy()
        for i in range(len(idx)):
            if R[i, i] < 0:
                R[i, i] = -R[i, i]
            if R[i, i] < 1e-9:
                R[i, i] = 1e-9
        H = np.zeros((len(idx), N))
        for r, i in enumerate(idx):
            H[r, i] = 1.0
        inn = np.asarray(z, float) - H @ self.x
        for r, i in enumerate(idx):
            if i == 2:
                inn[r] = wrap(inn[r])
        Sm = H @ self.P @ H.T + R
        Si = np.linalg.inv(Sm)
        self.n[name] = self.n.get(name, 0) + 1
        if thr is not None and float(inn @ Si @ inn) >= thr * thr:
            self.rej[name] = self.rej.get(name, 0) + 1
            return False
        K = self.P @ H.T @ Si
        self.x = self.x + K @ inn
        self.x[2] = wrap(self.x[2])
        A = np.eye(N) - K @ H
        self.P = A @ self.P @ A.T + K @ R @ K.T
        return True


# ------------------------------------------------------------------------------------------------ inputs
def load_inputs(tag, synthetic=False, seed=0):
    if not synthetic:
        D = np.load(os.path.join(HERE, 'cache', f'{tag}_ekfin.npz'))
        return {k: D[k] for k in D.files}
    gt, pose, tw, *_ = analyze.load(os.path.join(LOC, 'data', f'{tag}.jsonl'))
    out = {}
    # odometry: [t, vx, vy, wz, Ctw 9, x, y, yaw, Cpose 9]
    for topic, rep in (('/odom_slip', 10), ('/odom', 10), ('/lidar_odom', 1)):
        if topic not in tw:
            continue
        T = tw[topic]
        rows = []
        P = pose.get(topic)
        for k, r in enumerate(T):
            t, vx, vy, wz, cxx, cyy, czz, cxy = r[:8]
            Ct = [cxx, cxy, 0, cxy, cyy, 0, 0, 0, czz]
            if P is not None and len(P):
                j = min(np.searchsorted(P[:, 0], t), len(P) - 1)
                px, py, pyaw = P[j, 1:4]
            else:
                px = py = pyaw = 0.0
            Cp = [4e-6, 0, 0, 0, 4e-6, 0, 0, 0, 1e-6]   # typical LO per-scan registration covariance (dev2/dev3 medians)
            dt_next = (T[k + 1, 0] - t) if k + 1 < len(T) else 0.1
            for m in range(rep):
                rows.append([t + m * dt_next / rep, vx, vy, wz, *Ct, px, py, pyaw, *Cp])
        out[topic] = np.array(rows)
    rng = np.random.default_rng(seed)
    t0 = max(gt[0, 0], out['/odom_slip'][0, 0])
    tt = np.arange(t0, gt[-1, 0], 0.005)
    yaw = np.unwrap(gt[:, 6])
    h = 0.005
    wz_gt = (np.interp(tt + h, gt[:, 0], yaw) - np.interp(tt - h, gt[:, 0], yaw)) / (2 * h)
    wz = wz_gt + 0.00402 + rng.normal(0, math.sqrt(2.99e-6), len(tt))
    z = np.zeros(len(tt))
    out['/imu/data_fused'] = np.column_stack([tt, z, z, wz, np.full(len(tt), 2.99e-6), z, z, z + 9.8, z, z, z,
                                              z - 1, z])
    return out


# ------------------------------------------------------------------------------------------------ configs
# a source: topic, twist fields (subset of vx, vy, vyaw), pose fields (subset of x, y, yaw), thresholds, and
# input transforms that emulate node-side changes (covariance scale per axis, gyro bias removed / added)
def src(topic, twist=('vx', 'vy', 'vyaw'), pose=(), twist_thr=None, pose_thr=None, tw_scale=(1, 1, 1), pose_scale=1.0):
    return dict(topic=topic, twist=twist, pose=pose, twist_thr=twist_thr, pose_thr=pose_thr, tw_scale=tw_scale,
                pose_scale=pose_scale)


def current(sources=('slip', 'lidar', 'visual')):
    """ekf_fused.yaml as it is (and the eval variants built from it by fused_localization.ekf_params)."""
    S_ = {'slip': src('/odom_slip', twist_thr=6.0), 'lidar': src('/lidar_odom', twist_thr=4.0),
          'visual': src('/visual_odom', twist_thr=4.0)}
    return dict(odom=[S_[s] for s in sources], imu=dict(topic='/imu/data_fused', bias_sub=0.0, var_scale=1.0))


def run(inp, cfg, q=None):
    ev = []
    for s in cfg['odom']:
        A = inp.get(s['topic'])
        if A is None or len(A) == 0:
            continue
        for r in A:
            ev.append((r[0], 1, s, r))
    imu = cfg.get('imu')
    if imu:
        A = inp[imu['topic']]
        for r in A:
            ev.append((r[0], 0, imu, r))
    ev.sort(key=lambda e: (e[0], e[1]))
    f = EKF(q)
    traj = []
    last_out = -1.0
    for t, kind, s, r in ev:
        f.predict(t)
        if kind == 0:
            wz = r[3] - s.get('bias_sub', 0.0)
            f.correct('imu', [5], [wz], [[r[4] * s.get('var_scale', 1.0)]], s.get('thr'))
        else:
            Ct = np.array(r[4:13]).reshape(3, 3)
            sc = np.sqrt(np.array(s['tw_scale'], float))
            Ct = Ct * np.outer(sc, sc)
            if s['twist']:
                m = [('vx', 'vy', 'vyaw').index(k) for k in s['twist']]
                f.correct(s['topic'] + '/tw', [I_[k] for k in s['twist']], np.array(r[1:4])[m],
                          Ct[np.ix_(m, m)], s['twist_thr'])
            if s['pose']:
                Cp = np.array(r[16:25]).reshape(3, 3) * s['pose_scale']
                m = [('x', 'y', 'yaw').index(k) for k in s['pose']]
                f.correct(s['topic'] + '/pose', [I_[k] for k in s['pose']], np.array(r[13:16])[m],
                          Cp[np.ix_(m, m)], s['pose_thr'])
        if t - last_out >= 0.02:
            traj.append([t, f.x[0], f.x[1], f.x[2]])
            last_out = t
    return np.array(traj), dict(rejected=f.rej, n=f.n)


def windows(tag):
    gt, pose, tw, info, pats, segs, ws = analyze.load(os.path.join(LOC, 'data', f'{tag}.jsonl'))
    return gt, pose, analyze.windows(pats, segs)


def score(gt, traj, wins, which=('SEG:main',)):
    out = {}
    for name, t0, t1 in wins:
        if name in which:
            m = analyze.metrics(gt, traj, t0, t1)
            out[name] = {k: m[k] for k in ('drift10', 'drift10_max', 'yaw10', 'yaw_end', 'end_m')}
    return out


if __name__ == '__main__':
    tag = sys.argv[1]
    synthetic = '--synthetic' in sys.argv
    inp = load_inputs(tag, synthetic)
    gt, pose, wins = windows(tag)
    if '--validate' in sys.argv:
        live = {'e_slip': '/odometry/e_slip', 'e_slip_lidar': '/odometry/e_slip_lidar',
                'e_slip_vis': '/odometry/e_slip_vis', 'fused': '/odometry/fused'}
        srcs = {'e_slip': ('slip',), 'e_slip_lidar': ('slip', 'lidar'), 'e_slip_vis': ('slip', 'visual'),
                'fused': ('slip', 'lidar', 'visual')}
        for name, topic in live.items():
            if topic not in pose:
                continue
            traj, st = run(inp, current(srcs[name]))
            a = score(gt, pose[topic], wins)['SEG:main']
            b = score(gt, traj, wins)['SEG:main']
            print(f'{name:13s} live  {a}\n{"":13s} replay {b}  rej {st["rejected"]}')
