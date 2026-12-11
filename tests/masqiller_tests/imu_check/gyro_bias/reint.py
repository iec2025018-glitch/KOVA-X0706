"""Offline re-integration of dev1: dead-reckon the wheel body increments (/odom) with a yaw built from
GT yaw + gyro residual bias (+ white noise), optionally blended with the wheel yaw rate (weight k on the gyro).
Writes a copy of dev1.jsonl whose estimator pose records are replaced, then analyze.py gives the standard metrics.
usage: reint.py out.jsonl  name=b_res,k ...   (names replace EST topics in order)"""
import json, sys, math, numpy as np
SRC = '/home/asus_kash/swerve_metrics/masqiller_tests/loc/data/dev1.jsonl'
rows = [json.loads(l) for l in open(SRC)]
gt = np.array(sorted(r[1:] for r in rows if r[0] == 'gt'))
od = np.array(sorted(r[2:] for r in rows if r[0] == 'pose' and r[1] == '/odom'))
ekf = {k: np.array(sorted(r[2:] for r in rows if r[0] == 'pose' and r[1] == k)) for k in ('/odometry/e_odom_fimu', '/odometry/filtered')}
t = od[:, 0]
m = (t >= gt[0, 0]) & (t <= gt[-1, 0]); od = od[m]; t = od[:, 0]
yo = np.unwrap(od[:, 3]); dyo = np.diff(yo)
dpw = np.diff(od[:, 1:3], axis=0)
c, s = np.cos(yo[:-1] + dyo / 2), np.sin(yo[:-1] + dyo / 2)
body = np.stack([c * dpw[:, 0] + s * dpw[:, 1], -s * dpw[:, 0] + c * dpw[:, 1]], 1)   # wheel body increments
ygt = np.interp(t, gt[:, 0], np.unwrap(gt[:, 6]))
def series(yaw_est):
    x, y = [od[0, 1]], [od[0, 2]]
    ym = yaw_est[:-1] + np.diff(yaw_est) / 2
    x = np.r_[x, x[0] + np.cumsum(np.cos(ym) * body[:, 0] - np.sin(ym) * body[:, 1])]
    y = np.r_[y, y[0] + np.cumsum(np.sin(ym) * body[:, 0] + np.cos(ym) * body[:, 1])]
    return x, y
def make(kind, b=0.0, k=1.0, seed=0):
    rng = np.random.default_rng(seed)
    if kind.startswith('ekf:'):                                    # measured EKF yaw minus a bias change
        e = ekf[kind[4:]]; ye = np.interp(t, e[:, 0], np.unwrap(e[:, 3]))
        return ye - b * (t - t[0])
    dy_g = np.diff(ygt) + b * np.diff(t) + rng.normal(0, 2.44e-3 / math.sqrt(100), len(t) - 1) * np.sqrt(np.diff(t))
    dy = k * dy_g + (1 - k) * dyo
    return ygt[0] + np.r_[0, np.cumsum(dy)]
TOPICS = ['/odometry/filtered', '/odometry/e_odom_fimu', '/odometry/e_slip', '/odometry/e_slip_lidar', '/odometry/e_slip_vis', '/odometry/fused']
specs = sys.argv[2:]
rep = {}
for topic, sp in zip(TOPICS, specs):
    kind, b, k = sp.split(',')
    ye = make(kind, float(b), float(k)); x, y = series(ye)
    rep[topic] = [['pose', topic, float(ti), float(xi), float(yi), float(math.atan2(math.sin(a), math.cos(a)))] for ti, xi, yi, a in zip(t, x, y, ye)]
    print(topic, '<-', sp)
with open(sys.argv[1], 'w') as f:
    for r in rows:
        if r[0] == 'pose' and r[1] in rep:
            continue
        f.write(json.dumps(r) + '\n')
    for v in rep.values():
        for r in v:
            f.write(json.dumps(r) + '\n')
