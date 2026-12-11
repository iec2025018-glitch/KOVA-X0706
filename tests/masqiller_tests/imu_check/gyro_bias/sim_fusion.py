"""Replay the dev1 motion through imu_fusion.TripleImu (unchanged) with the URDF BMI088 offsets + noise."""
import json, sys, math, numpy as np
sys.dont_write_bytecode = True
sys.path.insert(0, '/home/asus_kash/ros2_ws/src/masqiller_description/scripts')
from imu_fusion import TripleImu, rpy_matrix
gt = np.array(sorted([json.loads(l)[1:] for l in open('/home/asus_kash/swerve_metrics/masqiller_tests/loc/data/dev1.jsonl') if l.startswith('["gt"')]))
t = gt[:, 0]; yaw = np.unwrap(gt[:, 6])
def build(t0, t1, rate=200.0):
    ts = np.arange(t0, t1, 1 / rate)
    wz = np.interp(ts, t[1:], np.diff(yaw) / np.diff(t))
    wz = np.convolve(wz, np.ones(5) / 5, 'same')
    vx = np.interp(ts, t[1:], np.diff(gt[:, 1]) / np.diff(t)); vy = np.interp(ts, t[1:], np.diff(gt[:, 2]) / np.diff(t))
    return ts, wz, vx, vy
Rm = [rpy_matrix(0, 0, 0), rpy_matrix(0, 0, math.pi / 2), rpy_matrix(0, -math.pi / 2, -math.pi / 2)]
lev = [np.array([0, 0, 0.03]), np.array([0, 0.03, 0.03]), np.array([0, -0.03, 0.03])]
BG = [np.array([0.0224831, 0.0252976, 0.00115778]), np.array([0.0408087, -0.011569, 0.0068916]), np.array([0.00165297, 0.021817, -0.0162556])]
BA = [np.array([-0.149952, -0.214211, 0.00614573]), np.array([0.0287377, 0.1638, -0.275]), np.array([0.194638, -0.0508288, -0.0512909])]
SG, SA = 0.00345558, 0.0242702
def run(t_start, seed=0, **kw):
    rng = np.random.default_rng(seed)
    core = TripleImu(Rm, lev, **kw)
    ts, wz, vx, vy = build(t_start, t[-1])
    out = np.zeros(len(ts)); stillf = np.zeros(len(ts), bool)
    for k in range(len(ts)):
        w_b = np.array([0, 0, wz[k]]); a_b = np.array([0, 0, 9.80665])
        gy = [Rm[i].T @ w_b + BG[i] + rng.normal(0, SG, 3) for i in range(3)]
        ac = [Rm[i].T @ a_b + BA[i] + rng.normal(0, SA, 3) for i in range(3)]
        r = core.step(gy, ac)
        out[k] = r[0][2] - wz[k]; stillf[k] = core.still
    return ts, out, stillf, core
if __name__ == '__main__':
    for seed in range(3):
        ts, e, s, core = run(7.2, seed)
        drv = ts >= 11.244
        print(f'seed {seed}: fused z error while driving mean {e[drv].mean():+.5f} rad/s; still samples before drive {s[~drv].sum()}, during {s[drv].sum()}; bias z per unit {[round(b[2],5) for b in core.bias]}')
