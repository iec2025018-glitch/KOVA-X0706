# Does unit c stay FAULTY with the dev2 URDF offsets, before/after patch 03 (and with the patch-04 change)?
import sys, numpy as np, importlib.util
sys.dont_write_bytecode = True
sys.path.append('/home/asus_kash/swerve_metrics/masqiller_tests/imu_check/gyro_bias')
from sim_fusion import build, Rm, lev, BG, BA, SG, SA, t
G = 9.80665
def load(path):
    sp = importlib.util.spec_from_file_location('imf_' + str(abs(hash(path))), path); m = importlib.util.module_from_spec(sp); sp.loader.exec_module(m); return m
print('URDF gyro offsets (chip):', np.round(BG, 4).tolist())
for label, path in (('current', '/home/asus_kash/ros2_ws/src/masqiller_description/scripts/imu_fusion.py'),
                    ('patch03', sys.argv[1]   # imu_fusion.py with 01-03 applied),
                    ('patch04', sys.argv[2]   # imu_fusion.py with 01-04 applied)):
    M = load(path); rng = np.random.default_rng(0)
    core = M.TripleImu(Rm, lev, rate_hz=200.0)
    ts, wz, vx, vy = build(7.2, t[-1], 200.0); still = (np.hypot(vx, vy) < 0.005) & (np.abs(wz) < 0.01)
    eg, ea = [], []
    for k in range(len(ts)):
        wb = np.array([0, 0, wz[k]]); ab = np.array([0, 0, G])
        gy = [Rm[i].T @ wb + BG[i] + rng.normal(0, SG, 3) for i in range(3)]
        ac = [Rm[i].T @ ab + BA[i] + rng.normal(0, SA, 3) for i in range(3)]
        r = core.step(gy, ac, bool(still[k])) if label != 'current' else core.step(gy, ac)
        if ts[k] > 20: eg.append(r[0] - wb); ea.append(r[1] - ab)
    print(f'{label:8s} healthy {core.healthy}  fused gyro err xyz {np.round(np.mean(eg, 0), 4).tolist()} rad/s  fused accel err xyz {np.round(np.mean(ea, 0), 3).tolist()} m/s2')
