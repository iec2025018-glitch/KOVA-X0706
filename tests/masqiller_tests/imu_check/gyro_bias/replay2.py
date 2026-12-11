# usage: python3 -I replay2.py a|b   (a = installed-source imu_fusion, b = patched/imu_fusion.py = proposed/03_gyro_bias.patch)
import sys, math, json, numpy as np
sys.dont_write_bytecode = True
which = sys.argv[1]
sys.path.insert(0, '/home/asus_kash/swerve_metrics/masqiller_tests/imu_check/gyro_bias/patched' if which == 'b' else '/home/asus_kash/ros2_ws/src/masqiller_description/scripts')
from imu_fusion import TripleImu, rpy_matrix
sys.path.append('/home/asus_kash/swerve_metrics/masqiller_tests/imu_check/gyro_bias')
from sim_fusion import build, Rm, lev, BG, BA, SG, SA, t
G = 9.80665
def run(units, t0=7.2, rate=200.0, wheel=False, seed=0, **kw):
    rng = np.random.default_rng(seed)
    R = [u[0] for u in units]; core = TripleImu(R, [u[1] for u in units], rate_hz=rate, **kw)
    ts, wz, vx, vy = build(t0, t[-1], rate)
    still = (np.hypot(vx, vy) < 0.005) & (np.abs(wz) < 0.01)
    e = np.zeros(len(ts))
    for k in range(len(ts)):
        wb = np.array([0, 0, wz[k]]); ab = np.array([0, 0, G])
        gy = [u[0].T @ wb + u[2] + rng.normal(0, u[4], 3) for u in units]
        ac = [u[0].T @ ab + u[3] + rng.normal(0, u[5], 3) for u in units]
        r = core.step(gy, ac, bool(still[k]) if wheel else None) if which == 'b' else core.step(gy, ac)
        e[k] = r[0][2] - wz[k]
    drv = ts >= 11.244
    cal = getattr(core, 'calibrated', None)
    return e[drv].mean(), cal, getattr(core, 'n_learn', None)
tri = [(Rm[i], lev[i], BG[i], BA[i], SG, SA) for i in range(3)]
single = [(np.eye(3), np.zeros(3), np.array([0.0494, 0.0044, -0.0116]), np.array([-0.358, -0.513, 0.178]), 2.44e-3, 1.47e-2)]
out = {}
for name, units, rate in (('triple', tri, 200.0), ('single', single, 100.0)):
    for wheel in ((False, True) if which == 'b' else (False,)):
        r = [run(units, rate=rate, wheel=wheel, seed=s) for s in range(2)]
        out[f'{name}_wheel{int(wheel)}'] = [round(float(np.mean([x[0] for x in r])), 6), r[0][1], r[0][2]]
        print(which, name, 'wheel' if wheel else 'imu-only', 'residual z bias while driving %+.6f rad/s' % np.mean([x[0] for x in r]),
              'calibrated', r[0][1], 'still samples', r[0][2], flush=True)
json.dump(out, open(f'/home/asus_kash/swerve_metrics/masqiller_tests/imu_check/gyro_bias/replay_{which}.json', 'w'))
