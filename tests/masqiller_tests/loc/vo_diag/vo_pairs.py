"""Offline: run VisualOdomCore on saved dev2 frame pairs (fresh core per pair) and compare with GT motion."""
import glob, json, math, os, sys
import cv2, numpy as np
L = '/home/asus_kash/swerve_metrics/masqiller_tests/loc'
sys.path.insert(0, os.path.expanduser('~/ros2_ws/src/masqiller_localization/scripts')); sys.path.insert(0, L)
import analyze
from replay import read_bag, st
from visual_odometry import VisualOdomCore, tf_mat
cv2.setNumThreads(1)
fd = f'{L}/data/dev2_frames'
ci = json.load(open(f'{fd}/camera_info.json'))
K_c = np.array(ci['color']['k']).reshape(3, 3); K_d = np.array(ci['depth']['k']).reshape(3, 3)
PITCH = float(os.environ.get('PITCH', 30))
p = math.radians(PITCH)
R_bl = np.array([[math.cos(p), 0, math.sin(p)], [0, 1, 0], [-math.sin(p), 0, math.cos(p)]])
R_lo = np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]])
T_bc = tf_mat(R_bl @ R_lo, [0.214974, 0.0, 0.12 + 0.386315])
gt = analyze.load(f'{L}/data/dev2.jsonl')[0]
gyro = np.array([(st(m), m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z)
                 for _, m in read_bag(f'{L}/data/dev2_bag', ['/imu/data_fused'])])
def gyroR(t0, t1):
    sel = (gyro[:, 0] > t0) & (gyro[:, 0] <= t1); R = np.eye(3); tp = t0
    for r in gyro[sel]:
        R = R @ cv2.Rodrigues(r[1:4] * (r[0] - tp))[0]; tp = r[0]
    return R
def gtpose(t):
    g = [np.interp(t, gt[:, 0], gt[:, k]) for k in range(1, 7)]
    g[5] = np.interp(t, gt[:, 0], np.unwrap(gt[:, 6]))
    return g
def gtrel(t0, t1):
    a, b = gtpose(t0), gtpose(t1)
    dx, dy = b[0] - a[0], b[1] - a[1]; c, s = math.cos(a[5]), math.sin(a[5])
    return np.array([c * dx + s * dy, -s * dx + c * dy, b[5] - a[5]])
files = sorted(glob.glob(f'{fd}/g_*.png'), key=lambda f: float(os.path.basename(f)[2:-4]))
ts = [float(os.path.basename(f)[2:-4]) for f in files]
def load(i):
    g = cv2.imread(files[i], cv2.IMREAD_GRAYSCALE)
    d = cv2.imread(files[i].replace('/g_', '/d_'), cv2.IMREAD_UNCHANGED).astype(np.float32) * 1e-3
    d[d == 0] = np.nan
    return g, d
params = {}
for a in sys.argv[1:]:
    k, v = a.split('='); params[k] = json.loads(v)
rows = []
for i in range(len(files)):
    for j in range(i + 1, min(i + 4, len(files))):
        dt = ts[j] - ts[i]
        if dt > 2.05: break
        core = VisualOdomCore(K_c, K_d, T_bc, **params)
        g0, d0 = load(i); g1, d1 = load(j)
        o0 = core.process(ts[i], g0, d0, None)
        o1 = core.process(ts[j], g1, d1, gyroR(ts[i], ts[j]))
        ref = gtrel(ts[i], ts[j])
        r = dict(t0=ts[i], dt=round(dt, 2), gt=np.round(ref, 4).tolist(), ok=o1['ok'], why=o1.get('why'),
                 tracked=o1.get('tracked'), inl=o1.get('inliers'))
        if o1['ok']:
            est = o1['twist'] * dt
            r['est'] = np.round(est, 4).tolist()
            r['err_xy'] = round(float(np.hypot(*(est[:2] - ref[:2]))), 4)
            r['err_yaw_deg'] = round(math.degrees(est[2] - ref[2]), 3)
            r['rel_err'] = round(r['err_xy'] / max(np.hypot(*ref[:2]), 1e-3), 3)
        rows.append(r)
json.dump(rows, open(os.environ.get('OUT', 'pairs.json'), 'w'))
bins = [(0, 0.15), (0.15, 0.35), (0.35, 0.65), (0.65, 1.05), (1.05, 2.1)]
for lo, hi in bins:
    s = [r for r in rows if lo < r['dt'] <= hi]
    if not s: continue
    ok = [r for r in s if r['ok']]
    gtd = np.mean([np.hypot(*r['gt'][:2]) for r in s]); gty = np.mean([abs(math.degrees(r['gt'][2])) for r in s])
    why = {}
    for r in s:
        if not r['ok']: why[r['why']] = why.get(r['why'], 0) + 1
    print(f"dt {lo:.2f}-{hi:.2f}s n={len(s):3d} gt |d|={gtd:.3f}m |dyaw|={gty:5.1f}deg  ok={len(ok)/len(s):.2f}"
          + (f"  med err_xy={np.median([r['err_xy'] for r in ok])*1000:.1f}mm  rel={np.median([r['rel_err'] for r in ok]):.3f}"
             f"  med|err_yaw|={np.median([abs(r['err_yaw_deg']) for r in ok]):.3f}deg  max|err_yaw|={max(abs(r['err_yaw_deg']) for r in ok):.2f}" if ok else '')
          + f"  fails={why}")
