"""Run the RECORDED sim messages (31 Dec drive) through the fixed vibration and filter code."""
import os, sys, pickle, numpy as np
sys.path.insert(0, os.path.expanduser('~/ros2_ws/src/swerve_sim_env/scripts/roboterrain'))
from vibration_model import Vibration, blur, shake_cloud
from vib_filter import ImuFilter, Biquad, lowpass
D = pickle.load(open(os.path.expanduser('~/swerve_metrics/sensor_audit_data/rec_20261231.pkl'), 'rb'))['d']
# filter must leave a constant (gravity) untouched even when the coefficients change every sample
f = ImuFilter(20.0, False); y = [f.step([0, 0, 9.81, 0, 0, 0], fs)[2] for fs in [250, 167] * 500]
print('low-pass on constant 9.81 with a jittery rate: max error %.1e m/s2' % max(abs(v - 9.81) for v in y))
g = ImuFilter(20.0, True); rng = np.random.default_rng(0)
y = [g.step([0, 0, 9.81, 0, 0, 0], 200.0, max(0, 57 * min(1, i / 400) + rng.normal(0, 1.0)))[2] for i in range(4000)]
print('low-pass + notch, motor speeding 0 -> 57 Hz with 1 Hz jitter: max error %.1e m/s2' % max(abs(v - 9.81) for v in y))
spread = lambda x: np.sqrt((np.array(x).std(0) ** 2).sum())
for ph in ('vibstill', 'vibdrive'):
    for name in ('/imu/a/data', '/imu/a/data/vib'):
        x = [list(m['a']) + list(m['g']) for m in D[(ph, name)]]
        flt = ImuFilter(20.0, False); z = np.array([flt.step(v, 200.0) for v in x]); x = np.array(x)
        print(f'{ph:8s} {name:16s} accel spread {spread(x[:,:3]):.3f} -> low-pass 20 Hz {spread(z[:,:3]):.3f} m/s2 | gyro {spread(x[:,3:]):.4f} -> {spread(z[:,3:]):.4f} rad/s')
js = D[('drive', '/joint_states')]; m = js[len(js) // 2]
v = Vibration('medium'); v.set_joints(m['name'], m['vel']); px, th = v.blur_px(446.9, 0.01), v.angle_rms()
img = D[('static', '/camera/image_raw')][0]; a = np.frombuffer(img['data'], np.uint8).reshape(img['h'], img['w'], 3)
for p, lab in ((px, f'measured wheel speed, {px:.2f} px'), (v.blur_px(446.9, 0.003), 'same with 3 ms exposure')):
    d = np.abs(blur(a, p).astype(int) - a); print(f'camera blur ({lab}): pixels changed by > 10 of 255: {100 * (d > 10).mean():.2f} %')
c = D[('static', '/lidar/points')][0]; off = [c['fields'][k][0] for k in 'xyz']
q = shake_cloud(c['data'], c['step'], off, np.random.default_rng(1).normal(0, th, 3))
get = lambda raw: np.stack([raw[:, o:o+4].copy().view(np.float32)[:, 0] for o in off], 1)
p0 = get(np.frombuffer(c['data'], np.uint8).reshape(-1, c['step'])); e = np.linalg.norm(get(q) - p0, axis=1); ok = np.isfinite(e)
print(f'lidar wobble at this speed: median point shift {1000*np.median(e[ok]):.2f} mm, max {1000*e[ok].max():.1f} mm ({ok.sum()} points)')
