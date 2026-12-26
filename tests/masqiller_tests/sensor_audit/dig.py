import sys, numpy as np
exec(open('analyze.py').read().split("lidar_check('static'); lidar_check('ramp')")[0].split("print('\\n== RATES")[0])
o, Rs = sensor('lidar_link', 'static'); P = np.stack([cloud(m) for m in d[('static', '/lidar/points')]]); r = np.linalg.norm(P, axis=2)
fin = np.isfinite(r).all(0) & (r > 0).all(0); mr = np.where(fin, np.nan_to_num(r, posinf=0).mean(0), 0); u = np.nan_to_num(P[0] / r[0][:, None])
dW = u @ Rs.T; tt, who = W.cast(o, dW); pw = o + dW * mr[:, None]; b = (pw - p) @ R
un = fin & (np.abs(mr - tt) >= 0.02) & ~own(pw, 'static')
print('lidar origin in robot frame', ((o - p) @ R).round(3))
print('unexplained', un.sum(), 'shorter than truth', (mr[un] < tt[un]).sum(), 'longer', (mr[un] > tt[un]).sum())
print('their positions, percentiles 0/10/50/90/100:'); [print('  ', k, np.percentile(b[un, i], [0, 10, 50, 90, 100]).round(3)) for i, k in enumerate('xyz')]
print('  range', np.percentile(mr[un], [0, 10, 50, 90, 100]).round(3), ' true', np.percentile(tt[un], [0, 50, 100]).round(2))
far = un & (np.abs(b[:, :2]).max(1) > 0.6); print('  unexplained farther than 0.6 m from robot axis:', far.sum(), 'median err', np.median((mr - tt)[far]).round(3) if far.any() else '')
ms = (~fin) & (who != ''); raw = r[0][ms]; print('no-return rays: raw values', {str(v): int((raw.astype(str) == str(v)).sum()) for v in set(raw.astype(str))})
# accelerometer while driving: rotate into world with the true attitude, remove gravity
T = np.array([x[:8] for x in tr if x[8] in ('drive',)])
_, Rm = model('static')
for n_, f in (('/imu/data', 'imu_link'),):
    x = d[('drive', n_)]; t = np.array([m['t'] for m in x]); _, Rs0 = sensor(f, 'static'); rel = Rm.T @ Rs0
    acc = []
    for m in x:
        k = np.argmin(np.abs(T[:, 0] - m['t'])); acc.append(qR(T[k, 4:8]) @ rel @ np.array(m['a']) - [0, 0, 9.81])
    h = qR(T[0, 4:8])[:, 0]; s = (T[:, 1:4] - T[0, 1:4]) @ h
    sel = (T[:, 0] >= t[0]) & (T[:, 0] <= t[-1]); tt_, ss = T[sel, 0], s[sel]
    v1 = np.polyfit(tt_[-15:], ss[-15:], 1)[0]; v0 = np.polyfit(tt_[:5], ss[:5], 1)[0]
    pitch = [np.degrees(-np.arcsin(qR(q)[2, 0])) for q in T[:, 4:8]]
    print('IMU speed gain', np.trapezoid(np.array(acc) @ h, t).round(3), 'true', (v1 - v0).round(3), 'window', round(tt_[0], 2), round(tt_[-1], 2), 'pitch range deg', np.round([min(pitch), max(pitch)], 2))
    print('  peak |a| horizontal', np.abs(np.array(acc) @ h).max().round(2), 'samples', len(acc), 'truth samples', sel.sum())
