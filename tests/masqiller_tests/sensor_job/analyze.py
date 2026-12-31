import pickle, sys, numpy as np, truth as W
D = pickle.load(open(sys.argv[1], 'rb')); d, tr, tf = D['d'], D['truth'], D['tf']
G = 9.81
def qR(q):
    x, y, z, w = q
    return np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)], [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)], [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])
def model(phase):
    a = np.array([r[1:8] for r in tr if r[8] == phase]); p = np.median(a[:, :3], 0); q = a[len(a)//2, 3:7]; return p, qR(q)
def sensor(frame, phase):
    p, R = model(phase); t, q = tf[frame]; return p + R @ np.array(t), R @ qR(q)
def cloud(m):
    n = m['h'] * m['w']; raw = np.frombuffer(m['data'], np.uint8).reshape(m['h'], m['row'])[:, :m['w'] * m['step']].reshape(n, m['step'])
    return np.stack([raw[:, m['fields'][k][0]:m['fields'][k][0]+4].copy().view(np.float32)[:, 0] for k in 'xyz'], 1).astype(float)
def own(ptsW, phase):   # inside the robot's own envelope (base_footprint frame)
    p, R = model(phase); b = (ptsW - p) @ R
    return (np.abs(b[:, 0]) < 0.40) & (np.abs(b[:, 1]) < 0.40) & (b[:, 2] < 0.62) & (b[:, 2] > -0.02)

p, R = model('static'); print('robot truth pose', p.round(4), 'tilt deg', round(float(np.degrees(np.arccos(R[2, 2]))), 2))
a = np.array([r[1:4] for r in tr if r[8] == 'static']); print('  drift during static window (m)', np.ptp(a, 0).round(5))

print('\n== RATES (from message stamps, sim time)')
for (ph, n), s in sorted(D['stamps'].items()):
    if ph == 'static' and len(s) > 2: print(f'  {n:28s} {(len(s)-1)/(s[-1]-s[0]):6.1f} Hz  frame={d[(ph,n)][0].get("f","") if (ph,n) in d else ""}')

def lidar_check(phase):
    frames = d.get((phase, '/lidar/points'));
    if not frames: return
    o, Rs = sensor('lidar_link', phase)
    P = np.stack([cloud(m) for m in frames]); rng = np.linalg.norm(P, axis=2)
    fin = np.isfinite(rng).all(0) & (rng > 0).all(0)
    mean_r = np.where(fin, np.where(np.isfinite(rng), rng, 0).mean(0), np.nan)
    u = P[0] / rng[0][:, None]
    dirW = np.where(fin[:, None], u, [1, 0, 0]) @ Rs.T
    tt, who = W.cast(o, dirW)
    err = mean_r - tt
    hit = fin & np.isfinite(tt); ok = hit & (np.abs(err) < 0.02)
    short = hit & (err < -0.02); self_ = short & own(o + dirW * np.nan_to_num(mean_r)[:, None], phase)
    un = hit & ~ok & ~self_
    print(f'\n== LIDAR ({phase}) {frames[0]["h"]}x{frames[0]["w"]} points, {len(frames)} frames')
    print(f'  returns {fin.sum()}/{fin.size}; match true distance (±2 cm) {ok.sum()} = {100*ok.sum()/hit.sum():.1f} %')
    print(f'  hit the robot itself {self_.sum()} = {100*self_.sum()/hit.sum():.1f} %; unexplained {un.sum()} = {100*un.sum()/hit.sum():.2f} %')
    e = err[ok]; std = rng[:, ok].std(0, ddof=1)
    print(f'  error of matched rays: mean {1000*e.mean():+.2f} mm, noise per ray {1000*np.median(std):.2f} mm (configured 10 mm)')
    for name in sorted(set(who[ok])):
        m = ok & (who == name); print(f'    {name:12s} rays {m.sum():5d}  mean err {1000*err[m].mean():+6.2f} mm  distance {tt[m].min():.2f}-{tt[m].max():.2f} m')
    missed = (~fin) & (who != ''); print(f'  true surface present but no return: {missed.sum()}')

def depth_check(phase, topic='/camera/depth/image_raw'):
    fr = d.get((phase, topic))
    if not fr: return
    ci = d[(phase, '/camera/depth/camera_info')][0]; fx, _, cx, _, fy, cy = ci['k'][:6]
    o, Rs = sensor('camera_optical_frame', phase)
    Z = np.stack([np.frombuffer(m['data'], np.float32).reshape(m['h'], m['w']) for m in fr]).astype(float)
    print(f'\n== FOV {topic}: {np.degrees(2*np.arctan(fr[0]["w"]/2/fx)):.1f} x {np.degrees(2*np.arctan(fr[0]["h"]/2/fy)):.1f} deg'); print(f'\n== DEPTH {topic} ({phase}) {fr[0]["w"]}x{fr[0]["h"]} {fr[0]["enc"]}  fx {fx:.2f} (from 87 deg: {fr[0]['w']/2/np.tan(1.5184/2):.2f})')
    for off in (0.0, 0.5):
        v, u = np.mgrid[0:fr[0]['h']:4, 0:fr[0]['w']:4]
        ray = np.stack([(u + off - cx) / fx, (v + off - cy) / fy, np.ones_like(u, float)], -1).reshape(-1, 3)
        norm = np.linalg.norm(ray, axis=1); dirW = (ray / norm[:, None]) @ Rs.T
        tt, who = W.cast(o, dirW); zt = tt / norm
        z = Z[:, v, u].reshape(len(fr), -1); zm = z[0]
        valid = np.isfinite(zm) & (zt > 0.2) & (zt < 10)
        err = np.where(valid, zm, 0) - np.where(valid, zt, 0)
        ok = valid & (np.abs(err) < np.maximum(0.01, 0.01 * np.nan_to_num(zt)))
        self_ = valid & ~ok & (err < 0) & own(o + dirW * np.nan_to_num(zm * norm, posinf=0)[:, None], phase)
        fin = np.isfinite(z).all(0) & ok
        print(f'  pixel offset {off}: match {100*ok.sum()/valid.sum():.2f} %, robot itself {100*self_.sum()/valid.sum():.2f} %, unexplained {100*(valid&~ok&~self_).sum()/valid.sum():.2f} %; '
              f'median |err| {1000*np.median(np.abs(err[ok])):.2f} mm; frame-to-frame noise {1000*np.median(z[:, fin].std(0)):.2f} mm')

def points_check():
    fr = d.get(('static', '/camera/points'))
    if not fr: return
    P = cloud(fr[0])[::17]; r = np.linalg.norm(P, axis=1); m = np.isfinite(r) & (r > 0.2) & (r < 9.9); P, r = P[m], r[m]
    o, Rs = sensor('camera_optical_frame', 'static')
    print(f'\n== DEPTH POINT CLOUD /camera/points, labelled frame {fr[0]["f"]}')
    lo, lR = sensor(fr[0]['f'], 'static'); tt, _ = W.cast(lo, (P / r[:, None]) @ lR.T)
    print(f'  points on a true surface, read in the frame they are labelled with: {100*np.mean(np.abs(tt - r) < np.maximum(0.03, 0.015*r)):.1f} %')

COL = {k: np.array(v[3], float) for k, v in W.BOXES.items()}
def colour_check(topic, info, frame, phase, hfov):
    fr = d.get((phase, topic))
    if not fr: return
    m = fr[0]; ci = d[(phase, info)][0]; fx, _, cx, _, fy, cy = ci['k'][:6]
    img = np.frombuffer(m['data'], np.uint8).reshape(m['h'], m['w'], 3).astype(float)
    np.save(f'img_{frame}_{phase}.npy', img.astype(np.uint8))
    o, Rs = sensor(frame, phase)
    v, u = np.mgrid[2:m['h']:6, 2:m['w']:6]
    ray = np.stack([(u + .5 - cx) / fx, (v + .5 - cy) / fy, np.ones_like(u, float)], -1).reshape(-1, 3)
    tt, who = W.cast(o, (ray / np.linalg.norm(ray, axis=1)[:, None]) @ Rs.T)
    px = img[v, u].reshape(-1, 3)
    got = (px > 0.6 * px.max(1, keepdims=True) + 1e-9) & (px.max(1, keepdims=True) > 30)
    coloured = np.array([w in COL and w not in ('ramp', 'platform') for w in who])
    exp = np.array([COL.get(w, np.zeros(3)) > 0.5 for w in who])
    match = (got == exp).all(1)
    print(f'\n== FOV {topic}: {np.degrees(2*np.arctan(m["w"]/2/fx)):.1f} x {np.degrees(2*np.arctan(m["h"]/2/fy)):.1f} deg'); print(f'\n== CAMERA {topic} ({phase}) {m["w"]}x{m["h"]} {m["enc"]}  fx {fx:.2f} (from hfov: {m['w']/2/np.tan(hfov/2):.2f})')
    print(f'  pixels showing the colour of the object that truly is there: {100*match[coloured].mean():.1f} % of {coloured.sum()}')
    for n_ in sorted(set(who[coloured])):
        k = who == n_; print(f'    {n_:12s} {100*match[k].mean():5.1f} %  ({k.sum()} px)')

def tof_check(phase):
    print(f'\n== ToF ({phase}): published range vs true minimum over the 5x5 cone')
    for c in ('fl', 'fr', 'bl', 'br'):
        for k in ('obstacle', 'cliff'):
            fr = d.get((phase, f'/tof/{c}_{k}'))
            if not fr: continue
            o, Rs = sensor(f'tof_{c}_{k}_link', phase); half = 0.1745 if k == 'obstacle' else 0.1309
            a_ = np.linspace(-half, half, 5); H, V = np.meshgrid(a_, a_)
            dirs = np.stack([np.cos(V)*np.cos(H), np.cos(V)*np.sin(H), np.sin(V)], -1).reshape(-1, 3) @ Rs.T
            tt, who = W.cast(o, dirs); tt = np.where((tt >= 0.04) & (tt <= 4.0), tt, np.inf); i = np.argmin(tt)
            v = np.array([min([x for x in m['r'] if np.isfinite(x)] or [np.inf]) for m in fr])
            med = np.median(v); exp = tt[i]
            tag = 'OK' if (np.isinf(med) and np.isinf(exp)) or abs(med - exp) < 0.03 else 'DIFF'
            print(f'  {c}_{k:8s} read {med:6.3f} m  true {exp:6.3f} m ({who[i] or "nothing in range"})  diff {1000*(med-exp) if np.isfinite(med-exp) else 0:+6.1f} mm  noise {1000*v[np.isfinite(v)].std() if np.isfinite(v).any() else 0:.1f} mm  {tag}')

def imu_check():
    print('\n== IMU at rest (flat): accelerometer should read gravity in its own axes, gyro zero')
    for n_, f in (('/imu/data', 'imu_link'), ('/imu/a/data', 'imu_a_link'), ('/imu/b/data', 'imu_b_link'), ('/imu/c/data', 'imu_c_link')):
        for ph in ('static', 'ramp'):
            x = d.get((ph, n_))
            if not x: continue
            _, Rs = sensor(f, ph); gt = Rs.T @ [0, 0, G]
            A = np.array([m['a'] for m in x]); Gy = np.array([m['g'] for m in x])
            print(f'  {n_:13s} {ph:6s} accel {A.mean(0).round(3)} true {gt.round(3)} diff {(A.mean(0)-gt).round(3)} std {A.std(0).round(4)}')
            print(f'                       gyro mean {Gy.mean(0).round(5)} std {Gy.std(0).round(5)}')
    T = np.array([r[:8] for r in tr if r[8] == 'spin'])
    yaw = np.unwrap([np.arctan2(qR(r[4:8])[1, 0], qR(r[4:8])[0, 0]) for r in T]); true_dyaw = yaw[-1] - yaw[0]
    print('\n== IMU turning: integrated gyro z vs true heading change')
    for n_, f in (('/imu/data', 'imu_link'), ('/imu/a/data', 'imu_a_link'), ('/imu/b/data', 'imu_b_link'), ('/imu/c/data', 'imu_c_link')):
        x = d[('spin', n_)]; t = np.array([m['t'] for m in x]); _, Rs = sensor(f, 'static')
        _, Rm = model('static'); Rrel = Rm.T @ Rs
        bias = np.array([m['g'] for m in d[('static', n_)]]).mean(0)
        wz = np.array([(Rrel @ (np.array(m['g']) - bias))[2] for m in x])
        T2 = T[(T[:, 0] >= t[0]) & (T[:, 0] <= t[-1])]; y2 = np.unwrap([np.arctan2(qR(r[4:8])[1, 0], qR(r[4:8])[0, 0]) for r in T2])
        got = np.trapezoid(wz, t); print(f'  {n_:13s} gyro {np.degrees(got):7.2f} deg  truth {np.degrees(y2[-1]-y2[0]):7.2f} deg')
    o = d[('spin', '/odom')]; oy = np.unwrap([2*np.arctan2(m['q'][2], m['q'][3]) for m in o])
    print(f'  wheel odometry heading change {np.degrees(oy[-1]-oy[0]):.2f} deg (truth over whole spin {np.degrees(true_dyaw):.2f})')
    A = np.array([r[1:4] for r in tr if r[8] in ('drive', 'brake')]); dist = np.linalg.norm(A[-1, :2] - A[0, :2])
    o = d[('drive', '/odom')] + d[('brake', '/odom')]; od = np.hypot(o[-1]['p'][0]-o[0]['p'][0], o[-1]['p'][1]-o[0]['p'][1])
    print(f'\n== DRIVE: true distance {dist:.3f} m, wheel odometry {od:.3f} m ({100*(od-dist)/dist:+.1f} %)')
    x = d[('drive', '/imu/data')]; t = np.array([m['t'] for m in x]); ax = np.array([m['a'][0] for m in x])
    T = np.array([r[:8] for r in tr if r[8] == 'drive']); h = qR(T[0, 4:8])[:, 0]
    s = (T[:, 1:4] - T[0, 1:4]) @ h
    k = (T[:, 0] >= t[0]) & (T[:, 0] <= t[-1]); tt, ss = T[k, 0], s[k]
    v_end = np.polyfit(tt[-15:], ss[-15:], 1)[0]; v0 = np.polyfit(tt[:5], ss[:5], 1)[0]
    bias = np.array([m['a'][0] for m in d[('static', '/imu/data')]]).mean()
    print(f'  speed gained while accelerating: from IMU {np.trapezoid(ax-bias, t):.3f} m/s, from true position {v_end-v0:.3f} m/s')

lidar_check('static'); lidar_check('ramp'); depth_check('static'); depth_check('ramp'); depth_check('static', '/camera/depth/image_noisy'); points_check()
colour_check('/camera/image_raw', '/camera/camera_info', 'camera_optical_frame', 'static', 1.2043)
colour_check('/camera_rear/image_raw', '/camera_rear/camera_info', 'camera_rear_optical_frame', 'static', 1.9548)
tof_check('static'); tof_check('ramp'); imu_check()

print('\n== IMU orientation field vs true attitude (angle between them, deg)')
for n_, f in (('/imu/data', 'imu_link'), ('/imu/a/data', 'imu_a_link')):
    for ph in ('static', 'ramp'):
        _, Rs = sensor(f, ph); m = d[(ph, n_)][-1]; q = np.array(m['q']); tr_ = qR(q)[2] if np.linalg.norm(q) > 0.5 else None
        if np.linalg.norm(q) < 0.5: print(f'  {n_} {ph}: no orientation published'); continue
        e = lambda A: np.degrees(np.arccos(np.clip((np.trace(A) - 1) / 2, -1, 1)))
        print(f'  {n_} {ph}: vs absolute world {e(qR(q).T @ Rs):.3f}, tilt only {np.degrees(np.arccos(np.clip(qR(q)[2] @ Rs[2], -1, 1))):.3f}')

tof_check('drop')
print('\n== VIBRATION copies (/vib) against the clean topics')
for ph in ('vibstill', 'vibdrive'):
    for t in ('/imu/a/data', '/imu/a/data/vib', '/imu/a/data/vib/filtered_vib', '/imu/b/data/vib'):
        x = d.get((ph, t))
        if x:
            A = np.array([m['a'] for m in x]); Gy = np.array([m['g'] for m in x])
            print(f'  {ph:8s} {t:30s} n {len(x):4d} accel std {np.sqrt((A.std(0)**2).sum()):.3f}  gyro std {np.sqrt((Gy.std(0)**2).sum()):.4f}')
    a, b = d.get((ph, '/camera/image_raw')), d.get((ph, '/camera/image_raw/vib'))
    if a and b:
        A = {m['t']: m for m in a}
        for m in b:
            if m['t'] in A:
                df = np.abs(np.frombuffer(m['data'], np.uint8).astype(int) - np.frombuffer(A[m['t']]['data'], np.uint8))
                print(f'  {ph:8s} camera vib vs clean: mean pixel change {df.mean():.2f} of 255, pixels changed >10: {100*(df>10).mean():.2f} %')
    for t in ('/lidar/points',):
        a, b = d.get((ph, t)), d.get((ph, t + '/vib'))
        if a and b:
            A = {m['t']: m for m in a}
            for m in b:
                if m['t'] in A:
                    e = np.linalg.norm(cloud(m) - cloud(A[m['t']]), axis=1); e = e[np.isfinite(e)]
                    print(f'  {ph:8s} lidar vib vs clean: median point shift {1000*np.median(e):.2f} mm')
