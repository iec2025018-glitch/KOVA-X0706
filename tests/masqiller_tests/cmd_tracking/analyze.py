#!/usr/bin/env python3
"""analyze.py results/<name> : commanded vs achieved per segment -> results/<name>.md"""
import json, math, sys
import numpy as np
p = sys.argv[1]
d = json.load(open(p + '.json')); rows = d['rows']
pose = []
for l in open(p + '.pose'):
    try: m = json.loads(l)
    except ValueError: continue
    st = m.get('header', {}).get('stamp', {})
    for q in m.get('pose', []):
        if q.get('name') == 'masqiller':
            o = q.get('orientation', {}); x, y, z, w = (o.get(k, 0.0) for k in 'xyzw')
            pos = q.get('position', {})
            yaw = math.atan2(2*(w*z+x*y), 1-2*(y*y+z*z))
            pitch = math.asin(max(-1, min(1, 2*(w*y-z*x))))
            pose.append((int(st.get('sec', 0)) + int(st.get('nsec', 0))*1e-9, pos.get('x', 0), pos.get('y', 0), pos.get('z', 0), yaw, pitch))
P = np.array(pose)
L = ['front_left', 'front_right', 'rear_left', 'rear_right']
def col(rs, name, i): return np.array([r['j'].get(name, [np.nan]*3)[i] for r in rs], float)
def cmd(rs, k, i): return np.array([r['cmd'].get(k, [np.nan]*4)[i] if r['cmd'].get(k) else np.nan for r in rs], float)
def rise(t, y, a, b):
    if abs(b-a) < 1e-6: return float('nan')
    f = (y-a)/(b-a)
    i = np.argmax(f >= 0.9)
    return float(t[i]-t[0]) if f[i] >= 0.9 else float('nan')
def body(t0, t1):
    m = (P[:, 0] >= t0) & (P[:, 0] <= t1); q = P[m]
    if len(q) < 5: return (np.nan,)*5
    dt = q[-1, 0]-q[0, 0]; yaw = np.unwrap(q[:, 4])
    dx, dy = np.diff(q[:, 1]), np.diff(q[:, 2]); c, s = np.cos(yaw[:-1]), np.sin(yaw[:-1])
    pit = q[:-1, 5]
    vx = float(np.sum((c*dx+s*dy)/np.cos(pit))/dt); vy = float(np.sum(-s*dx+c*dy)/dt)
    return vx, vy, float((yaw[-1]-yaw[0])/dt), float(q[:, 3].mean()), float(np.degrees(q[:, 5].mean()))
out = ['# ' + p.split('/')[-1], '',
 'seg | lift cmd/got mm (FL FR RL RR) | width cmd/got mm (L R) | steer: cmd deg / end err / max err deg, peak rate rad/s, % time effort>=1.19 | wheel: req / motor / got rad/s (mean |.|), % effort>=1.49 | body cmd (vx,vy,wz) / true | base z mm, pitch deg, batt min V, max A',
 '--|--|--|--|--|--|--']
for name, t0, t1 in d['segs']:
    rs = [r for r in rows if r['seg'] == name]
    if not rs: continue
    t = np.array([r['t'] for r in rs]); end = t > t[-1]-1.5
    lift = []
    for i, n in enumerate(L):
        lift.append(np.mean(col(rs, n+'_lift_joint', 0)[end])*1000)
    lc = rs[-1]['req'][3]*1000
    w = [np.mean(col(rs, n, 0)[end])*1000 for n in ('width_left_joint', 'width_right_joint')]
    wc = rs[-1]['req'][4]*1000
    se, sm, sr, sat, sc = [], [], [], [], []
    for i, n in enumerate(L):
        a = col(rs, n+'_steer_joint', 0); c = cmd(rs, 'steer', i)
        e = np.degrees(a-c)
        sc.append(np.degrees(c[-1])); se.append(np.mean(np.abs(e[end]))); sm.append(np.nanmax(np.abs(e)))
        sr.append(np.nanmax(np.abs(col(rs, n+'_steer_joint', 1)))); sat.append(np.mean(np.abs(col(rs, n+'_steer_joint', 2)) >= 1.19)*100)
    rq = [np.mean(np.abs(cmd(rs, 'wheel', i)[end])) for i in range(4)]
    mt = [np.mean(np.abs(cmd(rs, 'wmot', i)[end])) for i in range(4)]
    gt = [np.mean(np.abs(col(rs, n+'_wheel_joint', 1)[end])) for n in L]
    ws = max(np.mean(np.abs(col(rs, n+'_wheel_joint', 2)) >= 1.49)*100 for n in L)
    vx, vy, wz, z, pitch = body(t1-1.5, t1)
    q = rs[-1]['req']
    b = [r['batt'] for r in rs if r['batt']]
    out.append(f"{name} | {lc:.0f} / {' '.join(f'{v:.1f}' for v in lift)} | {wc:.0f} / {w[0]:.1f} {w[1]:.1f} | "
               f"{' '.join(f'{v:.0f}' for v in sc)} / {max(se):.1f} / {max(sm):.1f}, {max(sr):.2f}, {max(sat):.0f}% | "
               f"{np.mean(rq):.2f} / {np.mean(mt):.2f} / {np.mean(gt):.2f} (per wheel {' '.join(f'{v:.1f}' for v in gt)}), {ws:.0f}% | "
               f"({q[0]:.2f},{q[1]:.2f},{q[2]:.2f}) / ({vx:.3f},{vy:.3f},{wz:.3f}) | {z*1000:.0f}, {pitch:.1f}, "
               + (f"{min(x[0] for x in b):.2f}, {max(abs(x[1]) for x in b):.1f}" if b else '-'))
# rise times (10-90 style: time to 90 % of the step) and overshoot
out += ['', '## time to 90 % of the step (s), overshoot']
prev = None
for name, t0, t1 in d['segs']:
    rs = [r for r in rows if r['seg'] == name]
    if not rs: continue
    t = np.array([r['t'] for r in rs]); q = rs[-1]['req']
    if prev:
        pq, pr = prev
        for k, n, lim in (('lift', 'front_left_lift_joint', 3), ('width', 'width_left_joint', 4)):
            if abs(q[lim]-pq[lim]) > 1e-3:
                y = col(rs, n, 0); tt = rise(t, y, y[0], q[lim])
                ov = max(0.0, float(np.max((y-q[lim])*np.sign(q[lim]-y[0]))))*1000
                out.append(f'{name}: {k} {pq[lim]*1000:.0f}->{q[lim]*1000:.0f} mm: {tt:.2f} s, overshoot {ov:.1f} mm, mean speed {abs(q[lim]-y[0])*0.9/tt*1000 if tt > 0 else float("nan"):.1f} mm/s')
        if any(abs(q[i]-pq[i]) > 1e-3 for i in range(3)) and any(q[:3]):
            k = int(np.argmax(np.abs(q[:3])))
            wheel = np.mean([np.abs(col(rs, n+'_wheel_joint', 1)) for n in L], axis=0)
            final = np.mean(wheel[t > t[-1]-1.5])
            i90 = np.argmax(wheel >= 0.9*final)
            qq = P[(P[:, 0] >= t0) & (P[:, 0] <= t1)]
            st = max(1, len(qq)//400)
            qq = qq[::st]
            tc = qq[:, 0]; yaw = np.unwrap(qq[:, 4])
            sp = np.hypot(np.diff(qq[:, 1]), np.diff(qq[:, 2]))/np.diff(tc) if k < 2 else np.abs(np.diff(yaw))/np.diff(tc)
            sp = np.convolve(sp, np.ones(5)/5, 'same')
            f = np.median(sp[tc[1:] > t1-1.5])
            j = np.argmax(sp >= 0.9*f)
            out.append(f'{name}: wheels 90 % of final after {t[i90]-t[0]:.2f} s, body after {tc[1:][j]-t0:.2f} s')
    prev = (q, rs)
open(p + '.md', 'w').write('\n'.join(out) + '\n'); print('\n'.join(out))
