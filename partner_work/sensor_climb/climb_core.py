"""Kerb climbing, one wheel at a time, from the rover's own sensors only. One Climber per robot, plain numpy, no simulator inside:
climb_mujoco.py and ../gazebo/climb_gz.py feed it sensor values and apply its commands.

Sensors used: depth camera (kerb distance, direction, height), wheel encoders + steering angles (distance rolled), IMU (roll, pitch,
yaw rate), lift, width and suspension positions. It is never given the true pose or the kerb position.
Sequence: look -> drive closer while checking the encoders against the camera -> turn the body -> for each wheel: drive it up to the edge,
lean the body away, lift the wheel, check it is high enough, carry it over, set it down -> look for the next step."""
import math
import numpy as np
SX = np.array([1, 1, -1, -1.]); SY = np.array([1, -1, 1, -1.]); LAT, LON, DIA = [1, 0, 3, 2], [2, 3, 0, 1], [3, 2, 1, 0]      # FL FR RL RR


def rot(roll, pitch):
    cr, sr, cp, sp = math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch)
    return np.array([[cp, sp * sr, sp * cr], [0, cr, -sr], [-sp, cp * sr, cp * cr]])


def wrap(a): return math.atan2(math.sin(a), math.cos(a))


def modules(vx, vy, wz, width, Lh, Th0, r):
    """swerve inverse kinematics: steering angles within +-90 deg and wheel speeds (rad/s)"""
    x, y = SX * Lh, SY * (Th0 + np.asarray(width)[[0, 1, 0, 1]]); mx, my = vx - wz * y, vy + wz * x; a = np.arctan2(my, mx); s = np.hypot(mx, my) / r
    f = np.abs(a) > math.pi / 2 + 1e-6; return np.where(f, a - np.sign(a) * math.pi, a), np.where(f, -s, s)


def find_kerb(P, rng, min_h=0.012):
    """P: (n,3) camera points in the body frame (x forward, y left, z up). Returns distance from the body origin along the ground, direction, and
    height of the first step up ahead, or None."""
    P = P[np.isfinite(P).all(1)]; P = P[(P[:, 0] > .2) & (P[:, 0] < 2.2) & (np.abs(P[:, 1]) < .9)]
    if len(P) < 150: return None
    near = P[P[:, 0] < np.quantile(P[:, 0], .45)]
    for again in range(3):                                                     # ground = the plane under the nearest points ...
        best = (0, None)
        for _ in range(60):
            a, b, c = near[rng.choice(len(near), 3, replace=False)]; n = np.cross(b - a, c - a); q = np.linalg.norm(n)
            if q < 1e-6: continue
            n = n / q * np.sign(n[2] or 1)
            if n[2] < .85: continue
            k = (np.abs((near - a) @ n) < .008).sum()
            if k > best[0]: best = (k, (n, a))
        if best[1] is None: return None
        low = P[(P - best[1][1]) @ best[1][0] < -min_h - .006 * P[:, 0]]       # ... unless there is a lower surface in front of it: then that plane was the top of a step
        low = low[low[:, 0] < np.quantile(P[:, 0], .45)]
        if len(low) < 60 or again == 2: break
        near = low
    n, a = best[1]; g = near[np.abs((near - a) @ n) < .010]; 
    if len(g) < 20: return None
    a = g.mean(0); n = np.linalg.svd(g - a, full_matrices=False)[2][2]; n = n * np.sign(n[2])
    h = (P - a) @ n; ex = np.array([1, 0, 0]) - n[0] * n; ex /= np.linalg.norm(ex); ey = np.cross(n, ex); X, Y = P @ ex, P @ ey     # ground axes through the body origin
    up = h > min_h
    if up.sum() < 40: return None
    E = []
    for y0 in np.arange(-.45, .46, .05):                                       # per strip: where does the ground end and the step begin?
        m = np.abs(Y - y0) < .03
        if (m & up).sum() < 4 or (m & ~up).sum() < 4: continue
        o = np.argsort(X[m]); x, u = X[m][o], up[m][o].astype(float); cs = np.cumsum(u); tot = cs[-1]; err = cs + (len(u) - np.arange(1, len(u) + 1)) - (tot - cs); j = int(np.argmin(err))
        if err[j] > .15 * len(u) or j + 1 >= len(x): continue
        E.append((x[j] * .5 + x[j + 1] * .5, y0))
    if len(E) < 5: return None
    E = np.array(E); w = np.ones(len(E))
    for _ in range(6): A = np.c_[E[:, 1], np.ones(len(E))] * w[:, None]; k, b = np.linalg.lstsq(A, E[:, 0] * w, rcond=None)[0]; w = 1 / np.maximum(np.abs(E[:, 0] - k * E[:, 1] - b), .004)
    ang = math.atan2(-k, 1.0); d = b * math.cos(ang); far = X * math.cos(ang) + Y * math.sin(ang) - d; top = (far > .02) & (far < .25) & up
    if top.sum() < 20: return None
    H = h[top]; H = H[np.abs(H - np.median(H)) < .012]; return float(d), float(ang), float(np.median(H))


class Climber:
    def __init__(s, params, r=.04, Lh=.1403, Th0=.238, cam=None, steps=1, lift_max=.08, seed=0, tilt_deg=28., retries=2, forced=None):
        p = np.asarray(params, float); s.ST = p[:12].reshape(4, 3); s.W, s.YAW, s.OV = p[12], math.radians(p[13]), p[14]
        s.r, s.Lh, s.Th0, s.cam, s.steps, s.LM, s.rng, s.tilt, s.retries = r, Lh, Th0, cam, steps, lift_max, np.random.default_rng(seed), math.radians(tilt_deg), retries
        s.ph, s.t0, s.k, s.sub, s.tries, s.retried, s.done_steps = 'look', None, 0, 0, 0, 0, 0; s.on = np.zeros(4, bool); s.L = np.full(4, .04); s.goal = np.zeros(4)
        s.yaw = 0.; s.bias = 0.; s.gz = []; s.scale = 1.; s.o = np.zeros(2); s.P = None; s.last = None; s.seen = []; s.d0 = 0.; s.edge = None; s.H = None; s.res = ''; s.peak = 0.; s.reach = None; s.H_first = None; s.forced = forced
        s.lean = (.10, .14); s.calm = 1. if lift_max > .081 else 3.5      # the short lift has little lean to spare, so let the body settle longer
        s.fail_at = ''; s.again = 0; s.redone = 0; s.still = 0.; s.touched = 0; s.rolled = 0.; s.want_depth = True; s.att0 = np.zeros(2); s.att = []

    # ---- where am I: wheels that carry the rover stay where they stand and move only by rolling
    def _body(s, q):
        R = rot(q['roll'] - s.att0[0], q['pitch'] - s.att0[1]); w = np.asarray(q['width'])[[0, 1, 0, 1]]      # tilt relative to the ground the rover started on
        p = np.c_[SX * s.Lh, SY * (s.Th0 + w), -(np.asarray(q['lift']) - np.asarray(q['susp']))]; return p @ R.T
    def _track(s, q, dt):
        gz = q['gyro_z'] - s.bias; s.yaw += gz * dt if abs(gz) > .004 else 0.; c, sn = math.cos(s.yaw), math.sin(s.yaw); B = s._body(q); xy = np.c_[c * B[:, 0] - sn * B[:, 1], sn * B[:, 0] + c * B[:, 1]]
        a = s.yaw + np.asarray(q['steer']); ds = (s.r * s.scale * np.asarray(q['w']) * dt)[:, None] * np.c_[np.cos(a), np.sin(a)]
        sup = np.ones(4, bool)
        if s.ph in ('lift', 'carry') and s.k < 4: sup[s.k] = False
        if s.P is None: s.P = xy.copy()
        s.o = np.mean((s.P + ds - xy)[sup], 0); s.rolled += float(np.linalg.norm(ds[sup].mean(0))) ; s.P = s.o + xy; s.Bz = B[:, 2]; s.sup = sup
    def _height(s, i):                 # wheel i above the lower ground, from the lifts and the tilt
        ref = [s.Bz[j] - s.on[j] * s.H for j in range(4) if j != i]; return s.Bz[i] - min(ref)
    def _front(s, i): n = s.edge[:2]; return float(n @ s.P[i] - s.edge[2])       # > 0: wheel centre is past the edge

    def _see(s, q):
        if q.get('depth') is None: return None
        R, t = s.cam; K = find_kerb(q['depth'] @ R.T + t, s.rng); 
        if K is None: return None
        d, a, h = K; th = s.yaw + a; n = np.array([math.cos(th), math.sin(th)]); return d, th, h, float(n @ s.o + d)
    def _set_edge(s, S): S = np.array(S); th = np.median(S[:, 1]); n = np.array([math.cos(th), math.sin(th)]); s.th = float(th); s.edge = np.array([n[0], n[1], 0.])
    def _go(s, ph, t): s.ph, s.t0 = ph, t; s.reach = None
    def _arrived(s, q, t, settle=1.0):
        if np.abs(np.asarray(q['lift']) - np.clip(s.L, 0, s.LM)).max() < .0045: s.reach = s.reach or t
        else: s.reach = None
        return (s.reach is not None and t - s.reach > settle) or t - s.t0 > (s.LM / .012 + 8)
    def _lean(s, w):
        """All four wheels stay down and the body tips towards the diagonal wheel. Uses real corner heights (kerb + lift), because one
        neighbour can already stand on the kerb while the other does not."""
        l = s.goal.copy(); l[w] = s.LM; mid = (s.LM + s.on[w] * s.H + l[DIA[w]] + s.on[DIA[w]] * s.H) / 2
        for j in (LAT[w], LON[w]): l[j] = np.clip(mid - s.on[j] * s.H, 0, s.LM)
        return l
    def _posture(s, w):
        """Long-lift version (lift_max > 80 mm): wheel w pushes its corner up until the body leans on the diagonal wheel; after that the wheel only
        has to be pulled in. No searched settings: the corner height is what the lean and the kerb need."""
        dia = s.on[DIA[w]] * s.H; top = min(s.LM, max(dia + (s.lean[0] if w < 2 else s.lean[1]), s.H + .05 + .01 * s.tries)); l = np.zeros(4); l[w] = top; mid = (top + dia) / 2
        for j in (LAT[w], LON[w]): l[j] = np.clip(mid - s.on[j] * s.H + .008 * s.tries, 0, s.LM)
        return l
    def _low(s, q):
        """Which wheels that should stand on the kerb are really on the lower ground? From the lifts, springs and tilt: a wheel that is not up sits a
        kerb height below the ones that are. (A tilted body alone says little: one wheel can hang free while the right ones stand on the kerb.)"""
        lo, hi = float(s.Bz.min()), float(s.Bz.max())
        if hi - lo < s.H / 2: bad = [] if s.on.all() else [s.k]           # all at one height: either all up, or the new one is not
        else: bad = [i for i in range(4) if s.on[i] and s.Bz[i] < (lo + hi) / 2]
        return bad
    def _redo(s, i, t):
        """Wheel i moved less than believed: put the edge 10 cm in front of it and lift it again."""
        s.again += 1; s.redone += 1; s.k = i; s.on[i] = False; s.edge[2] += s._front(i) + .10; s.L = np.where(s.on, 0., s.H); s._go('edge', t)
    def fail(s, why): s.res = why; s.fail_at = f'{s.ph}{s.sub} wheel {s.k + 1} try {s.tries}'

    def step(s, t, q):
        dt = 0. if s.last is None else t - s.last; s.last = t; s.t0 = t if s.t0 is None else s.t0; s._track(q, dt); s.peak = max(s.peak, abs(q['roll']), abs(q['pitch'])); el = t - s.t0; v = 0.; turn = None; s.want_depth = False
        if s.res: return dict(vx=0., vy=0., wz=0., lift=s.L, width=s.W, drive=False)
        if s.peak > s.tilt: s.fail('over the tilt limit')
        elif s.ph == 'look':                                  # stand still, take pictures
            s.L = np.full(4, .04) if s.done_steps == 0 else np.zeros(4) + .04; ok = s._arrived(q, t, .5)
            if ok:
                s.want_depth = True; s.gz.append(q['gyro_z']); S = s._see(q)
                if s.done_steps == 0:                     # four wheels on flat ground: the lifts and springs give the true tilt, the IMU's difference is its zero error (or the ground slope)
                    z = -(np.asarray(q['lift']) - np.asarray(q['susp'])); hw = s.Th0 + float(np.mean(q['width'])); s.att.append((q['roll'] + float(z @ SY) / (4 * hw), q['pitch'] - float(z @ SX) / (4 * s.Lh)))
                if S: s.seen.append(S)
                if len(s.seen) >= 6 and len(s.gz) > 40: s.bias = float(np.mean(s.gz)) if s.done_steps == 0 else s.bias; s._set_edge(s.seen); s.H = float(np.median([a[2] for a in s.seen])); s.d0 = float(np.median([a[0] for a in s.seen])); s.r0 = s.rolled; s.vis = []; s.att0 = np.median(s.att, 0); s.P = None; s._go('approach', t)
                elif el > 40: s.fail('no kerb seen')
        elif s.ph == 'approach':                              # square up, drive closer, compare encoders with the camera
            turn = s.th; S = None; s.want_depth = True
            S = s._see(q)
            if S and abs(S[0] - (s.d0 - (s.rolled - s.r0))) < .15: s.vis.append((s.rolled, S[0], S[1], S[2], S[3]))
            d = s.vis[-1][1] - (s.rolled - s.vis[-1][0]) if s.vis else 9.
            if abs(wrap(turn - s.yaw)) < .06: v = .05
            if (d < s.Lh + .33 and len(s.vis) >= 6) or el > 70:
                if len(s.vis) < 6: s.fail('lost sight of the kerb')
                else:
                    V = np.array(s.vis); m = np.abs(V[:, 1] + V[:, 0] - np.median(V[:, 1] + V[:, 0])) < .05; V = V[m]
                    if np.ptp(V[:, 0]) > .15 and s.done_steps == 0: k = -np.polyfit(V[:, 0], V[:, 1], 1)[0]; s.scale = float(np.clip(s.scale * k, .9, 1.1)); V[:, 4] = V[:, 4]      # encoder scale against the camera
                    U = V[-8:]; s._set_edge(U[:, 1:4]); n = s.edge[:2]
                    s.edge[2] = float(n @ s.o + np.median(U[:, 1] - (s.rolled - U[:, 0]) * (s.scale if s.done_steps == 0 else 1.))); s.H = float(np.median(V[:, 3])); s.H_first = s.H_first or s.H
                    if s.H > s.LM + .004: s.fail('kerb higher than the lifts')
                    s._go('turn', t)
        elif s.ph == 'turn':
            turn = s.th + s.YAW; s.L = np.full(4, min(s.H, s.LM))
            if abs(wrap(turn - s.yaw)) < .03 and s._arrived(q, t, .3): s._go('edge', t)
            elif el > 30: s.fail('did not turn')
        elif s.ph == 'edge':                                  # drive wheel k up to the edge
            turn = s.th + s.YAW; v = .05
            if s._front(s.k) >= -s.r - .012:
                w = s.k; s.goal = np.zeros(4); s.goal[LAT[w]], s.goal[LON[w]], s.goal[DIA[w]] = s.ST[w]; s.goal = np.clip(s.goal - [s.H if s.on[i] and i > w else 0. for i in range(4)], 0, s.LM); s.tries = 0; s.sub = 0; v = 0.; s._go('lift', t); s.L = s._posture(w) if s.LM > .081 else s._lean(w)
            else:                                             # driven but standing still: the wheel already touches the kerb (weak motors cannot push on), so take this as the edge
                s.still = s.still + dt if np.abs(np.asarray(q['w'])).max() < .15 and abs(wrap(turn - s.yaw)) < .1 and el > 1. else 0.
                if s.still > 2. and s._front(s.k) > -s.r - .06: s.edge[2] += s._front(s.k) + s.r + .012; s.still = 0.; s.touched += 1
                elif el > 60: s.fail(f'stalled before wheel {s.k + 1}')
        elif s.ph == 'lift':
            w = s.k
            if s._arrived(q, t, (.8 if s.sub < 2 else 1.2) * s.calm):
                if s.sub == 0 and s.LM > .081: s.sub = 2; s.L = s.L.copy(); s.L[w] = 0.; s.t0 = t; s.reach = None
                elif s.sub == 0: s.sub = 1; s.L = s.goal.copy(); s.L[w] = s.LM; s.t0 = t; s.reach = None
                elif s.sub == 1: s.sub = 2; s.L = s.goal.copy(); s.t0 = t; s.reach = None
                elif s._height(w) > s.H + .005: s._go('carry', t)
                elif s.tries < s.retries:
                    s.tries += 1; s.retried += 1; s.goal[LAT[w]] = min(s.LM, s.goal[LAT[w]] + .006); s.goal[LON[w]] = min(s.LM, s.goal[LON[w]] + .006); s.goal[DIA[w]] = max(0, s.goal[DIA[w]] - .006); s.L = s._posture(w) if s.LM > .081 else s._lean(w); s.sub = 0; s.t0 = t; s.reach = None
                else: s.fail(f'wheel {w + 1} not high enough')
        elif s.ph == 'carry':
            v = .04
            if s._front(s.k) >= s.OV: s.on[s.k] = True; v = 0.; s._go('down', t); s.L = np.where(s.on, 0., s.H)
            elif el > 20: s.fail(f'blocked carrying wheel {s.k + 1}')
        elif s.ph == 'down' and s._arrived(q, t, .8 * s.calm):
            low = s._low(q)
            if low and s.again >= 3: s.fail(f'wheel {low[0] + 1} not placed')
            elif low: s._redo(low[0], t)
            else:
                s.k = 4 if s.on.all() else int(np.argmin(s.on)); s._go('edge', t)
                if s.k == 4:
                    s.done_steps += 1
                    if s.done_steps >= s.steps: s._go('leave', t)
                    else: s.k = 0; s.again = 0; s.on[:] = False; s.seen = []; s._go('clear', t)
        elif s.ph == 'leave':                                 # all wheels are up: drive 10 cm on, away from the edge, then check once more
            if el < 2.5: v = .05
            elif el > 5:
                low = s._low(q)
                if not low: s.res = 'CLIMBED'
                elif s.again >= 3: s.fail(f'wheel {low[0] + 1} is not up')
                else: s.done_steps -= 1; s._redo(low[0], t)
        elif s.ph == 'clear':                                 # drive square and look for the next step
            turn = s.th; s.L = np.full(4, .04)
            if abs(wrap(turn - s.yaw)) < .03 and s._arrived(q, t, .3): s._go('look', t)
            elif el > 40: s.fail('did not turn back')
        if s.res: v = 0.; turn = None
        wz = 0. if turn is None else float(np.clip(1.5 * wrap(turn - s.yaw), -.4, .4)); th = getattr(s, 'th', s.yaw) - s.yaw; vv = v if v else 1e-3
        return dict(vx=vv * math.cos(th), vy=vv * math.sin(th), wz=wz, lift=np.clip(s.L, 0, s.LM), width=s.W, drive=bool(v or abs(wz) > .02))
