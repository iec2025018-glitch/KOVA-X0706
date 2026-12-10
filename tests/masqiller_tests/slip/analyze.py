"""Replay recorded runs (data/<tag>.jsonl) through the detector core (terrain_proprioception.Core) and score it
against Gazebo ground truth.

  python3 analyze.py data/run.jsonl [--params '{"slip_on": 0.3}'] [--live] [--dump scenario]

Per scenario:
  gt_event   ground-truth time the robot got stuck: after the drive starts, the first time the model's ground speed
             (finite difference over 0.1 s) is < 0.02 m/s and stays < 0.03 m/s for 1 s while it is still commanded
             (if it never reached 0.05 m/s, the time the wheels were first commanded); for HANGING the first time
             the front-left wheel link is 15 mm below its height at the drive start (or spawn).
  detect     first time /terrain/stuck (or the scenario's expected state on any wheel) is set; latency = detect - gt
  false      alarms in 'none' scenarios, and alarms before gt_event - 0.3 s in the others (count, total s)
--live scores the node's live output (recorded /terrain/wheel_states) instead of the replay.
"""
import argparse
import json
import math
import os
import sys

sys.path.insert(0, os.path.expanduser('~/ros2_ws/src/masqiller_recovery/scripts'))
import terrain_proprioception as TP  # noqa: E402


def qmul(a, b):
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (aw * bx + ax * bw + ay * bz - az * by, aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw, aw * bw - ax * bx - ay * by - az * bz)


GT_SLIP_ON, GT_SLIP_MIN_S, GT_CLEAN = 0.30, 0.15, 0.20


def gt_wheel_slip(sr, t0, t1, r=0.04):
    """Ground-truth longitudinal slip per wheel: rim speed (true wheel joint velocity x r) vs the wheel link's own
    velocity (gz pose, central difference over +-40 ms) along its rolling direction (spin axis x up), 0.1 s mean.
    Returns {corner: [(t, slip, rim, v_long)]}."""
    js = [(t, d) for t, k, d, sc in sr if k == 'js' and t0 - 0.2 <= t <= t1]
    out = {}
    for i, c in enumerate(TP.CORNERS):
        key = f'{c}_wheel'
        g = []
        for t, k, d, sc in sr:
            if k == 'gt' and key in d and t0 - 0.3 <= t <= t1 + 0.1 and (not g or t > g[-1][0] + 0.004):
                g.append((t, d[key]))
        if len(g) < 10 or not js:
            continue
        jn = f'{c}_wheel_joint'
        ser, j, a, b = [], 0, 0, 0
        for n, (t, p) in enumerate(g):
            while a < len(g) and g[a][0] < t - 0.04:
                a += 1
            while b + 1 < len(g) and g[b + 1][0] <= t + 0.04:
                b += 1
            if b <= a or g[b][0] - g[a][0] < 0.03:
                continue
            dt = g[b][0] - g[a][0]
            v = [(g[b][1][q] - g[a][1][q]) / dt for q in range(3)]
            ax = TP.qrot(tuple(p[3:7]), (0.0, 1.0, 0.0))
            f = (ax[1], -ax[0])
            nf = math.hypot(*f)
            if nf < 0.3:
                continue
            vl = (v[0] * f[0] + v[1] * f[1]) / nf
            while j + 1 < len(js) and js[j + 1][0] <= t:
                j += 1
            dj = js[j][1]
            try:
                rim = dj['v'][dj['n'].index(jn)] * r
            except (ValueError, KeyError):
                continue
            den = max(abs(rim), abs(vl))
            ser.append((t, (rim - vl) / den if den > 0.03 else 0.0, rim, vl))
        sm, a = [], 0
        for n, (t, sl, rim, vl) in enumerate(ser):
            while ser[a][0] < t - 0.1:
                a += 1
            w = [x[1] for x in ser[a:n + 1]]
            sm.append((t, sum(w) / len(w), rim, vl))
        out[c] = sm
    return out


def slip_metrics(gs, eps, sp, t_drive):
    """GT slip episodes (|slip| > GT_SLIP_ON for >= GT_SLIP_MIN_S) vs the detector's per-wheel episodes."""
    res = dict(gt_episodes=[], false_slip=[], n_gt=0, n_detected=0, n_correct_class=0)
    for c, ser in gs.items():
        on = None
        ge = []
        for t, sl, rim, vl in ser:
            if abs(sl) > GT_SLIP_ON and t >= t_drive:
                on = t if on is None else on
                last = t
            elif on is not None and t - last > 0.1:
                if last - on >= GT_SLIP_MIN_S:
                    ge.append((on, last))
                on = None
        if on is not None and last - on >= GT_SLIP_MIN_S:
            ge.append((on, last))
        for a, b in ge:
            seg = [x for x in ser if a <= x[0] <= b]
            body = [v for t, v in sp if a <= t <= b]
            still = bool(body) and sum(body) / len(body) < 0.02
            kind = 'spin' if still else ('skid' if sum(abs(x[2]) for x in seg) < sum(abs(x[3]) for x in seg)
                                         else 'slip')            # skid: rim slower than the ground
            want = 'STUCK' if kind == 'spin' else 'SLIPPING'
            det = [(w, st, ea, eb) for w, st, ea, eb in eps if w == c and st in ('SLIPPING', 'STUCK', 'BLOCKED')
                   and eb >= a - 0.1 and ea <= b + 0.3]
            first = min(det, key=lambda e: e[2]) if det else None
            d = dict(wheel=c, t=round(a - t_drive, 2), dur=round(b - a, 2), kind=kind,
                     peak=round(max(abs(x[1]) for x in seg), 2), body_v=round(sum(body) / len(body), 3) if body else None,
                     detected=first[1] if first else None, latency=round(first[2] - a, 3) if first else None,
                     states=sorted(set(e[1] for e in det)))
            d['class_ok'] = bool(first) and (want in d['states'])
            res['gt_episodes'].append(d)
    for w, st, ea, eb in eps:
        if st not in ('SLIPPING', 'STUCK') or w not in gs:
            continue
        seg = [abs(x[1]) for x in gs[w] if ea - 0.3 <= x[0] <= eb]
        if seg and max(seg) < GT_CLEAN:
            res['false_slip'].append((w, st, round(ea - t_drive, 2), round(eb - ea, 2), round(max(seg), 2)))
    ge = res['gt_episodes']
    res['n_gt'] = len(ge)
    res['n_detected'] = sum(1 for d in ge if d['detected'])
    res['n_correct_class'] = sum(1 for d in ge if d['class_ok'])
    lat = [d['latency'] for d in ge if d['latency'] is not None]
    res['max_latency'] = max(lat) if lat else None
    res['median_latency'] = sorted(lat)[len(lat) // 2] if lat else None
    return res


def load(path):
    rows = [json.loads(l) for l in open(path)]
    gtp = path.replace('.jsonl', '_gt.jsonl')
    if os.path.exists(gtp) and not path.endswith('_gt.jsonl'):
        rows = [r for r in rows if r[1] != 'gt']
        for l in open(gtp):
            try:
                r = json.loads(l)
            except ValueError:
                continue
            d = r[2]
            m = d.get('masqiller')
            if m is None:
                continue
            for k, v in list(d.items()):       # wheel links: pose relative to the model -> world
                if k != 'masqiller':
                    w = TP.qrot(tuple(m[3:7]), tuple(v[:3]))
                    d[k] = [m[0] + w[0], m[1] + w[1], m[2] + w[2]] + list(qmul(m[3:7], v[3:7]))
            rows.append(r)
    rows.sort(key=lambda r: r[0])
    for r in rows:              # sample time of each joint state: a replay that shifts r[0] to a receipt time (timing
        if r[1] == 'js':        # model) keeps it, and the Degrader closes encoder windows on it, as the Teensy does
            r[2]['ts'] = r[0]   # (the detector itself only sees the read() time = receipt, as on the robot)
        elif r[1] == 'imu':     # IMU sample time = its header stamp (Teensy-stamped on the robot)
            r[2]['ts'] = r[0]
        elif r[1] == 'ekf' and len(r[2]) == 3:      # EKF twist: its time of validity = header stamp
            r[2] = list(r[2]) + [r[0]]
    # rows without a scenario (ground truth) belong to the scenario running at that time
    cur = ''
    for r in rows:
        if r[1] == 'scenario':
            cur = r[2]['name']
        elif not r[3]:
            r[3] = cur
    return rows


def replay(rows, params):
    core = TP.Core(params)
    rate = core.P['rate']
    outs = []
    next_tick = None
    for t, k, d, sc in rows:
        if k in ('scenario', 'mark', 'live', 'gt'):
            continue
        if next_tick is None:
            next_tick = t
        while t >= next_tick:
            o = core.tick(next_tick)
            if o is not None:
                outs.append((next_tick, o, sc))
            next_tick += 1.0 / rate
        if k == 'js':
            core.on_js(t, d['n'], d['p'], d['v'], d['e'], None, d.get('ts'))
        elif k == 'odom':
            core.on_odom(t)
        elif k == 'ekf':
            core.on_ekf(t, *d)
        elif k == 'imu':
            core.on_imu(t, tuple(d['q']), tuple(d['f']), tuple(d['g']), d.get('ts'))
        elif k == 'cmd':
            core.on_cmd(t, d)
        elif k == 'motor':
            core.on_motor(t, d)
        elif k == 'tof':
            r = d[1]
            if r is None:
                continue
            core.on_tof(t, d[0], float(r) if not isinstance(r, str) else float(r))
        elif k == 'geom':
            core.set_geometry(d['xy'], d['zw'], [tuple(x) if x else None for x in d['tof']])
    return outs, core


def speed_series(gt):
    """gt: list of (t, [x,y,z,...]) -> list of (t, horizontal speed) by central difference over ~0.1 s."""
    out = []
    j = 0
    for i in range(len(gt)):
        t = gt[i][0]
        while j < len(gt) and gt[j][0] < t - 0.05:
            j += 1
        k = i
        while k + 1 < len(gt) and gt[k + 1][0] <= t + 0.05:
            k += 1
        if k > j and gt[k][0] - gt[j][0] > 0.03:
            dt = gt[k][0] - gt[j][0]
            dx, dy = gt[k][1][0] - gt[j][1][0], gt[k][1][1] - gt[j][1][1]
            dyaw = 0.0
            if len(gt[k][1]) >= 7:
                yk, yj = TP.rpy_of(tuple(gt[k][1][3:7]))[2], TP.rpy_of(tuple(gt[j][1][3:7]))[2]
                dyaw = math.atan2(math.sin(yk - yj), math.cos(yk - yj))
            # body 'speed' = translation, or the wheel-corner speed of a yaw (0.3 m radius), whichever is larger
            out.append((t, max(math.hypot(dx, dy), 0.3 * abs(dyaw)) / dt))
    return out


def scenario_metrics(name, rows, outs, live=False):
    meta = next(d for t, k, d, sc in rows if k == 'scenario' and sc == name)
    expect = meta['expect']
    sr = [r for r in rows if r[3] == name]
    t_drive = next((d['t'] for t, k, d, sc in sr if k == 'mark' and d.get('ev') == 'drive'), sr[0][0])
    t_end = next((t for t, k, d, sc in sr if k == 'mark' and d.get('ev') == 'end'), sr[-1][0])
    gt = [(t, d['masqiller']) for t, k, d, sc in sr if k == 'gt' and 'masqiller' in d]
    flw = [(t, d['front_left_wheel']) for t, k, d, sc in sr if k == 'gt' and 'front_left_wheel' in d]
    cmd = [(t, d) for t, k, d, sc in sr if k == 'cmd']
    sp = speed_series(gt)
    if live:
        o = [(t, d) for t, k, d, sc in sr if k == 'live']
    else:
        o = [(t, d) for t, d, sc in outs if sc == name]
    o = [(t, d) for t, d in o if t >= t_drive - 0.5]
    res = dict(scenario=name, expect=expect)
    # ---- ground truth event
    t_cmd = next((t for t, d in cmd if t >= t_drive and max(abs(c) for c in d) * 0.04 > 0.03), None)
    gt_ev = None
    mx = 0.0
    if expect in ('STUCK', 'BLOCKED') and sp:
        moving = [v for t, v in sp if t_drive <= t <= t_end]
        mx = max(moving) if moving else 0.0
        active = [(t, v) for t, v in sp if t_drive + 0.3 <= t <= t_end - 2.0]
        for i, (t, v) in enumerate(active):
            if v < 0.02 and all(vv < 0.03 for tt, vv in active[i:] if tt <= t + 1.0) and \
                    any(tt >= t + 0.9 for tt, vv in active[i:]):
                gt_ev = t
                break
        if mx < 0.05 and t_cmd is not None:
            gt_ev = t_cmd
        res['gt_max_speed'] = round(mx, 3)
        if gt:
            res['gt_x_end'] = round(gt[-1][1][0], 3)
    if expect == 'HANGING' and flw:
        z0 = [p[2] for t, p in flw if t <= t_drive]
        z0 = z0[-1] if z0 else flw[0][1][2]
        drop = next((t for t, p in flw if t >= t_drive and p[2] < z0 - 0.015), None)
        if drop is None:   # already in the pit at the drive start (wheel_in): measure from the drive start
            res['gt_note'] = f'FL wheel not dropping after the drive start (z0 {z0:.3f})'
            drop = t_drive
        gt_ev = drop
        res['gt_fl_z_min'] = round(min(p[2] for t, p in flw if t >= t_drive - 5), 4)
        # robot stopped?
        moving = [v for t, v in sp if t_drive <= t <= t_end]
        res['gt_max_speed'] = round(max(moving), 3) if moving else None
        res['gt_x_end'] = round(gt[-1][1][0], 3) if gt else None
        stop = None
        active = [(t, v) for t, v in sp if t_drive + 0.3 <= t <= t_end - 2.0]
        for i, (t, v) in enumerate(active):
            if v < 0.02 and all(vv < 0.03 for tt, vv in active[i:] if tt <= t + 1.0) and \
                    any(tt >= t + 0.9 for tt, vv in active[i:]):
                stop = t
                break
        res['gt_stop'] = None if stop is None else round(stop - t_drive, 3)
    if expect == 'SLIPPING':
        res['gt_max_speed'] = round(max([v for t, v in sp if t_drive <= t <= t_end] or [0]), 3)
    res['gt_event'] = None if gt_ev is None else round(gt_ev - t_drive, 3)
    # robot stall per ground truth in any scenario (commanded, but < 0.02 m/s for >= 1 s)
    active = [(t, v) for t, v in sp if t_drive + 0.3 <= t <= t_end - 2.0]
    stall = None
    for i, (t, v) in enumerate(active):
        c = [d for tt, d in cmd if tt <= t][-1:] if cmd else []
        if c and max(abs(x) for x in c[0]) * 0.04 > 0.03 and v < 0.02 and \
                all(vv < 0.03 for tt, vv in active[i:] if tt <= t + 1.0) and any(tt >= t + 0.9 for tt, vv in active[i:]):
            stall = t
            break
    res['gt_stall'] = None if stall is None else round(stall - t_drive, 3)
    # ---- detections
    first = {}
    for t, d in o:
        for st in set(d['states']):
            if st != 'OK' and st not in first:
                first[st] = t
        if d['stuck'] and 'stuck_topic' not in first:
            first['stuck_topic'] = t
    res['first'] = {k: round(v - t_drive, 3) for k, v in sorted(first.items(), key=lambda kv: kv[1])}
    # per-wheel episodes
    eps = []
    cur = [('OK', None)] * 4
    for t, d in o:
        for i, st in enumerate(d['states']):
            if st != cur[i][0]:
                if cur[i][0] != 'OK':
                    eps.append((TP.CORNERS[i], cur[i][0], cur[i][1], t))
                cur[i] = (st, t)
    for i in range(4):
        if cur[i][0] != 'OK':
            eps.append((TP.CORNERS[i], cur[i][0], cur[i][1], o[-1][0] if o else t_end))
    # classify each alarm episode with the ground truth: 'stall' if the robot followed < 50 % of the commanded speed
    # (wheel-corner speed incl. yaw) during it, i.e. it really was stopped / stalling; else 'false'
    def cls(a, b):
        g = [v for t, v in sp if a <= t <= b]
        c = [sum(abs(x) for x in d) / 4 * 0.04 for t, d in cmd if a - 0.3 <= t <= b]
        if not g or not c:
            return 'false'
        return 'stall' if sum(g) / len(g) < 0.5 * max(sum(c) / len(c), 0.02) else 'false'
    gs = gt_wheel_slip(sr, t_drive, t_end)
    res['slip'] = slip_metrics(gs, eps, sp, t_drive) if gs else None

    def gt_slip_ok(w, a, b):      # GT confirms wheel slip during a SLIPPING / STUCK episode
        seg = [abs(x[1]) for x in gs.get(w, []) if a - 0.3 <= x[0] <= b]
        return bool(seg) and max(seg) >= GT_CLEAN
    res['episodes'] = [(w, s, round(a - t_drive, 2), round(b - a, 2),
                        'slip' if s in ('SLIPPING', 'STUCK') and gt_slip_ok(w, a, b) else cls(a, b))
                       for w, s, a, b in eps]
    stuck_eps = []
    on = None
    for t, d in o:
        if d['stuck'] and on is None:
            on = t
        elif not d['stuck'] and on is not None:
            stuck_eps.append((on, t))
            on = None
    if on is not None:
        stuck_eps.append((on, o[-1][0]))
    if stall is not None:
        al = [a for w, s_, a, b in eps if s_ in ('STUCK', 'BLOCKED', 'HANGING') and b >= stall - 0.5]
        res['stall_latency'] = round(min(al) - stall, 3) if al else None
    if expect == 'none':
        fe = [e for e, r in zip(eps, res['episodes']) if r[4] == 'false']
        res['alarm_episodes'] = len(eps)
        res['true_stall_episodes'] = len(eps) - len(fe)
        res['false_alarms'] = len(fe)
        res['false_alarm_s'] = round(sum(b - a for _, _, a, b in fe), 2)
        res['false_stuck_s'] = round(sum(b - a for a, b in stuck_eps), 2)
        res['drive_s'] = round(t_end - t_drive, 1)
    else:
        lim = (gt_ev if gt_ev is not None else t_end) - 0.3
        fa = [e for e, r in zip(eps, res['episodes']) if e[2] < lim and r[4] == 'false']
        res['false_alarms'] = len(fa)
        tgt = expect
        tdet = first.get(tgt)
        if expect in ('STUCK', 'HANGING'):
            tdet = first.get('stuck_topic') if tdet is None else min(tdet, first.get('stuck_topic', 1e9))
        res['detect'] = None if tdet is None else round(tdet - t_drive, 3)
        res['latency'] = None if (tdet is None or gt_ev is None) else round(tdet - gt_ev, 3)
        res['any_alarm_latency'] = None
        alarm = [first[k] for k in ('STUCK', 'BLOCKED', 'HANGING') if k in first]
        if alarm and gt_ev is not None:
            res['any_alarm_latency'] = round(min(alarm) - gt_ev, 3)
    return res


def dump(name, rows, outs, every=0.1):
    sr = [r for r in rows if r[3] == name]
    t_drive = next((d['t'] for t, k, d, sc in sr if k == 'mark' and d.get('ev') == 'drive'), sr[0][0])
    gt = [(t, d['masqiller']) for t, k, d, sc in sr if k == 'gt' and 'masqiller' in d]
    sp = speed_series(gt)
    flw = [(t, d.get('front_left_wheel')) for t, k, d, sc in sr if k == 'gt']
    nxt = -1e9
    for t, d, sc in outs:
        if sc != name or t < nxt:
            continue
        nxt = t + every
        g = min(sp, key=lambda x: abs(x[0] - t))[1] if sp else float('nan')
        gx = min(gt, key=lambda x: abs(x[0] - t))[1] if gt else [float('nan')] * 3
        fz = min(flw, key=lambda x: abs(x[0] - t))[1] if flw else None
        b = d['body']
        ws = d['wheels']
        print(f"{t - t_drive:6.2f} gt v={g:5.3f} x={gx[0]:6.3f} z={gx[2]:.3f} flz={fz[2] if fz else float('nan'):.3f} | "
              f"ekf {b['ekf'][0]:6.3f} obs {b['observer'][0]:6.3f} {'C' if b['observer_coupled'] else 'D'} "
              f"rms {b['wheel_lsq_rms']:.3f} r/p {math.degrees(b['roll'] or 0):5.1f}/{math.degrees(b['pitch'] or 0):5.1f} | "
              + ' '.join(f"{w['state'][:4]} s{w['slip']:+.2f} rim{w['rim_v']:+.3f} c{(w['cmd_v'] or 0):+.2f} "
                         f"L{(w['load'] if w['load'] is not None else -1):.2f} sp{(w['spring'] or 0)*1000:+.1f}"
                         f"{'D' if w['full_droop'] else ''} tof{w['tof'] if isinstance(w['tof'], str) else round(w['tof'] or -1, 3)}"
                         f"/{w['tof_expected']}"
                         for w in ws))


MOTOR = {   # gearbox-output Kt N eta (N m/A), no-load current, stall torque (motor_model.yaml constants)
    '330': dict(enc_cpr=827.0, current_kout=0.0963, current_i0=0.08, current_stall_torque=0.108),
    '107': dict(enc_cpr=2464.0, current_kout=0.2581, current_i0=0.06, current_stall_torque=0.294),
    # 330 rpm with gear efficiency 0.6 (motor_variant jgb37_520_12v_330rpm_eta06; tau_avail at rest 2.02x eta 0.297)
    '330e6': dict(enc_cpr=827.0, current_kout=0.1947, current_i0=0.08, current_stall_torque=0.218),
}


def configs(motor):
    m = MOTOR[motor]
    base = dict(current_kout=m['current_kout'], current_i0=m['current_i0'],
                current_stall_torque=m['current_stall_torque'])
    return {
        'ideal': dict(base),                                                  # sim truth, motor-model torque
        'degraded': dict(base, degrade=True, enc_cpr=m['enc_cpr']),           # Teensy + VNH5019 CS + encoder
        'L298N_ideal': dict(base, torque_source='none'),                      # no current sense
        'L298N_degraded': dict(base, degrade=True, enc_cpr=m['enc_cpr'], torque_source='none'),
    }


def summarize(res):
    stuck = [r for r in res if r['expect'] != 'none']
    normal = [r for r in res if r['expect'] == 'none']
    lat = [r['latency'] for r in stuck if r.get('latency') is not None]
    return dict(n_stuck=len(stuck), detected=sum(1 for r in stuck if r.get('detect') is not None),
                max_latency=max(lat) if lat else None, latencies={r['scenario']: r.get('latency') for r in stuck},
                false_alarms_normal=sum(r['false_alarms'] for r in normal),
                false_alarm_s_normal=round(sum(r['false_alarm_s'] for r in normal), 2),
                false_alarms_before_event=sum(r['false_alarms'] for r in stuck),
                normal_drive_s=round(sum(r['drive_s'] for r in normal), 1),
                slip=slip_summary(res))


def slip_summary(res):
    ge = [dict(d, scenario=r['scenario']) for r in res if r.get('slip') for d in r['slip']['gt_episodes']]
    fs = [(r['scenario'],) + tuple(f) for r in res if r.get('slip') for f in r['slip']['false_slip']]
    lat = sorted(d['latency'] for d in ge if d['latency'] is not None)
    return dict(n_gt=len(ge), detected=sum(1 for d in ge if d['detected']),
                class_ok=sum(1 for d in ge if d['class_ok']),
                max_latency=lat[-1] if lat else None, median_latency=lat[len(lat) // 2] if lat else None,
                missed=[(d['scenario'], d['wheel'], d['t'], d['dur'], d['kind']) for d in ge if not d['detected']],
                false_slip=fs)


def matrix(files, motor, seeds, extra):
    # each file is its own sim (its own sim-time base): replay them separately. A scenario re-run in a later
    # file replaces the earlier one (only_last).
    data = [(f, load(f)) for f in files]
    last = {}
    for f, rows in data:
        for t, k, d, sc in rows:
            if k == 'scenario':
                last[d['name']] = f
    out = {}
    for cname, prm in configs(motor).items():
        runs = []
        for sd in (seeds if prm.get('degrade') else [1]):
            p = dict(prm, degrade_seed=sd, **extra)
            res = []
            for f, rows in data:
                names = [d['name'] for t, k, d, sc in rows if k == 'scenario' and last[d['name']] == f]
                if not names:
                    continue
                outs, _ = replay(rows, p)
                for nm in names:
                    r = scenario_metrics(nm, rows, outs)
                    r['file'] = os.path.basename(f)
                    res.append(r)
            runs.append(dict(seed=sd, summary=summarize(res), scenarios=res))
        out[cname] = runs
        for rr in runs:
            sm = rr['summary']
            print(f"{cname:15s} seed {rr['seed']}: detected {sm['detected']}/{sm['n_stuck']} max latency "
                  f"{sm['max_latency']} | false alarms normal {sm['false_alarms_normal']} ({sm['false_alarm_s_normal']} s of "
                  f"{sm['normal_drive_s']} s), before event {sm['false_alarms_before_event']} | {sm['latencies']}", flush=True)
            ss = sm['slip']
            print(f"{'':15s} GT slip episodes {ss['n_gt']}: detected {ss['detected']}, class ok {ss['class_ok']}, "
                  f"latency median {ss['median_latency']} max {ss['max_latency']} | false slip alarms "
                  f"{len(ss['false_slip'])} {ss['false_slip'][:6]} | missed {ss['missed'][:6]}", flush=True)
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--matrix', default='', help='330 | 107: ideal / degraded / L298N replays')
    ap.add_argument('--seeds', default='1,2,3')
    ap.add_argument('files', nargs='+')
    ap.add_argument('--params', default='{}')
    ap.add_argument('--live', action='store_true')
    ap.add_argument('--dump', default='')
    ap.add_argument('--every', type=float, default=0.1)
    ap.add_argument('--json', default='')
    a = ap.parse_args()
    if a.matrix:
        out = matrix(a.files, a.matrix, [int(x) for x in a.seeds.split(',')], json.loads(a.params))
        if a.json:
            json.dump(out, open(a.json, 'w'), indent=1)
        return
    allres = []
    for f in a.files:
        rows = load(f)
        outs, _ = replay(rows, json.loads(a.params)) if not a.live or a.dump else ([], None)
        if a.dump:
            dump(a.dump, rows, outs, a.every)
            continue
        names = [d['name'] for t, k, d, sc in rows if k == 'scenario']
        for nm in names:
            r = scenario_metrics(nm, rows, outs, a.live)
            r['file'] = os.path.basename(f)
            allres.append(r)
            print(json.dumps(r))
    if a.json:
        json.dump(allres, open(a.json, 'w'), indent=1)


if __name__ == '__main__':
    main()
