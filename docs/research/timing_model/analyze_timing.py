#!/usr/bin/env python3
"""Metrics of the timing-model evaluation (data/<TAG>.jsonl from timing_eval.py + data/<TAG>_gt.jsonl).

  python3 analyze_timing.py TAG [TAG ...]      -> results/metrics_<TAG>.json, console table

Per variant and scenario (all times SIM time; 'recv' = when the eval node received a message):
  drift      square / spin: estimator motion over the run (start -> end, both at rest) in its own start frame vs the
             GT motion in the GT start frame: end position error (m), end yaw error (deg); 'track' = RMS of the same
             error along the run with GT sampled at each message STAMP; 'live' = RMS of the error of the newest
             estimate available at each recv time vs GT at that time (what a controller acts on)
  lags       cross-correlation lags (ms): wheel command (driver) -> plant wheel speed; plant -> Jetson /joint_states;
             GT body speed -> EKF twist (recv time)
  pursuit    GT cross-track error to the commanded square (RMS / max, m), EKF-frame cross-track, lap time,
             command roughness (RMS of the change of the commanded yaw rate / velocity between controller cycles)
  guard      reaction times from the GT pitch crossing p* (flat margin - stop_deg, margin falls 1:1 with pitch):
             guard output zero, driver wheel command falls, plant wheel command falls, plant wheel speed < 90 %
  lidar      square / spin scans: points of each scan put in the world with the GT laser pose at the scan stamp
             (and at stamp + scan_time / 2), distance to the arena walls / posts: RMS, p95 (cm), share > 5 cm
"""
import bisect
import json
import math
import os
import sys
from collections import defaultdict

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
MOUNT = (-0.06, 0.0)
POSTS = [(2.6, -1.8), (-1.9, 2.4), (-2.5, -2.2), (2.4, 2.6)]
WALL = 3.5


def load(tag):
    D = defaultdict(list)
    for line in open(os.path.join(HERE, 'data', f'{tag}.jsonl')):
        try:
            t, k, d = json.loads(line)
        except ValueError:
            continue
        D[k].append((t, d))
    gt = []
    gp = os.path.join(HERE, 'data', f'{tag}_gt.jsonl')
    if os.path.exists(gp):
        for line in open(gp):
            try:
                r = json.loads(line)
            except ValueError:
                continue
            m = r[2].get('masqiller')
            if m:
                x, y, z, qx, qy, qz, qw = m
                yaw = math.atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))
                pitch = math.asin(max(-1, min(1, 2 * (qw * qy - qz * qx))))
                gt.append((r[0], x, y, yaw, pitch))
    gt.sort()
    return D, np.array(gt)


class GT:
    def __init__(s, arr):
        s.t = arr[:, 0]; s.x = arr[:, 1]; s.y = arr[:, 2]; s.yaw = np.unwrap(arr[:, 3]); s.pitch = arr[:, 4]

    def at(s, t):
        t = np.asarray(t, dtype=float)
        return np.interp(t, s.t, s.x), np.interp(t, s.t, s.y), np.interp(t, s.t, s.yaw)

    def body_speed(s, t, h=0.05):
        x0, y0, w0 = s.at(t - h); x1, y1, w1 = s.at(t + h)
        c, sn = np.cos(w0), np.sin(w0)
        dx, dy = x1 - x0, y1 - y0
        return (c * dx + sn * dy) / (2 * h), (-sn * dx + c * dy) / (2 * h), (w1 - w0) / (2 * h)


def rel(x, y, w, x0, y0, w0):
    c, s = math.cos(w0), math.sin(w0)
    dx, dy = x - x0, y - y0
    return c * dx + s * dy, -s * dx + c * dy, w - w0


def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


def windows(D):
    """-> list of (variant, scen, t_start, t_end, extras)."""
    out = []; cur = None; extra = {}
    for t, d in D['mark']:
        if d['ev'] == 'start':
            cur = (d['variant'], d['scen'], t); extra = {}
        elif d['ev'] in ('path', 'pursuit_done'):
            extra[d['ev']] = (t, d)
        elif d['ev'] == 'end' and cur:
            out.append((cur[0], cur[1], cur[2], t, dict(extra, rtf=d.get('rtf'))))
            cur = None
    return out


def drift(est, g, a, b, settle_end=0.4):
    """est rows (recv, [stamp, x, y, yaw, vx, vy, wz])."""
    rows = [(t, d) for t, d in est if a <= t <= b]
    if len(rows) < 20:
        return None
    st = np.array([d[0] for t, d in rows]); rv = np.array([t for t, d in rows])
    ex = np.array([d[1] for t, d in rows]); ey = np.array([d[2] for t, d in rows])
    ew = np.unwrap(np.array([d[3] for t, d in rows]))
    i0 = 0
    i1 = int(np.searchsorted(st, b - settle_end)) - 1
    i1 = max(min(i1, len(st) - 1), 1)
    gx, gy, gw = g.at(st)
    r_e = rel(ex, ey, ew, ex[i0], ey[i0], ew[i0])
    r_g = rel(gx, gy, gw, gx[i0], gy[i0], gw[i0])
    err = np.hypot(r_e[0] - r_g[0], r_e[1] - r_g[1]); yerr = wrap(r_e[2] - r_g[2])
    # live: newest estimate at each recv time vs GT at that recv time
    lx, ly, lw = g.at(rv)
    l_g = rel(lx, ly, lw, gx[i0], gy[i0], gw[i0])
    lerr = np.hypot(r_e[0] - l_g[0], r_e[1] - l_g[1]); lyerr = wrap(r_e[2] - l_g[2])
    path = float(np.sum(np.hypot(np.diff(gx), np.diff(gy))))
    return dict(end_pos_m=round(float(err[i1]), 4), end_yaw_deg=round(math.degrees(float(yerr[i1])), 3),
                track_rms_m=round(float(np.sqrt(np.mean(err[:i1] ** 2))), 4),
                track_yaw_rms_deg=round(math.degrees(float(np.sqrt(np.mean(yerr[:i1] ** 2)))), 3),
                live_rms_m=round(float(np.sqrt(np.mean(lerr[:i1] ** 2))), 4),
                live_yaw_rms_deg=round(math.degrees(float(np.sqrt(np.mean(lyerr[:i1] ** 2)))), 3),
                age_ms=round(1000 * float(np.mean(rv - st)), 1), gt_path_m=round(path, 3),
                gt_turn_deg=round(math.degrees(float(r_g[2][i1])), 1))


def xcorr_lag(ta, va, tb, vb, a, b, maxlag=0.15, step=0.001):
    """Lag tau (s) that best maps signal a onto b: b(t + tau) ~ a(t)."""
    if len(ta) < 10 or len(tb) < 10:
        return None
    tt = np.arange(a + maxlag, b - maxlag, 0.005)
    if len(tt) < 20:
        return None
    A = np.interp(tt, ta, va)
    if np.std(A) < 1e-6:
        return None
    best, bl = None, None
    for lag in np.arange(-0.02, maxlag, step):
        B = np.interp(tt + lag, tb, vb)
        e = float(np.mean((A - B) ** 2))
        if best is None or e < best:
            best, bl = e, lag
    return round(1000 * bl, 1)


def lags(D, g, a, b, timing):
    out = {}
    wc = [(t, d) for t, d in D['wcmd'] if a <= t <= b]
    plant_js = 'jst' if timing else 'js'
    pj = [(d[0], d[1]) for t, d in D[plant_js] if a - 0.2 <= t <= b + 0.2]
    jj = [(t, d[1]) for t, d in D['js'] if a - 0.2 <= t <= b + 0.2]
    if wc and pj:
        res = []
        for i in range(4):
            res.append(xcorr_lag([t for t, d in wc], [d[i] for t, d in wc], [t for t, v in pj], [v[i] for t, v in pj], a, b))
        res = [r for r in res if r is not None]
        out['cmd_to_plant_ms'] = round(float(np.mean(res)), 1) if res else None
    if timing and pj and jj:
        res = []
        for i in range(4):
            res.append(xcorr_lag([t for t, v in pj], [v[i] for t, v in pj], [t for t, v in jj], [v[i] for t, v in jj], a, b))
        res = [r for r in res if r is not None]
        out['plant_to_jetson_js_ms'] = round(float(np.mean(res)), 1) if res else None
    for k in ('ekf', 'ekf_lag', 'ekf_pred', 'odom'):
        e = [(t, d) for t, d in D[k] if a - 0.2 <= t <= b + 0.2]
        if len(e) < 20:
            continue
        tt = np.array([t for t, d in e])
        gt_t = np.arange(a, b, 0.01)
        vx, vy, wz = g.body_speed(gt_t)
        out[f'{k}_vx_lag_ms'] = xcorr_lag(gt_t, vx, tt, np.array([d[4] for t, d in e]), a, b)
        out[f'{k}_wz_lag_ms'] = xcorr_lag(gt_t, wz, tt, np.array([d[6] for t, d in e]), a, b)
    imu = [(t, d) for t, d in D['imu'] if a <= t <= b]
    if imu:
        out['imu_age_ms'] = round(1000 * float(np.mean([t - d[0] for t, d in imu])), 2)
    js = [(t, d) for t, d in D['js'] if a <= t <= b]
    if js:
        out['js_age_ms'] = round(1000 * float(np.mean([t - d[0] for t, d in js])), 2)
    return out


def seg_dist(px, py, ax, ay, bx, by):
    vx, vy = bx - ax, by - ay
    L2 = vx * vx + vy * vy
    f = np.clip(((px - ax) * vx + (py - ay) * vy) / L2, 0, 1)
    return np.hypot(px - (ax + f * vx), py - (ay + f * vy))


def pursuit(D, g, a, b, ex):
    if 'path' not in ex:
        return None
    tp, pd = ex['path']
    x0, y0, w0 = pd['frame']; side = pd['side']
    tdone = ex.get('pursuit_done', (b, {}))[0]
    corners = [(0, 0), (side, 0), (side, side), (0, side), (0, 0)]
    e = [(t, d) for t, d in D['ekf'] if t <= tp]
    if not e:
        return None
    # EKF pose at the path mark (the frame the path was laid out in) and GT pose at the same stamp
    es = e[-1][1]
    gx0, gy0, gw0 = g.at(es[0])
    # path in the GT frame: GT(es) * EKF(es)^-1 * EKF(frame) * corner
    def to_gt(px, py):
        c, s = math.cos(w0), math.sin(w0)
        X, Y = x0 + c * px - s * py, y0 + s * px + c * py           # EKF frame
        rx, ry, _ = rel(X, Y, 0, es[1], es[2], es[3])              # relative to the EKF pose at es
        c2, s2 = math.cos(gw0), math.sin(gw0)
        return float(gx0 + c2 * rx - s2 * ry), float(gy0 + s2 * rx + c2 * ry)
    cg = [to_gt(*c) for c in corners]
    ce = [(x0 + math.cos(w0) * px - math.sin(w0) * py, y0 + math.sin(w0) * px + math.cos(w0) * py) for px, py in corners]
    tt = np.arange(tp, tdone, 0.02)
    if len(tt) < 10:
        return None
    gx, gy, _ = g.at(tt)
    dg = np.min([seg_dist(gx, gy, *cg[i], *cg[i + 1]) for i in range(4)], axis=0)
    er = [(t, d) for t, d in D['ekf'] if tp <= t <= tdone]
    exx = np.array([d[1] for t, d in er]); eyy = np.array([d[2] for t, d in er])
    de = np.min([seg_dist(exx, eyy, *ce[i], *ce[i + 1]) for i in range(4)], axis=0) if len(er) else np.array([0.0])
    pp = [(t, d) for t, d in D['pp'] if tp <= t <= tdone]
    rough_w = rough_v = None
    if len(pp) > 3:
        dtc = 1.0 / pd['rate']
        wz = np.array([d[2] for t, d in pp]); vx = np.array([d[0] for t, d in pp]); vy = np.array([d[1] for t, d in pp])
        rough_w = round(float(np.sqrt(np.mean((np.diff(wz) / dtc) ** 2))), 3)
        rough_v = round(float(np.sqrt(np.mean((np.hypot(np.diff(vx), np.diff(vy)) / dtc) ** 2))), 3)
    done = ex.get('pursuit_done', (None, {}))[1]
    return dict(rate=pd['rate'], gt_xtrack_rms_m=round(float(np.sqrt(np.mean(dg ** 2))), 4),
                gt_xtrack_max_m=round(float(np.max(dg)), 4), gt_xtrack_p95_m=round(float(np.percentile(dg, 95)), 4),
                ekf_xtrack_rms_m=round(float(np.sqrt(np.mean(de ** 2))), 4), lap_s=round(tdone - tp, 2),
                completed=bool(done.get('idx', 0) >= done.get('n', 1) - 3) if done else False,
                cmd_dwz_rms=rough_w, cmd_dv_rms=rough_v)


def guard(D, g, a, b, timing, cfg):
    if not cfg:
        return None
    pstar = math.radians(cfg['flat_margin'] - cfg['stop_deg'])
    tt = g.t[(g.t >= a) & (g.t <= b)]
    pt = np.abs(g.pitch[(g.t >= a) & (g.t <= b)])
    idx = np.nonzero(pt >= pstar)[0]
    if not len(idx):
        return dict(note='p* not reached', max_pitch_deg=round(math.degrees(float(pt.max())), 2) if len(pt) else None)
    t_gt = float(tt[idx[0]])
    out = dict(p_star_deg=round(math.degrees(pstar), 2))
    cg = [(t, d) for t, d in D['cmdg'] if t_gt - 1.0 <= t <= b]
    t_g = next((t for t, d in cg if abs(d[0]) < 1e-3 and t >= t_gt - 0.5), None)
    out['guard_zero_ms'] = None if t_g is None else round(1000 * (t_g - t_gt), 1)
    ref = t_g if t_g is not None else t_gt

    def first_drop(rows, key):
        pre = [key(d) for t, d in rows if ref - 0.6 <= t < ref - 0.1]
        if not pre:
            return None
        cruise = float(np.median(pre))
        return next((t for t, d in rows if t >= ref - 0.2 and key(d) < 0.97 * cruise), None)
    mean_abs = lambda d: sum(abs(x) for x in d) / 4                 # noqa: E731
    wc = [(t, d) for t, d in D['wcmd'] if t_gt - 1.5 <= t <= b]
    t_w = first_drop(wc, mean_abs)
    out['driver_cmd_drop_ms'] = None if t_w is None else round(1000 * (t_w - t_gt), 1)
    if timing:
        wt = [(t, d) for t, d in D['wcmdt'] if t_gt - 1.5 <= t <= b]
        t_p = first_drop(wt, mean_abs)
        out['plant_cmd_drop_ms'] = None if t_p is None else round(1000 * (t_p - t_gt), 1)
    else:
        out['plant_cmd_drop_ms'] = out['driver_cmd_drop_ms']
    pj = [(d[0], d[1]) for t, d in D['jst' if timing else 'js'] if t_gt - 1.5 <= t <= b]
    pre = [mean_abs(v) for t, v in pj if t_gt - 0.6 <= t < t_gt - 0.1]
    if pre:
        cr = float(np.median(pre))
        t_s = next((t for t, v in pj if t >= t_gt - 0.2 and mean_abs(v) < 0.9 * cr), None)
        out['wheel_speed_90_ms'] = None if t_s is None else round(1000 * (t_s - t_gt), 1)
    # GT distance travelled after the crossing (how far it climbs before stopping)
    gx, gy, _ = g.at(np.array([t_gt, b - 4.5]))
    out['overrun_m'] = round(float(math.hypot(gx[1] - gx[0], gy[1] - gy[0])), 3)
    return out


def arena_dist(px, py):
    d = np.minimum.reduce([np.abs(px - WALL), np.abs(px + WALL), np.abs(py - WALL), np.abs(py + WALL)])
    for cx, cy in POSTS:
        dx = np.maximum(np.abs(px - cx) - 0.1, 0); dy = np.maximum(np.abs(py - cy) - 0.1, 0)
        inside = (np.abs(px - cx) < 0.1) & (np.abs(py - cy) < 0.1)
        dp = np.where(inside, 0.0, np.hypot(dx, dy))
        d = np.minimum(d, dp)
    return d


def lidar(D, g, a, b, kind):
    rows = [(t, d) for t, d in D[kind] if a <= t <= b]
    res = {'stamp': [], 'mid': []}
    wz_all = []
    for t, d in rows:
        stamp, scan_time, tinc, amin, ainc, r = d
        r = np.array(r, dtype=float) / 1000.0
        th = amin + ainc * np.arange(len(r))
        ok = (r > 0.3)
        r, th = r[ok], th[ok]
        if not len(r):
            continue
        for key, ts in (('stamp', stamp), ('mid', stamp + (scan_time or 0) / 2 if kind == 'scan' else stamp)):
            x, y, w = g.at(ts)
            lx = x + math.cos(w) * MOUNT[0] - math.sin(w) * MOUNT[1]
            ly = y + math.sin(w) * MOUNT[0] + math.cos(w) * MOUNT[1]
            px = lx + r * np.cos(th + w); py = ly + r * np.sin(th + w)
            dd = arena_dist(px, py)
            dd = dd[dd < 0.5]
            res[key].append(dd)
        wz_all.append(abs(float(g.body_speed(np.array([stamp]))[2][0])))
    out = {}
    for key, L in res.items():
        if not L:
            continue
        dd = np.concatenate(L)
        out[key] = dict(rms_cm=round(100 * float(np.sqrt(np.mean(dd ** 2))), 2), p95_cm=round(100 * float(np.percentile(dd, 95)), 2),
                        gt5cm_pct=round(100 * float(np.mean(dd > 0.05)), 2), n_scans=len(L))
    out['mean_abs_wz'] = round(float(np.mean(wz_all)), 3) if wz_all else None
    return out


def analyze(tag):
    D, gtarr = load(tag)
    g = GT(gtarr)
    cfg = next((d for t, d in D['mark'] if d['ev'] == 'guard_cfg'), None)
    timing = bool(D['jst'])
    out = defaultdict(dict)
    for v, sc, a, b, ex in windows(D):
        r = dict(rtf=ex.get('rtf'))
        if sc in ('square', 'spin'):
            r['drift'] = {k: drift(D[k], g, a, b) for k in ('ekf', 'ekf_lag', 'ekf_pred', 'odom') if D[k]}
            r['lags'] = lags(D, g, a, b, timing)
            r['lidar'] = {k: lidar(D, g, a, b, k) for k in ('scan', 'scant') if D[k]}
        elif sc.startswith('pursuit'):
            r['pursuit'] = pursuit(D, g, a, b, ex)
            r['lags'] = lags(D, g, a, b, timing)
        elif sc == 'guard':
            r['guard'] = guard(D, g, a, b, timing, cfg)
        out[v][sc] = r
    res = dict(tag=tag, guard_cfg=cfg, timing_session=timing, variants=out,
               teensy_stats=D['tstats'][-1][1] if D['tstats'] else None)
    json.dump(res, open(os.path.join(HERE, 'results', f'metrics_{tag}.json'), 'w'), indent=1)
    return res


def table(res):
    for v, scs in res['variants'].items():
        for sc, r in scs.items():
            s = f"{v:13s} {sc:9s} rtf {r.get('rtf')}"
            if 'drift' in r:
                e = r['drift'].get('ekf') or {}
                s += (f" | EKF end {e.get('end_pos_m')} m {e.get('end_yaw_deg')} deg, live {e.get('live_rms_m')} m "
                      f"{e.get('live_yaw_rms_deg')} deg age {e.get('age_ms')} ms")
                l = r['lags']
                s += f" | lag cmd->plant {l.get('cmd_to_plant_ms')} plant->js {l.get('plant_to_jetson_js_ms')} ekf wz {l.get('ekf_wz_lag_ms')}"
                li = r.get('lidar', {}).get('scan', {})
                if li:
                    s += f" | lidar@stamp {li.get('stamp', {}).get('rms_cm')} cm @mid {li.get('mid', {}).get('rms_cm')} cm"
            if r.get('pursuit'):
                p = r['pursuit']
                s += f" | xtrack rms {p['gt_xtrack_rms_m']} max {p['gt_xtrack_max_m']} lap {p['lap_s']} s dwz {p['cmd_dwz_rms']}"
            if r.get('guard'):
                s += f" | guard {r['guard']}"
            print(s)


if __name__ == '__main__':
    for tag in sys.argv[1:]:
        table(analyze(tag))
