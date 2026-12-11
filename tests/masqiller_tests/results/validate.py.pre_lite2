#!/usr/bin/env python3
"""Validate masqiller lite against Gazebo results that already exist (no Gazebo run needed).

  V1 C1 slope ladder   masqiller_tests/results/slope_{vnh,l298}_*.txt   (motor model on, 8 motor/driver cases x 5 angles)
  V2 motor diag        masqiller_tests/results/motor_diag_fixed.txt     (330 rpm eta 0.6 on the 5 deg board)
  V3 A6 grip tables    masqiller_tests/a6/sim_tables.md                 (ideal servo; drawbar, climb, hold, lateral)
  V4 A7 tip angles     masqiller_tests/a7/tables.md                     (static tilt, spring-aware)
  V5 phase-1 moves     masqiller_phase1.json                            (steady forward / crab / spin)
Writes results/validation.md and results/validation.json. Every Gazebo number is parsed from those files.
"""
import json
import math
import os
import re
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from masq_lite import MasqLite                                       # noqa: E402
from terrain import SlopeBoard, Incline, Flat                         # noqa: E402

MT = os.path.expanduser('~/swerve_metrics/masqiller_tests')
OUT = os.path.join(HERE, 'results'); os.makedirs(OUT, exist_ok=True)
G = 9.81


def gz_report(path):
    for line in open(path):
        if line.startswith('REPORT '):
            return json.loads(line[7:])
    return None


# ---------------------------------------------------------------------------------------------------- V1
def v1_slope_ladder(elec_w=12.0, lft=0.0):
    cases = [('vnh5019', '330rpm'), ('vnh5019', '330rpm_eta06'), ('vnh5019', '107rpm'), ('vnh5019', '107rpm_enc'),
             ('l298n', '330rpm'), ('l298n', '330rpm_eta06'), ('l298n', '107rpm'), ('l298n', '107rpm_enc')]
    tag = {'vnh5019': 'vnh', 'l298n': 'l298'}
    ang = [5, 10, 15, 20, 25]
    V = [v for d, v in cases for a in ang]; D = [d for d, v in cases for a in ang]
    A = np.radians([a for d, v in cases for a in ang]); N = len(A)
    s = MasqLite(N, terrain=SlopeBoard(A), variant=V, driver=D, load_filter_tau=lft); s.p_elec = elec_w
    # C1_std: settle 4 s, vx 0.3 for 6 s (pose every 0.5 s), hold 5 s
    s.step(400); s.set_twist(0.3); up = []; cur = []; pmax = np.zeros(N)
    for k in range(600):
        s.step(); cur.append(s.ibat.copy())
        if k % 50 == 49:
            up.append(s.pos[:, 0].copy()); pmax = np.maximum(pmax, np.abs(np.degrees(s.pitch)))
    p1 = s.pos[:, 0].copy(); s.set_twist(0.0); cur_drive = np.mean(cur, 0)
    for k in range(500):
        s.step(); cur.append(s.ibat.copy())
        if k == 99: ph = s.pos[:, 0].copy()
    p2 = s.pos[:, 0].copy()
    ca = np.cos(A); prog = np.maximum(0, (p1 - 1.0) / ca); vend = (up[-1] - up[-5]) / ca / 2.0
    steady = np.all(np.diff(np.array(up[-5:]), axis=0) > 0.005, axis=0)
    out = np.where(prog >= 0.70, 'success', np.where(p2 < p1 - 0.02, 'slide', np.where(steady & (vend > 0.03), 'slow', 'stall')))
    creep = np.abs(p2 - ph) / ca * 1e3; ibat = np.mean(cur, 0)   # gz averaged drive + hold
    rows = []
    for i in range(N):
        d, v, a = D[i], V[i], int(round(math.degrees(A[i])))
        f = os.path.join(MT, 'results', 'slope_%s_%s.txt' % (tag[d], v)); gz = gz_report(f) if os.path.exists(f) else None
        g = gz['slopes'][str(a)] if gz else {}
        rows.append(dict(driver=d, variant=v, deg=a, lite_progress=round(prog[i], 3), gz_progress=g.get('progress_m'),
                         lite_outcome=str(out[i]), gz_outcome=g.get('outcome'), lite_vend=round(vend[i], 3), gz_vend=g.get('v_end_mps'),
                         lite_pitch=round(pmax[i], 1), gz_pitch=g.get('max_pitch_deg'), lite_ibat=round(ibat[i], 2), lite_ibat_drive=round(cur_drive[i], 2),
                         gz_ibat=g.get('mean_batt_a'), lite_creep_mm=round(creep[i], 1), gz_creep_mm=g.get('creep_mm')))
    return rows


# ---------------------------------------------------------------------------------------------------- V2
def v2_motor_diag(elec_w=12.0, lft=0.0):
    """330 rpm eta 0.6 / VNH5019 (motor_diag.sh), C1 5 deg start, 0.3 m/s for 8 s: samples at the gz times."""
    gz = {}
    for line in open(os.path.join(MT, 'results/motor_diag_fixed.txt')):
        m = re.match(r't=\s*([\d.]+) vx=0.3 x=\s*([-\d.]+) pitch=\s*([-\d.]+) .*? w=\[([^\]]*)\].*?tauL=\[([^\]]*)\].*?I=\[([^\]]*)\]', line)
        if m:
            gz[float(m.group(1))] = dict(x=float(m.group(2)), pitch=float(m.group(3)), w=float(m.group(4).split(',')[0]),
                                         tauL=float(m.group(5).split(',')[0]), I=float(m.group(6).split(',')[0]))
    s = MasqLite(1, terrain=SlopeBoard(math.radians(5)), variant='330rpm_eta06', driver='vnh5019', load_filter_tau=lft); s.p_elec = elec_w
    s.step(400); s.set_twist(0.3); rows = []; t = 0.0
    for k in range(1, 801):
        s.step(); t = k * 0.01
        key = round(t, 1)
        if abs(t - key) < 1e-6 and key in gz and key <= 7.0:
            g = gz[key]
            rows.append(dict(t=key, gz_x=g['x'], lite_x=round(s.pos[0, 0], 3), gz_pitch=g['pitch'], lite_pitch=round(math.degrees(s.pitch[0]), 1),
                             gz_w=g['w'], lite_w=round(s.w[0].mean(), 3), gz_tauL=g['tauL'], lite_tauL=round(float((s.fx[0] * s.r).mean()), 4),
                             gz_I=g['I'], lite_I=round(float(s.i_motor[0].mean()), 3), lite_tauL_sensed=round(float(np.abs(s.tl_f[0]).mean()), 4)))
    return rows


# ---------------------------------------------------------------------------------------------------- V3
SURF = ['default', 'asphalt', 'grass', 'sand']


def _ideal(n, terrain=None, surface='default'):
    s = MasqLite(n, terrain=terrain, surface=surface, motor='ideal'); return s


def v3_grip():
    res = {}
    # A drawbar: 0.3 m/s, backward force k W at ground level; settle 1.5 s, measure 3 s
    ks = np.round(np.arange(0, 1.11, 0.1), 2); combos = [(sf, k) for sf in SURF for k in ks]; N = len(combos)
    s = _ideal(N, surface=[c[0] for c in combos]); W = s.m[:, 0] * G
    s.ext_force[:, 0] = -np.array([c[1] for c in combos]) * W; s.set_twist(0.3); s.step(150)
    x0 = s.pos[:, 0].copy(); wsum = np.zeros(N)
    for _ in range(300): s.step(); wsum += s.w.mean(1)
    v = (s.pos[:, 0] - x0) / 3.0; wm = wsum / 300; slip = 1 - v / np.maximum(wm * s.r, 1e-6)
    res['drawbar'] = [dict(surface=c[0], dpw=float(c[1]), v=round(v[i], 3), slip=round(slip[i], 3), tipped=bool(s.tipped[i])) for i, c in enumerate(combos)]
    # B climb / C hold, emulated exactly like A6: flat ground, downhill force W sin(th) at ground level, normal
    # load W cos(th) (no slope load transfer). Also on a real incline (load transfer, can tip) for comparison.
    angs = np.arange(5, 50, 5); combos = [(sf, a) for sf in SURF for a in angs]; N = len(combos)
    th = np.radians([c[1] for c in combos])
    def mk(real):
        s = _ideal(N, terrain=Incline(th) if real else Flat(), surface=[c[0] for c in combos])
        if not real:
            s.nscale[:, 0] = np.cos(th); s.ext_force[:, 0] = -s.m[:, 0] * G * np.sin(th)
        return s
    for real in (False, True):
        s = mk(real); s.set_twist(0.3); s.step(150); x0 = s.pos[:, 0].copy(); wsum = np.zeros(N)
        for _ in range(300): s.step(); wsum += s.w.mean(1)
        f = np.cos(th) if real else 1.0
        v = (s.pos[:, 0] - x0) / 3.0 / f; slip = 1 - v / np.maximum(wsum / 300 * s.r, 1e-6)
        res['climb_real' if real else 'climb'] = [dict(surface=c[0], deg=int(c[1]), v=round(v[i], 3), slip=round(slip[i], 3),
                                                       tipped=bool(s.tipped[i])) for i, c in enumerate(combos)]
        s = mk(real); s.set_twist(0.0); s.step(150); x0 = s.pos[:, 0].copy(); s.step(300)
        vh = (s.pos[:, 0] - x0) / 3.0 / f
        res['hold_real' if real else 'hold'] = [dict(surface=c[0], deg=int(c[1]), v=round(vh[i], 4), tipped=bool(s.tipped[i]))
                                                for i, c in enumerate(combos)]
    # D lateral: crab 0.3 m/s in direction d (body), force -y of k W
    cases = [(sf, d, k) for sf in SURF for d, k in [(0, 0.1), (0, 0.2), (0, 0.3), (0, 0.4), (30, 0.2), (60, 0.2), (90, 0.2)]]
    N = len(cases); s = _ideal(N, surface=[c[0] for c in cases]); W = s.m[:, 0] * G
    dr = np.radians([c[1] for c in cases]); s.ext_force[:, 1] = -np.array([c[2] for c in cases]) * W
    s.set_twist(0.3 * np.cos(dr), 0.3 * np.sin(dr)); s.step(150); p0 = s.pos.copy(); s.step(300)
    dp = s.pos - p0; drift = np.degrees(np.arctan2(dp[:, 1], dp[:, 0]) - dr)
    drift = (drift + 180) % 360 - 180
    res['lateral'] = [dict(surface=c[0], steer=c[1], fyw=c[2], drift_deg=round(drift[i], 1)) for i, c in enumerate(cases)]
    return res


def parse_a6():
    t = open(os.path.join(MT, 'a6/sim_tables.md')).read(); out = {'drawbar': {}, 'climb': {}, 'lateral': {}, 'hold': {}}
    sec = t.split('### ')
    for blk in sec:
        lines = [l for l in blk.splitlines() if l.startswith('|')]
        if blk.startswith('A drawbar'):
            hdr = [h.strip() for h in lines[0].strip('|').split('|')]
            for l in lines[2:]:
                c = [x.strip() for x in l.strip('|').split('|')]; k = float(c[0])
                for h, cell in zip(hdr[1:], c[1:]):
                    m = re.match(r's ([-\d.]+) \(v ([-\d.]+)\)', cell); m2 = re.match(r'pushed back v ([-\d.]+)', cell)
                    if m: out['drawbar'][(h, k)] = (float(m.group(2)), float(m.group(1)))
                    elif m2: out['drawbar'][(h, k)] = (float(m2.group(1)), None)
        if blk.startswith('B climb detail'):
            for l in blk.splitlines():
                m = re.match(r'- ([\w,]+): (.*)', l)
                if m:
                    for a, sl, v in re.findall(r'(\d+) deg: s ([-\d.na]+) v ([-\d.]+)', m.group(2)):
                        out['climb'][(m.group(1), int(a))] = (float(v), None if sl == 'nan' else float(sl))
        if blk.startswith('B climb (emulated'):
            for l in lines[2:]:
                c = [x.strip() for x in l.strip('|').split('|')]
                out['hold'][c[0]] = (c[4], c[5])
        if blk.startswith('D lateral'):
            hdr = [h.strip() for h in lines[0].strip('|').split('|')]
            for l in lines[2:]:
                c = [x.strip() for x in l.strip('|').split('|')]
                for h, cell in zip(hdr[2:], c[2:]):
                    m = re.match(r'drift ([-+\d.]+) deg', cell)
                    if m: out['lateral'][(h, int(c[0]), float(c[1]))] = float(m.group(1))
    return out


# ---------------------------------------------------------------------------------------------------- V4
def v4_tip():
    t = open(os.path.join(MT, 'a7/tables.md')).read(); rows = []
    s = MasqLite(1)
    for l in t.splitlines():
        m = re.match(r'\| (narrow|mid|wide) w([-+\d.]+) h([\d.]+)( RIGID)? \| (\w+) \| ([\d.]+)° \| ([\d.]+)° \|.*?\| ([\d.]+)° \|', l)
        if not m: continue
        cfg, w, h, rigid, case, sim, tb, model = m.groups(); w = float(w); h = float(h)
        lip = 'lip' if cfg in ('mid', 'wide') and case.startswith('roll') else ''
        steer = math.pi / 2 if case in ('pitch_fwd', 'pitch_back') else 0.0
        d = 'roll_right' if case.startswith('roll') else ('pitch_back' if case == 'pitch_back' else 'pitch_fwd')
        if rigid: s.q_lo = s.q_hi = 0.0
        else: s.q_lo, s.q_hi = s.rp['susp_lo'], s.rp['susp_hi']
        a = s.static_tip_angle(d, lift=h, width=w, steer=steer)
        rows.append(dict(config='%s w%+.3f h%.2f%s' % (cfg, w, h, ' RIGID' if rigid else ''), case=case, gz=float(sim),
                         textbook=float(tb), a7_model=float(model), lite=round(a, 1), note='3 mm lip in gz (+0.4 deg)' if lip else ''))
    s.q_lo, s.q_hi = s.rp['susp_lo'], s.rp['susp_hi']
    return rows


# ---------------------------------------------------------------------------------------------------- V5
def v5_phase1():
    p = os.path.expanduser('~/swerve_metrics/masqiller_phase1.json'); txt = open(p).read(); gz = json.loads(txt[txt.index('{'):])
    s = MasqLite(3)
    s.set_twist(np.array([0.3, 0.0, 0.0]), np.array([0.0, -0.3, 0.0]), np.array([0.0, 0.0, 0.8])); s.step(300)
    rows = []
    for i, k in enumerate(['forward', 'sideways_right', 'spin_ccw']):
        g = gz[k]['steady']
        rows.append(dict(move=k, cmd=gz[k]['cmd'], gz=(g['vx'], g['vy'], g['wz']),
                         lite=tuple(round(float(x), 3) for x in s.V[i]),
                         gz_steer=list(gz[k]['steer_rad'].values()), lite_steer=[round(float(x), 3) for x in s.delta[i]]))
    return rows


# ---------------------------------------------------------------------------------------------------- report
def main():
    t0 = time.time(); R = {}
    R['slope'] = v1_slope_ladder(); R['slope_gzcompat'] = v1_slope_ladder(lft=0.3)
    R['motor_diag'] = v2_motor_diag(); R['motor_diag_gzcompat'] = v2_motor_diag(lft=0.3); R['grip'] = v3_grip(); R['tip'] = v4_tip()
    R['phase1'] = v5_phase1(); a6 = parse_a6(); R['wall_s'] = round(time.time() - t0, 1)
    json.dump(R, open(os.path.join(OUT, 'validation.json'), 'w'), indent=1, default=str)
    L = ['# masqiller lite vs Gazebo (existing results)', '', 'Generated by `lite/validate.py` in %.1f s wall.' % R['wall_s'], '']
    # V1
    L += ['## V1 C1 slope ladder (motor model on, default grip, 0.3 m/s for 6 s, electronics 12 W as in the gz runs)', '',
          'I_batt = mean battery current over the 6 s drive + 5 s hold (as slope_test.py); lite drive-only in brackets.', '',
          '| driver | motor | deg | progress gz | progress lite | outcome gz | outcome lite | v_end gz | v_end lite | max pitch gz / lite | I_batt gz / lite (A) |',
          '|---|---|---|---|---|---|---|---|---|---|---|']
    for r in R['slope']:
        L.append('| %s | %s | %d | %s | %.3f | %s | %s | %s | %.3f | %s / %.1f | %s / %.2f' % (
            r['driver'], r['variant'], r['deg'], r['gz_progress'], r['lite_progress'], r['gz_outcome'], r['lite_outcome'],
            r['gz_vend'] if r['gz_vend'] is not None else '-', r['lite_vend'], r['gz_pitch'], r['lite_pitch'], r['gz_ibat'], r['lite_ibat']) + ' (%.2f) |' % r['lite_ibat_drive'])
    sl = R['slope']; d = np.array([r['lite_progress'] - r['gz_progress'] for r in sl])
    oc = sum((r['lite_outcome'] == 'success') == (r['gz_outcome'] == 'success') for r in sl)
    climbs = lambda r, k: r[k + '_progress'] >= 0.3
    cc = sum(climbs(r, 'lite') == climbs(r, 'gz') for r in sl)
    R['slope_summary'] = dict(mean_diff=float(d.mean()), mae=float(np.abs(d).mean()), success_agree=oc, n=len(sl), climb03_agree=cc)
    L += ['', 'Progress lite - gz: mean %+.3f m, mean |diff| %.3f m. Success (>= 0.70 m) agrees in %d / %d; "gets >= 0.3 m up" agrees in %d / %d.' % (
        d.mean(), np.abs(d).mean(), oc, len(sl), cc, len(sl)), '']
    sg = R['slope_gzcompat']; dg = np.array([r['lite_progress'] - r['gz_progress'] for r in sg])
    ocg = sum((r['lite_outcome'] == 'success') == (r['gz_outcome'] == 'success') for r in sg); ccg = sum(climbs(r, 'lite') == climbs(r, 'gz') for r in sg)
    R['slope_gzcompat_summary'] = dict(mean_diff=float(dg.mean()), mae=float(np.abs(dg).mean()), success_agree=ocg, climb03_agree=ccg)
    L += ['Gazebo-compat mode (`load_filter_tau=0.3`, the gz motor model\'s 0.3 s load-sensing filter): progress lite - gz mean %+.3f m, '
          'mean |diff| %.3f m, success agrees %d / %d, ">= 0.3 m" agrees %d / %d.' % (dg.mean(), np.abs(dg).mean(), ocg, len(sg), ccg, len(sg)), '',
          '| driver | motor | deg | progress gz | lite physical | lite gz-compat | outcome gz / physical / compat |', '|---|---|---|---|---|---|---|']
    for r, q in zip(sl, sg):
        L.append('| %s | %s | %d | %s | %.3f | %.3f | %s / %s / %s |' % (r['driver'], r['variant'], r['deg'], r['gz_progress'], r['lite_progress'],
                 q['lite_progress'], r['gz_outcome'], r['lite_outcome'], q['lite_outcome']))
    L += ['']
    # V2
    L += ['## V2 motor diag (330 rpm, eta 0.6, VNH5019, 5 deg board, 0.3 m/s)', '',
          '| t (s) | x gz / lite | pitch gz / lite | wheel w gz / lite | load torque gz / lite (N m) | motor I gz / lite (A) |', '|---|---|---|---|---|---|']
    for r in R['motor_diag']:
        L.append('| %.1f | %.3f / %.3f | %.1f / %.1f | %.2f / %.2f | %.4f / %.4f | %.3f / %.3f |' % (
            r['t'], r['gz_x'], r['lite_x'], r['gz_pitch'], r['lite_pitch'], r['gz_w'], r['lite_w'], r['gz_tauL'], r['lite_tauL'], r['gz_I'], r['lite_I']))
    L += ['', 'gz `tauL` is the motor model\'s filtered (0.3 s) load estimate; lite physical reports the true wheel load. Gazebo-compat lite, sensed load:', '',
          '| t (s) | gz tauL | lite compat sensed | lite compat x | gz x |', '|---|---|---|---|---|']
    for r in R['motor_diag_gzcompat']:
        if 3.0 <= r['t'] <= 6.0:
            L.append('| %.1f | %.4f | %.4f | %.3f | %.3f |' % (r['t'], r['gz_tauL'], r['lite_tauL_sensed'], r['lite_x'], r['gz_x']))
    # V3
    L += ['', '## V3 A6 grip (ideal 1.5 N m servo, no motor model, forces at ground level)', '', '### Drawbar pull: slip (v m/s) gz | lite', '',
          '| DP/W | ' + ' | '.join(SURF) + ' |', '|---' * (len(SURF) + 1) + '|']
    dbl = {(r['surface'], r['dpw']): r for r in R['grip']['drawbar']}
    for k in np.round(np.arange(0, 1.11, 0.1), 2):
        cells = []
        for sf in SURF:
            g = a6['drawbar'].get((sf, float(k))); l = dbl[(sf, float(k))]
            gs = '-' if g is None else ('pushed back' if g[1] is None else 's %.3f (v %.3f)' % (g[1], g[0]))
            ls = 'pushed back' + (' (pitches over)' if l['tipped'] else '') if (l['v'] < 0 or l['tipped']) else 's %.3f (v %.3f)' % (l['slip'], l['v'])
            cells.append('%s \\| %s' % (gs, ls))
        L.append('| %.1f | %s |' % (k, ' | '.join(cells)))
    L += ['', '### Climb (drive up 0.3 m/s): slip (v) gz | lite', '', '| deg | ' + ' | '.join(SURF) + ' |', '|---' * (len(SURF) + 1) + '|']
    cl = {(r['surface'], r['deg']): r for r in R['grip']['climb']}
    clr = {(r['surface'], r['deg']): r for r in R['grip']['climb_real']}
    for a in range(5, 50, 5):
        cells = []
        for sf in SURF:
            g = a6['climb'].get((sf, a)); l = cl[(sf, a)]
            gs = '-' if g is None else ('fail (slides back)' if (g[1] is None or g[0] < 0) else 's %.3f (v %.3f)' % (g[1], g[0]))
            ls = 'fail (slides back)' if l['v'] < 0 else 's %.3f (v %.3f)' % (l['slip'], l['v'])
            lr = clr[(sf, a)]; ls += ' [real slope: %s]' % ('tips' if lr['tipped'] else ('fail' if lr['v'] < 0 else 'ok'))
            cells.append('%s \\| %s' % (gs, ls))
        L.append('| %d | %s |' % (a, ' | '.join(cells)))
    L += ['', '### Hold (wheels commanded 0, 5 deg steps): gz | lite (emulated like A6) | lite on a real incline', '',
          '| surface | gz hold up to / first slide | lite: first slide (> 5 mm/s) | real incline: first slide / tip |', '|---|---|---|---|']
    hd = R['grip']['hold']; hr = R['grip']['hold_real']
    for sf in SURF:
        slide = [r['deg'] for r in hd if r['surface'] == sf and abs(r['v']) > 0.005]
        sr = [r['deg'] for r in hr if r['surface'] == sf and abs(r['v']) > 0.005 and not r['tipped']]
        tr = [r['deg'] for r in hr if r['surface'] == sf and r['tipped']]
        L.append('| %s | %s / %s | %s deg | slide %s / tip %s |' % (sf, a6['hold'].get(sf, ('?', '?'))[0], a6['hold'].get(sf, ('?', '?'))[1],
                 slide[0] if slide else '> 45', sr[0] if sr else '-', tr[0] if tr else '-'))
    L += ['', '### Lateral drift angle (deg), crab 0.3 m/s, side force Fy/W: gz | lite', '', '| steer | Fy/W | ' + ' | '.join(SURF) + ' |', '|---|---' + '|---' * len(SURF) + '|']
    lt = {(r['surface'], r['steer'], r['fyw']): r for r in R['grip']['lateral']}
    for d_, k in [(0, 0.1), (0, 0.2), (0, 0.3), (0, 0.4), (30, 0.2), (60, 0.2), (90, 0.2)]:
        L.append('| %d | %.1f | %s |' % (d_, k, ' | '.join('%s \\| %+.1f' % (a6['lateral'].get((sf, d_, k), '-'), lt[(sf, d_, k)]['drift_deg']) for sf in SURF)))
    # V4
    L += ['', '## V4 A7 static tip angles (deg)', '', '| config | case | gz sim | A7 spring model | textbook | lite | lite - gz |', '|---|---|---|---|---|---|---|']
    for r in R['tip']:
        L.append('| %s | %s | %.1f | %.1f | %.1f | %.1f | %+.1f |' % (r['config'], r['case'], r['gz'], r['a7_model'], r['textbook'], r['lite'], r['lite'] - r['gz']))
    dt_ = np.array([r['lite'] - r['gz'] for r in R['tip']])
    L += ['', 'lite - gz: mean %+.2f deg, max |diff| %.2f deg over %d cases (A7 gate: 2 deg).' % (dt_.mean(), np.abs(dt_).max(), len(dt_))]
    # V5
    L += ['', '## V5 phase-1 steady moves (default grip, motor model on in lite; gz phase 1 had no motor model)', '',
          '| move | cmd | gz steady (vx, vy, wz) | lite steady | gz steer (rad) | lite steer |', '|---|---|---|---|---|---|']
    for r in R['phase1']:
        L.append('| %s | %s | %s | %s | %s | %s |' % (r['move'], r['cmd'], r['gz'], r['lite'], r['gz_steer'], r['lite_steer']))
    open(os.path.join(OUT, 'validation.md'), 'w').write('\n'.join(L) + '\n')
    print('\n'.join(L))


if __name__ == '__main__':
    main()
