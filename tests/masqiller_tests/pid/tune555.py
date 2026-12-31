#!/usr/bin/env python3
"""Tune only the 555 motor on the VNH5019 (same method as tune.py) and ADD it to results/summary.json,
leaving the 520 entries as they are. Offline, datasheet constants, untested on hardware."""
import itertools
import json
from multiprocessing import Pool

import tune as T
import wheelsim as ws

V, DR = 'gm37_555pm_12v_250rpm_enc', 'vnh5019'


def design(variant, driver, f_loop, ident, est=T.EST, sched=False, zeta=1.0, speeds=T.SPEEDS):
    """tune.design, but a failure while Kp is still clipped to 0 does not end the search: with the 555 the
    integral-only region dips just under 45 deg at wn 4.2, although wn 4.6 .. 12+ pass again (tune.design stops at
    3.8 and returns Kp = 0)."""
    import math
    import numpy as np
    pn = ws.motor_params(variant, driver)
    K, tau = ident['K'], ident['tau_up']
    bscale = pn['eta'] ** 2 if sched else 1.0
    best = None
    for wn in np.exp(np.linspace(math.log(1.0), math.log(200.0), 60)):
        Kp, Ki = T.pi_gains(K, tau, wn, zeta)
        wm = T.worst_margins(variant, driver, f_loop, Kp, Ki, est, bscale, speeds)
        if wm['pm'] >= T.PM_MIN and wm['gm'] >= T.GM_MIN:
            best = dict(wn=float(wn), Kp=Kp, Ki=Ki, brake_scale=bscale, worst=wm)
        elif Kp > 0:
            break
    p = pn
    Kn, tn = ws.linear_plant(p)
    best['nominal'] = T.margins(best['Kp'], best['Ki'], 1 / f_loop, Kn, tn, p['te'],
                                ws.SpeedEstimator(est, 1 / f_loop, p['cpr']).delay(3.75))
    return best


T.design = design   # this process and its forked pool only; tune.py and the 520 gains are unchanged

if __name__ == '__main__':
    path = f'{T.HERE}/results/summary.json'
    S = json.load(open(path))
    idn = T.identify(ws.motor_params(V, DR))
    with Pool(4) as pool:
        des = dict(pool.map(T.job_design, [(DR, V, f, idn) for f in T.RATES]))
        ch = {k: dict(lo=d['sched'], hi=d['hi'], b=1.0, choice='sched+speed') for k, d in des.items()}
        ev = dict(pool.map(T.job_eval, [(*k, c) for k, c in ch.items()]))
        corners = [dict(R=1.0, Kt=1.0, eta=1.0)] + [dict(R=r, Kt=k, eta=e) for r, k, e in itertools.product((0.7, 1.3), repeat=3)]
        mc = dict(pool.map(T.job_mc, [(*k, c, sc, o) for k, c in ch.items() for sc in corners for o in (12.6, 11.1, 9.9)]))
    S['ident'][f'{DR}|{V}'] = {k: v for k, v in idn.items() if k not in ('t', 'w')}
    for k in ch:
        key = f'{DR}|{V}|{int(k[2])}'
        S['design'][key] = des[k]; S['chosen'][key] = ch[k]; S['eval'][key] = ev[k]
    json.dump(S, open(path, 'w'), indent=1)
    out = {}
    for k in ch:
        rows = [v for kk, v in mc.items() if kk[:3] == k]
        f = lambda cond, g: max((g(r) for r in rows if cond is None or r['feas'][cond]), default=None)
        out[int(k[2])] = dict(overshoot=f('ramp', lambda r: r['ramp']['overshoot']), up_dip=f('up', lambda r: r['up']['dip']),
                              up_rec=f('up', lambda r: r['up']['recovery']), dn_dip=f(None, lambda r: r['dn']['dip']),
                              low_p2p=f('low', lambda r: r['low']['p2p']), n=len(rows),
                              feas=[sum(r['feas'][c] for r in rows) for c in ('ramp', 'up', 'low')])
    # peak motor current in nominal simulated runs (no current limit modelled below the driver's 12 A)
    p = ws.motor_params(V, DR); kw = T.ctrl_kw(ch[(DR, V, 1000.0)]); import numpy as np
    pk = {}
    pk['ramp'] = float(np.max(np.abs(T.sc_ramp(p, kw, 1000.0)[1]['i'])))
    pk['kerb_0.3Nm'] = float(np.max(np.abs(T.sc_kerb(p, kw, 1000.0)[1]['i'])))
    L = ws.run(p, kw, f_loop=1000.0, est=T.EST, duration=1.5, ref=lambda t: 7.5, load=lambda t, w: 5.0 if abs(w) > 1e-6 else 0.0, tau_roll=T.ROLL)
    pk['reverse_15rad_s'] = float(np.max(np.abs(ws.run(p, kw, f_loop=1000.0, est=T.EST, duration=2.0, w0=7.5,
                             ref=lambda t: 7.5 if t < 0.5 else -7.5, tau_roll=T.ROLL, use_slew=False)['i'])))
    pk['stall_full_duty'] = 11.7 / p['R']
    print('mc', json.dumps(out, indent=1)); print('peaks', json.dumps(pk))
    for k in ch:
        for n in ('lo', 'hi'):
            d = ch[k][n]; print(int(k[2]), n, 'wn %.1f Kp %.4f Ki %.3f PM %.1f GM %.1f' % (d['wn'], d['Kp'], d['Ki'], d['worst']['pm'], d['worst']['gm']))
        e = ev[k]; print('  eval', json.dumps({n: e[n] for n in ('ramp', 'slope_up_015', 'kerb', 'low')}))
