#!/usr/bin/env python3
"""Quick bench identification of the wheel plant (K, tau) from a step-duty test + PI gains for the firmware.

Test (robot ON THE FLOOR, wheels straight, ~3 m of free floor; the vehicle inertia is part of the plant):
  firmware text mode:  "l 1"  (1 kHz CSV log),  "D 0.30" for 4 s,  "D 0.37" for 4 s,  "D 0.30" for 4 s,  "D 0",
  "D" (end ID mode), "l 0". Pick the two duties so the robot moves at ~0.15 and ~0.25 m/s (both levels moving:
  the friction offset cancels in the difference). Log columns: time, duty, vbatt, wheel_speed [, current].
  A wheel-in-the-air test gives the same K but a much shorter tau (no vehicle share, J = rotor + wheel only):
  scale it with tau_ground = tau_air * (J_air + m r^2 / 4) / J_air only if J_air is known (fit_motor.py, torque steps).
Fit: each segment between duty changes -> w(t) = w_ss + (w_0 - w_ss) exp(-t / tau)  (fit_first_order of
  ../a5/fit_motor.py); K = delta w_ss / (delta duty * (V_batt - V_drop)) [rad/s per V]; tau = median of the
  up-steps (motoring branch; down-steps usually stay motoring too because rolling friction decelerates the robot).
Gains: pole placement like tune.py, Kp = (2 wn tau - 1) / K, Ki = wn^2 tau / K, with wn from tune.py's choice for
  --variant / --driver / --rate (or --wn), then margins on the identified plant with K, tau x {0.7, 1.3} and the
  braking branch (tau x eta^2). Prints the lines to paste into teensy/wheel_pi/gains.h.
With a current column (VNH5019 CS) it also writes <csv>_fitmotor.csv (time, voltage, current, wheel_speed) for
  ../a5/fit_motor.py, which then gives R, Ko, I0 (and eta, J with the torque steps of a5/BENCH_PROCEDURE.md).
Usage
  python3 bench_identify.py log.csv --variant jgb37_520_12v_330rpm --driver vnh5019 --rate 1000
  python3 bench_identify.py --selftest
"""
import argparse
import csv
import json
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.expanduser('~/swerve_metrics/masqiller_tests/a5'))
from fit_motor import fit_first_order   # noqa: E402
import wheelsim as ws                   # noqa: E402
import tune as T                        # noqa: E402


def load(path):
    with open(path) as f:
        rows = list(csv.DictReader(f))
    cols = {k.strip().lower(): k for k in rows[0]}
    g = lambda n: np.array([float(r[cols[n]]) for r in rows]) if n in cols else None
    d = dict(t=g('time'), duty=g('duty'), vb=g('vbatt'), w=g('wheel_speed'), i=g('current'))
    for k in ('t', 'duty', 'vb', 'w'):
        if d[k] is None: sys.exit(f'missing column {k}')
    return d


def identify(d, v_drop=0.0, settle_frac=1.0):
    t, du, vb, w = d['t'], d['duty'], d['vb'], d['w']
    edges = list(np.nonzero(np.abs(np.diff(du)) > 0.01)[0] + 1)
    segs = []
    for k, e in enumerate(edges):
        stop = edges[k + 1] if k + 1 < len(edges) else len(t)
        if stop - e < 50: continue
        r = fit_first_order(t[e:stop], w[e:stop])
        segs.append(dict(i0=e, i1=stop, duty=float(du[e]), duty_prev=float(du[e - 1]), vb=float(np.mean(vb[e:stop])), **r))
    Ks, up, dn = [], [], []
    for k, s in enumerate(segs):
        if abs(s['duty']) < 1e-3 or abs(s['duty_prev']) < 1e-3: continue      # from / to standstill: friction
        dd = s['duty'] - s['duty_prev']
        # fitted steady speeds of this and the previous segment (the previous one need not have settled)
        prev = segs[k - 1] if k > 0 and segs[k - 1]['i1'] == s['i0'] else None
        w_prev = prev['w_ss'] if prev else s['w_start']
        Ks.append((s['w_ss'] - w_prev) / (dd * (s['vb'] - v_drop)))
        (up if dd * s['duty'] > 0 else dn).append(s['tau'])
    if not Ks: sys.exit('need at least two consecutive non-zero duty levels')
    return dict(K=float(np.median(Ks)), tau=float(np.median(up)) if up else float(np.median(dn)),
                tau_down=float(np.median(dn)) if dn else None, segments=segs, K_all=Ks)


def gains_for(K, tau, wn, f_loop, te=0.002, delay=0.004, eta=0.6):
    Kp, Ki = T.pi_gains(K, tau, wn)
    worst = dict(pm=999, gm=999)
    for kk in (0.7, 1.0, 1.3):
        for tt in (0.7, 1.0, 1.3):
            for br, tb in (('motor', tau * tt), ('brake', tau * tt * eta * eta)):
                m = T.margins(Kp, Ki, 1 / f_loop, K * kk, tb, te, delay)
                worst['pm'] = min(worst['pm'], m['pm']); worst['gm'] = min(worst['gm'], m['gm'])
    return Kp, Ki, worst


def report(idn, a):
    print(f'identified: K = {idn["K"]:.4f} rad/s per V   (Ko ~ 1/K = {1 / idn["K"]:.4f} V s/rad)   '
          f'tau = {idn["tau"]:.4f} s   tau_down = {idn["tau_down"]}')
    for s in idn['segments']:
        print(f'  segment duty {s["duty_prev"]:+.3f} -> {s["duty"]:+.3f}: w {s["w_start"]:.3f} -> {s["w_ss"]:.3f} rad/s, '
              f'tau {s["tau"]:.3f} s, fit rms {s["rms"]:.3f}')
    wn = a.wn
    key = f'{a.driver}|{a.variant}|{int(a.rate)}'
    if wn is None:
        try:
            ch = json.load(open(f'{HERE}/results/summary.json'))['chosen'][key]
            wn = ch['wn']; print(f'wn from tune.py ({key}): {wn:.2f} rad/s')
        except Exception:
            wn = 8.0; print('no tune.py result for this key: wn = 8 rad/s')
    p = ws.motor_params(a.variant, a.driver)
    dl = ws.SpeedEstimator('MT_fast', 1 / a.rate, p['cpr']).delay(0.05 / 0.04)
    Kp, Ki, worst = gains_for(idn['K'], idn['tau'], wn, a.rate, p['te'], dl, p['eta'])
    print(f'PI: Kp = {Kp:.4f} V/(rad/s), Ki = {Ki:.4f} V/rad  (wn {wn:.2f}, zeta 1); worst margins over K, tau x 0.7..1.3 '
          f'and braking branch at 0.05 m/s: PM {worst["pm"]:.0f} deg, GM {worst["gm"]:.1f} dB')
    if worst['pm'] < 45 or worst['gm'] < 6:
        print('  margins below 45 deg / 6 dB: lower --wn until they pass')
    print('\n// gains.h (bench identified)')
    print(f'static const PiGains GAINS = {{ {Kp:.5f}f, {Ki:.5f}f, 1.0f, 1.0f, {max(Kp / Ki, 1 / a.rate):.5f}f }};  '
          f'// Kp, Ki, b, brake_scale, Tt')
    print(f'// motor model for the feed-forward: Ko ~ {1 / idn["K"]:.4f} (set MOTOR.Ko); J R / (Ko^2 eta) = tau -> '
          f'R / eta = {idn["tau"] * idn["K"] ** -2 / p["J"]:.3f} ohm with J = {p["J"]:.5f}')


def selftest():
    """Synthetic on-ground step-duty log from wheelsim (330 rpm, eta 0.6, VNH5019) with plant errors."""
    import tempfile
    p = ws.motor_params('jgb37_520_12v_330rpm_eta06', 'vnh5019', scale=dict(R=1.15, Kt=0.92, eta=0.9))
    K_true, tau_true = ws.linear_plant(p)
    pl = ws.Plant(p, tau_roll=0.03); enc = ws.Encoder(p['cpr']); es = ws.SpeedEstimator('MT_fast', 1e-3, p['cpr'])
    rows = []; t = 0.0; dt = 2.5e-4; cnt = 0
    prog = [(1.0, 0.0), (4.0, 0.35), (4.0, 0.45), (4.0, 0.35), (1.0, 0.0)]   # ~0.15 / 0.25 m/s on this plant
    tk = 0.0
    for dur, d in prog:
        for k in range(int(dur / 1e-3)):
            w = es.update(tk, cnt, enc.edges)
            rows.append((tk, d, pl.vb, w, pl.i))
            for j in range(4):
                th0, th1 = pl.step(dt, d, 11.7, 0.0); cnt = enc.update(t, th0, t + dt, th1); t += dt
            tk += 1e-3
    path = os.path.join(tempfile.mkdtemp(), 'synth.csv')
    with open(path, 'w') as f:
        f.write('time,duty,vbatt,wheel_speed,current\n')
        for r in rows: f.write(','.join(f'{x:.6f}' for x in r) + '\n')
    idn = identify(load(path), p['Vd0'])
    eK = idn['K'] / K_true - 1; et = idn['tau'] / tau_true - 1
    print(f'selftest: K {idn["K"]:.4f} vs true {K_true:.4f} ({100 * eK:+.1f} %), tau {idn["tau"]:.4f} vs {tau_true:.4f} ({100 * et:+.1f} %)')
    ok = abs(eK) < 0.05 and abs(et) < 0.10
    print('SELFTEST', 'PASS' if ok else 'FAIL')
    return ok


if __name__ == '__main__':
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('csv', nargs='?'); ap.add_argument('--variant', default='jgb37_520_12v_330rpm')
    ap.add_argument('--driver', default='vnh5019'); ap.add_argument('--rate', type=float, default=1000.0)
    ap.add_argument('--wn', type=float, default=None); ap.add_argument('--selftest', action='store_true')
    a = ap.parse_args()
    if a.selftest or not a.csv:
        sys.exit(0 if selftest() else 1)
    d = load(a.csv)
    vd = ws.DRIVERS[a.driver]['v_d0']
    idn = identify(d, vd)
    report(idn, a)
    if d['i'] is not None:
        out = os.path.splitext(a.csv)[0] + '_fitmotor.csv'
        with open(out, 'w') as f:
            f.write('time,voltage,current,wheel_speed\n')
            for k in range(len(d['t'])):
                f.write(f'{d["t"][k]:.6f},{d["duty"][k] * (d["vb"][k] - vd):.4f},{d["i"][k]:.5f},{d["w"][k]:.5f}\n')
        print(f'\nwrote {out}: python3 ../a5/fit_motor.py {out} --ratio {ws.motor_params(a.variant)["N"]}')
