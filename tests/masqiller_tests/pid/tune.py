#!/usr/bin/env python3
"""Tune the masqiller wheel-speed PI (+ back-EMF / friction / acceleration feed-forward, anti-windup) offline.

Method, per (driver, motor variant, loop rate):
 1. identify the first-order plant K [rad/s per V], tau [s] from a simulated on-ground step-duty test on the
    nonlinear plant (same test and fit as bench_identify.py; fit_first_order from a5/fit_motor.py);
 2. pole placement for the PI on that plant, closed-loop poles s^2 + 2 zeta wn s + wn^2 (zeta = 1):
        Kp = (2 zeta wn tau - 1) / K,   Ki = wn^2 tau / K        (u in volts at the motor; duty = u / V_avail)
 3. wn = the largest value whose WORST-CASE margins (linearised sampled loop: PI(z), ZOH, motor + electrical lag,
    speed-estimator delay) stay >= 45 deg / 6 dB over R, Kt, eta x {0.7, 1, 1.3}, both gearbox branches
    (motoring, back-driven/braking: tau_brake = eta^2 tau), and wheel speeds 0.05 / 0.15 / 0.3 m/s;
 4. check in the time-domain simulator (wheelsim.py): step, Nav2 ramp, 5 deg slope up/down, kerb, 0.05 m/s,
    battery sag, plus the +-30 % / battery-range Monte Carlo.
Outputs: results/summary.json, results/tables.md, plots/*.png, teensy/wheel_pi/gains.h.
Run: python3 tune.py [--quick] [--reuse]
"""
import argparse
import cmath
import itertools
import json
import math
import os
import sys
from multiprocessing import Pool

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.expanduser('~/swerve_metrics/masqiller_tests/a5'))
import wheelsim as ws                       # noqa: E402
from fit_motor import fit_first_order       # noqa: E402

VARIANTS = ['jgb37_520_12v_330rpm', 'jgb37_520_12v_330rpm_eta06', 'jgb37_520_12v_107rpm', 'jgb37_520_12v_107rpm_enc', 'gm37_555pm_12v_250rpm_enc']
SHORT = {'jgb37_520_12v_330rpm': '330', 'jgb37_520_12v_330rpm_eta06': '330_eta06',
         'jgb37_520_12v_107rpm': '107', 'jgb37_520_12v_107rpm_enc': '107_enc', 'gm37_555pm_12v_250rpm_enc': '555_250'}
DRIVERS = ['vnh5019', 'l298n']
RATES = [100.0, 200.0, 500.0, 1000.0]
EST = 'MT_fast'               # primary speed estimator (hardware counter polled at 10 kHz)
R_WHEEL = 0.04
W_MAX = 0.3 / R_WHEEL         # 7.5 rad/s
ACC = 0.6 / R_WHEEL           # 15 rad/s^2 (Nav2 ramp)
SLOPE = 0.128                 # N m per wheel, 5 deg
ROLL = 0.03                   # N m per wheel, flat rolling resistance (plant)
OCV_NOM = 11.7                # pack open-circuit voltage used for the nominal runs (~50 % SoC, 3.9 V/cell)
PM_MIN, GM_MIN = 45.0, 6.0
SPEEDS = [0.05 / R_WHEEL, 0.15 / R_WHEEL, W_MAX]          # low-speed gain set: margins at all speeds
SPEEDS_HI = [0.10 / R_WHEEL, 0.15 / R_WHEEL, W_MAX]       # high-speed set: used from |ref| >= 0.10 m/s
W_BLEND = (0.075 / R_WHEEL, 0.10 / R_WHEEL)               # linear blend of the two sets
COL = ['#257de0', '#f47230', '#00b894', '#f2a600', '#ee7fac', '#008a17', '#6a4ce2', '#ec4647']
INK, INK2 = '#191919', '#666666'


# ------------------------------------------------------------------------------------------------ identification
def identify(p, d1=None, d2=None, T=4.0):
    """On-ground step-duty test (all 4 wheels same duty): d1 -> d2 -> d1, 1 kHz log of the encoder speed.
    Returns K (rad/s per V at the motor), tau_up (motoring) and tau_down (decelerating, mostly back-driven)."""
    vav = OCV_NOM - p['Vd0']
    # duties that give ~0.15 and ~0.25 m/s (both moving: the Coulomb friction offset cancels in the difference)
    i_r = p['I0'] + ROLL / (p['Ko'] * p['eta'])
    if d1 is None: d1 = min(0.9, (p['Ko'] * 3.75 + p['R'] * i_r) / vav)
    if d2 is None: d2 = min(0.95, (p['Ko'] * 6.25 + p['R'] * i_r) / vav)
    # open-loop test directly on the plant + encoder + estimator (what the firmware logs in ID mode)
    pl = ws.Plant(p, tau_roll=ROLL); enc = ws.Encoder(p['cpr']); es = ws.SpeedEstimator('MT_fast', 1e-3, p['cpr'])
    t = 0.0; dt = 2.5e-4; ts, wm, du = [], [], []
    cnt = enc.count_at(0.0)
    for k in range(int(3 * T / 1e-3)):
        tk = k * 1e-3
        d = d1 if tk < T else (d2 if tk < 2 * T else d1)
        w_e = es.update(tk, cnt, enc.edges)
        ts.append(tk); wm.append(w_e); du.append(d)
        for j in range(4):
            th0, th1 = pl.step(dt, d, OCV_NOM, 0.0); cnt = enc.update(t, th0, t + dt, th1); t += dt
    ts, wm = np.array(ts), np.array(wm)
    up = (ts >= T) & (ts < 2 * T); dn = ts >= 2 * T
    fu = fit_first_order(ts[up], wm[up]); fd = fit_first_order(ts[dn], wm[dn])
    vb = OCV_NOM - p['r_pack'] * (p['i_elec'] + 4 * 0.3)      # ~ pack voltage under this load
    K = (fu['w_ss'] - fd['w_ss']) / ((d2 - d1) * (vb - p['Vd0']))
    return dict(K=K, tau_up=fu['tau'], tau_down=fd['tau'], d1=d1, d2=d2, w1=fd['w_ss'], w2=fu['w_ss'],
                t=ts.tolist()[::10], w=wm.tolist()[::10])


# ------------------------------------------------------------------------------------------------ linear analysis
def pi_gains(K, tau, wn, zeta=1.0):
    Kp = max((2 * zeta * wn * tau - 1) / K, 0.0)
    Ki = wn * wn * tau / K
    return Kp, Ki


def loop_tf(w, Kp, Ki, T, K, tau, te, delay, g=1.0):
    z = cmath.exp(1j * w * T)
    C = g * (Kp + Ki * T * z / (z - 1))
    zoh = (1 - cmath.exp(-1j * w * T)) / (1j * w * T)
    P = K / ((1j * w * tau + 1) * (1j * w * te + 1))
    return C * zoh * P * cmath.exp(-1j * w * delay)


def margins(Kp, Ki, T, K, tau, te, delay, g=1.0):
    ws_ = np.logspace(-1, math.log10(0.98 * math.pi / T), 1500)
    L = np.array([loop_tf(w, Kp, Ki, T, K, tau, te, delay, g) for w in ws_])
    mag = np.abs(L); ph = np.unwrap(np.angle(L)) * 180 / math.pi
    pm, wc, gm, w180 = 180.0, None, float('inf'), None
    idx = np.nonzero((mag[:-1] >= 1) & (mag[1:] < 1))[0]
    if len(idx):
        k = idx[0]; wc = ws_[k]; pm = 180 + ph[k]
        if len(idx) > 1:  # several crossings: take the worst
            pm = min(180 + ph[j] for j in idx)
    elif mag[0] < 1:
        pm = 180.0
    j = np.nonzero((ph[:-1] > -180) & (ph[1:] <= -180))[0]
    if len(j):
        w180 = ws_[j[0]]; gm = -20 * math.log10(mag[j[0]])
    Ms = float(np.max(np.abs(1 / (1 + L))))
    return dict(pm=float(pm), gm=float(gm), wc=wc, w180=w180, Ms=Ms)


def uncertainty_set():
    for r, k, e in itertools.product((0.7, 1.0, 1.3), repeat=3):
        yield dict(R=r, Kt=k, eta=e)


def worst_margins(variant, driver, f_loop, Kp, Ki, est=EST, brake_scale=1.0, speeds=SPEEDS):
    T = 1.0 / f_loop
    worst = dict(pm=999, gm=999, Ms=0)
    cases = []
    for sc in uncertainty_set():
        p = ws.motor_params(variant, driver, scale=sc)
        es_ = ws.SpeedEstimator(est, T, p['cpr'])
        for br in ('motor', 'brake'):
            K, tau = ws.linear_plant(p, branch=br)
            g = brake_scale if br == 'brake' else 1.0
            for v in speeds:
                m = margins(Kp, Ki, T, K, tau, p['te'], es_.delay(v), g)
                cases.append((sc, br, v, m))
                if m['pm'] < worst['pm']: worst.update(pm=m['pm'], pm_case=(sc, br, v))
                if m['gm'] < worst['gm']: worst.update(gm=m['gm'], gm_case=(sc, br, v))
                worst['Ms'] = max(worst['Ms'], m['Ms'])
    return worst


def design(variant, driver, f_loop, ident, est=EST, sched=False, zeta=1.0, speeds=SPEEDS):
    """Largest wn (ZETA) whose worst-case margins pass at `speeds`. sched: gain-schedule the braking branch (x eta^2)."""
    pn = ws.motor_params(variant, driver)
    K, tau = ident['K'], ident['tau_up']
    bscale = pn['eta'] ** 2 if sched else 1.0
    best = None
    for wn in np.exp(np.linspace(math.log(1.0), math.log(200.0), 60)):
        Kp, Ki = pi_gains(K, tau, wn, zeta)
        wm = worst_margins(variant, driver, f_loop, Kp, Ki, est, bscale, speeds)
        if wm['pm'] >= PM_MIN and wm['gm'] >= GM_MIN:
            best = dict(wn=float(wn), Kp=Kp, Ki=Ki, brake_scale=bscale, worst=wm)
        else:
            break
    if best is None:
        wn = 1.0; Kp, Ki = pi_gains(K, tau, wn, zeta)
        best = dict(wn=wn, Kp=Kp, Ki=Ki, brake_scale=bscale, worst=worst_margins(variant, driver, f_loop, Kp, Ki, est, bscale, speeds))
    # nominal margins (motoring, 0.15 m/s)
    p = ws.motor_params(variant, driver); Kn, tn = ws.linear_plant(p)
    best['nominal'] = margins(best['Kp'], best['Ki'], 1 / f_loop, Kn, tn, p['te'],
                              ws.SpeedEstimator(est, 1 / f_loop, p['cpr']).delay(3.75))
    return best


# ------------------------------------------------------------------------------------------------ scenarios
def smooth(x, n):
    """Centred moving average over n samples (edges padded with the end values, no zero-padding dips)."""
    x = np.asarray(x, dtype=float)
    if n <= 1: return x
    k = np.ones(n) / n
    xp = np.pad(x, (n // 2, n - 1 - n // 2), mode='edge')
    return np.convolve(xp, k, mode='valid')


def ctrl_kw(d, **over):
    """d: a design dict (single set) or a chosen dict with 'lo' and 'hi' sets (speed-scheduled)."""
    if 'hi' in d and 'lo' in d:
        kw = dict(Kp=d['hi']['Kp'], Ki=d['hi']['Ki'], Kp_lo=d['lo']['Kp'], Ki_lo=d['lo']['Ki'], w_blend=W_BLEND,
                  brake_scale=d['hi']['brake_scale'])
    else:
        kw = dict(Kp=d['Kp'], Ki=d['Ki'], brake_scale=d.get('brake_scale', 1.0))
    kw.update(b=d.get('b', 1.0), aw=d.get('aw', 'clamp'), tau_roll_ff=ROLL)
    kw.update(over)
    return kw


def trapezoid(t):
    """Nav2-ramped command: 0 -> 7.5 rad/s at 15 rad/s^2 from t=0.2, hold to 3.2 s, ramp down to 0."""
    if t < 0.2: return 0.0
    if t < 3.2: return min(W_MAX, ACC * (t - 0.2))
    return max(0.0, W_MAX - ACC * (t - 3.2))


def sc_ramp(p, kw, f, est=EST, ocv=OCV_NOM, pm=None):
    L = ws.run(p, kw, f_loop=f, est=est, duration=4.5, ref=trapezoid, ocv=lambda t: ocv, tau_roll=ROLL, ctrl_model=pm)
    t = np.array(L['t']); w = smooth(L['w'], max(1, int(0.01 * f))); r = np.array(L['ref'])
    hold = (t > 0.7) & (t < 3.2); last = (t > 2.2) & (t < 3.2)
    ov = (w[hold].max() - W_MAX) / W_MAX * 100
    ss = np.mean(np.array(L['w'])[last] - W_MAX) / W_MAX * 100
    lag = float(np.max(np.abs((r - np.array(L['w']))[(t > 0.25) & (t < 0.7)])))
    under = -min(0.0, float(w[t > 3.7].min())) / W_MAX * 100
    sat = float(np.mean(np.abs(np.array(L['duty'])[(t > 0.2) & (t < 3.2)]) >= 0.999) * 3.0)
    osc = float(np.std(np.array(L['duty'])[last]))
    return dict(overshoot=ov, ss_err=ss, ramp_lag=lag, undershoot_down=under, sat_s=sat, duty_std=osc), L


def sc_slope(p, kw, f, v, tau=SLOPE, est=EST, ramp_s=0.0, ocv=OCV_NOM, pm=None, dur=3.0):
    t0 = 1.0
    def load(t, w):
        if t < t0: return 0.0
        return tau * (min(1.0, (t - t0) / ramp_s) if ramp_s > 0 else 1.0)
    L = ws.run(p, kw, f_loop=f, est=est, duration=dur, ref=lambda t: v, w0=v, load=load, ocv=lambda t: ocv,
               tau_roll=ROLL, ctrl_model=pm)
    t = np.array(L['t']); w = smooth(L['w'], max(1, int(0.02 * f)))
    after = t >= t0
    dev = (w - v) / v * 100
    dip = float(np.max(np.abs(dev[after])))
    bad = np.nonzero(after & (np.abs(dev) > 2.0))[0]
    rec = float(t[bad[-1]] - t0) if len(bad) else 0.0
    rec_end = bool(len(bad) and bad[-1] >= len(t) - 2)
    sat = float(np.mean(np.abs(np.array(L['duty'])[after]) >= 0.999))
    return dict(dip=dip, recovery=(float('inf') if rec_end else rec), sat_frac=sat,
                final_err=float(np.mean(dev[t > dur - 0.3]))), L


def sc_kerb(p, kw, f, v=3.75, est=EST, pm=None):
    def load(t, w):
        if 1.0 <= t < 1.15: return 0.30
        if 1.15 <= t < 1.55: return 0.10
        return 0.0
    L = ws.run(p, kw, f_loop=f, est=est, duration=3.0, ref=lambda t: v, w0=v, load=load, ocv=lambda t: OCV_NOM,
               tau_roll=ROLL, ctrl_model=pm)
    t = np.array(L['t']); w = smooth(L['w'], max(1, int(0.02 * f)))
    a = t > 1.55
    return dict(min=float(w[t > 1.0].min()), over_after=float((w[a].max() - v) / v * 100),
                i_peak=float(np.max(np.abs(L['i'])))), L


def sc_low(p, kw, f, est=EST, v=0.05 / R_WHEEL, pm=None):
    L = ws.run(p, kw, f_loop=f, est=est, duration=6.0, ref=lambda t: v if t > 0.2 else 0.0, ocv=lambda t: OCV_NOM,
               tau_roll=ROLL, ctrl_model=pm)
    t = np.array(L['t']); w = np.array(L['w']); m = t > 3.0
    ws_ = smooth(w, max(1, int(0.02 * f)))
    stuck = float(np.mean(w[m] == 0.0))
    return dict(mean=float(w[m].mean() / v * 100 - 100), std=float(w[m].std() / v * 100),
                p2p=float((ws_[m].max() - ws_[m].min()) / v * 100), stuck=stuck,
                duty_std=float(np.std(np.array(L['duty'])[m])),
                meas_rms=float(np.sqrt(np.mean((np.array(L['w_meas'])[m] - w[m]) ** 2)) / v * 100)), L


def sc_sag(p, kw, f, v=W_MAX * 0.8, est=EST):
    ocv = lambda t: 12.6 if t < 1.0 else max(11.1, 12.6 - 1.5 * (t - 1.0) / 2.0)
    L = ws.run(p, kw, f_loop=f, est=est, duration=4.0, ref=lambda t: v, w0=v, ocv=ocv, tau_roll=ROLL)
    t = np.array(L['t']); w = smooth(L['w'], max(1, int(0.02 * f)))
    return dict(max_err=float(np.max(np.abs(w[t > 0.5] - v)) / v * 100)), L


def sc_step(p, kw, f, v0=3.75, v1=4.5, est=EST):
    L = ws.run(p, kw, f_loop=f, est=est, duration=2.0, ref=lambda t: v1 if t >= 0.5 else v0, w0=v0,
               ocv=lambda t: OCV_NOM, use_slew=False, tau_roll=ROLL)
    t = np.array(L['t']); w = smooth(L['w'], max(1, int(0.01 * f)))
    a = t >= 0.5; d = v1 - v0
    ov = (w[a].max() - v1) / d * 100
    bad = np.nonzero(a & (np.abs(w - v1) > max(0.05 * d, 0.02 * v1)))[0]     # within 5 % of the step or 2 % of speed
    ts = float(t[bad[-1]] - 0.5) if len(bad) else 0.0
    return dict(overshoot=ov, settle5=ts), L


# ------------------------------------------------------------------------------------------------ jobs
def job_design(args):
    driver, variant, f, ident = args
    out = {}
    for sched in (False, True):
        out['sched' if sched else 'plain'] = design(variant, driver, f, ident, sched=sched)
    out['hi'] = design(variant, driver, f, ident, sched=True, speeds=SPEEDS_HI)
    return (driver, variant, f), out


def job_eval(args):
    driver, variant, f, d = args
    p = ws.motor_params(variant, driver); kw = ctrl_kw(d)
    r = {}
    r['ramp'], _ = sc_ramp(p, kw, f)
    r['b'] = d.get('b', 1.0)      # setpoint weight kept at 1 (the FF does the tracking; b < 1 bumps the brake schedule)
    r['lo_only_up_015'], _ = sc_slope(p, ctrl_kw(d['lo']), f, W_MAX / 2)   # what the speed schedule buys
    r['step'], _ = sc_step(p, kw, f)
    r['slope_up_03'], _ = sc_slope(p, kw, f, W_MAX)
    r['slope_up_015'], _ = sc_slope(p, kw, f, W_MAX / 2)
    r['slope_up_015_ramp'], _ = sc_slope(p, kw, f, W_MAX / 2, ramp_s=0.4 / 0.15, dur=5.0)
    r['slope_dn_015'], _ = sc_slope(p, kw, f, W_MAX / 2, tau=-SLOPE)
    r['slope_dn_005'], _ = sc_slope(p, kw, f, 0.05 / R_WHEEL, tau=-SLOPE)
    r['slope_dn_005_ramp'], _ = sc_slope(p, kw, f, 0.05 / R_WHEEL, tau=-SLOPE, ramp_s=0.4 / 0.05, dur=10.0)
    r['kerb'], _ = sc_kerb(p, kw, f)
    r['low'], _ = sc_low(p, kw, f)
    r['sag'], _ = sc_sag(p, kw, f)
    r['sag_novcomp'], _ = sc_sag(p, ctrl_kw(d, vcomp=False), f)
    return (driver, variant, f), r


def job_mc(args):
    """Robustness: plant x {0.7, 1.3}^3 corners (+ nominal) x OCV {12.6, 11.1, 9.9}; controller keeps nominal model."""
    driver, variant, f, d, sc, ocv = args
    pn = ws.motor_params(variant, driver); p = ws.motor_params(variant, driver, scale=sc)
    kw = ctrl_kw(d)
    a, La = sc_ramp(p, kw, f, ocv=ocv, pm=pn)
    b, Lb = sc_slope(p, kw, f, W_MAX / 2, ocv=ocv, pm=pn)
    c, Lc = sc_slope(p, kw, f, W_MAX / 2, tau=-SLOPE, ocv=ocv, pm=pn)
    l, Ll = sc_low(p, kw, f, pm=pn)
    # feasibility of this plant corner at this battery (steady capability at full duty, 10 % margin)
    vb = ocv - p['r_pack'] * (p['i_elec'] + 4 * 0.5)
    feas = dict(ramp=ws.capability(p, vb, 0.0, W_MAX)['tau_at_w'] >= 1.1 * (p['J'] * ACC + ROLL + p['Ko'] * p['eta'] * p['I0']),
                up=ws.capability(p, vb, ROLL + SLOPE)['w_max'] >= 1.1 * W_MAX / 2,
                low=ws.capability(p, vb, ROLL)['tau_stall'] >= 1.3 * (ROLL + p['Ko'] * p['eta'] * p['I0']))
    return (driver, variant, f, json.dumps(sc), ocv), dict(ramp=a, up=b, dn=c, low=l, feas=feas,
                                                        trace=dict(t=La['t'][::5], w=La['w'][::5]))


def main():
    ap = argparse.ArgumentParser(); ap.add_argument('--quick', action='store_true')
    ap.add_argument('--reuse', action='store_true', help='reuse the designs in results/summary.json')
    ap.add_argument('--procs', type=int, default=4)   # shared machine: keep the pool small
    a = ap.parse_args()
    os.makedirs(f'{HERE}/results', exist_ok=True); os.makedirs(f'{HERE}/plots', exist_ok=True)
    drivers = DRIVERS; variants = VARIANTS; rates = RATES
    if a.quick: variants = VARIANTS[1:2]; rates = [200.0, 1000.0]
    # 1. identification
    ident = {}
    for dr in drivers:
        for v in variants:
            p = ws.motor_params(v, dr)
            idn = identify(p)
            Ka, ta = ws.linear_plant(p); _, tb = ws.linear_plant(p, branch='brake')
            idn.update(K_model=Ka, tau_model=ta, tau_brake_model=tb)
            ident[(dr, v)] = idn
            print(f'ident {dr:8s} {SHORT[v]:10s} K={idn["K"]:.3f} (model {Ka:.3f}) tau_up={idn["tau_up"]:.3f} '
                  f'(model {ta:.3f}) tau_down={idn["tau_down"]:.3f} (brake model {tb:.3f})', flush=True)
    # 2. design (--reuse: take the designs of the previous run from results/summary.json)
    jobs = [(dr, v, f, ident[(dr, v)]) for dr in drivers for v in variants for f in rates]
    if a.reuse:
        old = json.load(open(f'{HERE}/results/summary.json'))['design']
        des = {(dr, v, f): old[f'{dr}|{v}|{int(f)}'] for dr, v, f, _ in jobs}
    else:
        with Pool(a.procs) as pool:
            des = dict(pool.map(job_design, jobs))
    # choose: the gain-scheduled design when it allows a >= 1.5x faster wn, else the plain one
    # chosen = braking-branch schedule (it raises wn 2.5-10x in every case) + two speed sets:
    #   lo = margins at 0.05 / 0.15 / 0.3 m/s, hi = margins at 0.10 / 0.15 / 0.3 m/s, blended over W_BLEND
    chosen = {}
    for k, dd in des.items():
        chosen[k] = dict(lo=dd['sched'], hi=dd['hi'], b=1.0, choice='sched+speed')
        print('design', k[0], SHORT[k[1]], int(k[2]), 'plain wn=%.1f  brake-sched wn=%.1f (lo set)  hi set wn=%.1f Kp=%.3f Ki=%.2f'
              % (dd['plain']['wn'], dd['sched']['wn'], dd['hi']['wn'], dd['hi']['Kp'], dd['hi']['Ki']), flush=True)
    # 3. evaluate
    with Pool(a.procs) as pool:
        ev = dict(pool.map(job_eval, [(k[0], k[1], k[2], chosen[k]) for k in chosen]))
    # 4. Monte Carlo robustness
    corners = [dict(R=1.0, Kt=1.0, eta=1.0)] + [dict(R=r, Kt=kt, eta=e) for r, kt, e in itertools.product((0.7, 1.3), repeat=3)]
    mjobs = [(k[0], k[1], k[2], chosen[k], sc, ocv) for k in chosen for sc in corners for ocv in (12.6, 11.1, 9.9)]
    with Pool(a.procs) as pool:
        mc = dict(pool.map(job_mc, mjobs))
    summ = {}
    mx = lambda xs: max(xs) if xs else None
    for k in chosen:
        rows = [vv for kk, vv in mc.items() if kk[:3] == k]
        rf = [r for r in rows if r['feas']['ramp']]; uf = [r for r in rows if r['feas']['up']]
        lf = [r for r in rows if r['feas']['low']]
        summ[k] = dict(
            n=len(rows), n_ramp_feasible=len(rf), n_up_feasible=len(uf), n_low_feasible=len(lf),
            ramp_overshoot_max=mx([r['ramp']['overshoot'] for r in rf]),
            ramp_ss_err_max=mx([abs(r['ramp']['ss_err']) for r in rf]),
            ramp_duty_std_max=mx([r['ramp']['duty_std'] for r in rf]),
            up_dip_max=mx([r['up']['dip'] for r in uf]),
            up_rec_max=mx([r['up']['recovery'] for r in uf]),
            dn_dip_max=max(r['dn']['dip'] for r in rows),
            dn_rec_max=max(r['dn']['recovery'] for r in rows),
            low_p2p_max=mx([r['low']['p2p'] for r in lf]),
            low_stuck_max=mx([r['low']['stuck'] for r in lf]),
            all_overshoot_max=max(r['ramp']['overshoot'] for r in rows))
    out = dict(ident={f'{k[0]}|{k[1]}': {kk: vv for kk, vv in v.items() if kk not in ('t', 'w')} for k, v in ident.items()},
               design={f'{k[0]}|{k[1]}|{int(k[2])}': {n: dict(d[n]) for n in ('plain', 'sched', 'hi')}
                       for k, d in des.items()},
               chosen={f'{k[0]}|{k[1]}|{int(k[2])}': v for k, v in chosen.items()},
               eval={f'{k[0]}|{k[1]}|{int(k[2])}': v for k, v in ev.items()},
               mc={f'{k[0]}|{k[1]}|{int(k[2])}': v for k, v in summ.items()},
               mc_traces={f'{k[0]}|{k[1]}|{int(k[2])}|{k[3]}|{k[4]}': v['trace'] for k, v in mc.items()
                          if k[2] == 1000.0 and k[0] == 'vnh5019'})
    with open(f'{HERE}/results/summary.json', 'w') as fjs:
        json.dump(out, fjs, indent=1, default=lambda o: o if not isinstance(o, tuple) else list(o))
    print('wrote results/summary.json')


if __name__ == '__main__':
    main()
