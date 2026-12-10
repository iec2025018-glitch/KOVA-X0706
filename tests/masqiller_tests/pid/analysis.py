#!/usr/bin/env python3
"""Side studies + all plots for the wheel PI, using the gains chosen by tune.py (results/summary.json).
  - speed estimator comparison (M, MA, MT_tick, MT_fast, MT_isr) at 0.05 / 0.3 m/s for every loop rate
  - anti-windup comparison (back-calculation, clamping, none) on the raw 0 -> 0.3 m/s step and the kerb
  - derivative term check, setpoint weight
  - VNH5019 current feedback: load-torque observer feed-forward (dob_gain) on slope / kerb; torque estimate
    from the current sense vs from the voltage model (what an L298N build could do)
  - driver comparison VNH5019 vs L298N: capability (torque-speed at 9.9 / 11.1 / 12.6 V) and loop results
Run after tune.py:  python3 analysis.py [--reuse-postbench]
"""
import json
import math
import os
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt   # noqa: E402
import numpy as np                # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import wheelsim as ws             # noqa: E402
import tune as T                  # noqa: E402

COL, INK, INK2 = T.COL, T.INK, T.INK2
plt.rcParams.update({'font.size': 9, 'axes.edgecolor': '#999999', 'axes.labelcolor': INK, 'xtick.color': INK2,
                     'ytick.color': INK2, 'axes.grid': True, 'grid.color': '#e6e6e6', 'grid.linewidth': 0.6,
                     'lines.linewidth': 1.6, 'legend.frameon': False, 'axes.spines.top': False,
                     'axes.spines.right': False, 'figure.dpi': 110})
S = json.load(open(f'{HERE}/results/summary.json'))
CH = S['chosen']
PL = f'{HERE}/plots'


def gains(driver, variant, f):
    return CH[f'{driver}|{variant}|{int(f)}']


def kw(d, **o):
    return T.ctrl_kw(d, **o)


def save(fig, name):
    fig.tight_layout(); fig.savefig(f'{PL}/{name}', dpi=110); plt.close(fig)


def ref_line(ax, t, r, label='command'):
    ax.plot(t, r, color=INK2, lw=1.0, ls='--', label=label)


# ------------------------------------------------------------------------------------------------ studies
def study_estimators(variant='jgb37_520_12v_330rpm_eta06', driver='vnh5019'):
    p = ws.motor_params(variant, driver); res = {}
    for f in T.RATES:
        d = gains(driver, variant, f)
        for est in ('M', 'MA', 'MT_tick', 'MT_fast', 'MT_isr'):
            lo, _ = T.sc_low(p, kw(d), f, est=est)
            hi, _ = T.sc_slope(p, kw(d), f, T.W_MAX, tau=0.0)
            Lh = ws.run(p, kw(d), f_loop=f, est=est, duration=2.0, ref=lambda t: T.W_MAX, w0=T.W_MAX,
                        ocv=lambda t: T.OCV_NOM, tau_roll=T.ROLL)
            tt = np.array(Lh['t']); m = tt > 1.0
            hi_meas = float(np.sqrt(np.mean((np.array(Lh['w_meas'])[m] - np.array(Lh['w'])[m]) ** 2)) / T.W_MAX * 100)
            hi_duty = float(np.std(np.array(Lh['duty'])[m]))
            res[f'{int(f)}|{est}'] = dict(low=lo, high_meas_rms=hi_meas, high_duty_std=hi_duty)
    return res


def study_antiwindup(variant='jgb37_520_12v_330rpm_eta06', driver='vnh5019', f=1000.0):
    p = ws.motor_params(variant, driver); d = gains(driver, variant, f); res = {}; traces = {}
    for aw in ('clamp', 'backcalc', 'none'):
        L = ws.run(p, kw(d, aw=aw), f_loop=f, est=T.EST, duration=2.5, ref=lambda t: T.W_MAX if t >= 0.2 else 0.0,
                   ocv=lambda t: T.OCV_NOM, use_slew=False, tau_roll=T.ROLL)
        w = np.array(L['w']); t = np.array(L['t'])
        k, Lk = T.sc_kerb(p, kw(d, aw=aw), f)
        res[aw] = dict(step_overshoot=float((w.max() - T.W_MAX) / T.W_MAX * 100), kerb=k)
        traces[aw] = (L, Lk)
    return res, traces


def study_derivative(variant='jgb37_520_12v_330rpm_eta06', driver='vnh5019', f=1000.0):
    p = ws.motor_params(variant, driver); d = gains(driver, variant, f); res = {}
    for Kd in (0.0, 0.02, 0.05, 0.1):
        up, _ = T.sc_slope(p, kw(d, Kd=Kd), f, T.W_MAX / 2)
        lo, _ = T.sc_low(p, kw(d, Kd=Kd), f)
        res[str(Kd)] = dict(dip=up['dip'], low_duty_std=lo['duty_std'], low_p2p=lo['p2p'])
    return res


def study_current_fb(driver='vnh5019', f=1000.0):
    res = {}
    for v in T.VARIANTS:
        p = ws.motor_params(v, driver); d = gains(driver, v, f)
        for g in (0.0, 0.5, 0.8):
            for spd, tag in ((T.W_MAX / 2, '015'), (T.W_MAX, '03')):
                up, _ = T.sc_slope(p, kw(d, dob_gain=g), f, spd)
                res[f'{v}|{g}|up{tag}'] = up
            dn, _ = T.sc_slope(p, kw(d, dob_gain=g), f, T.W_MAX / 2, tau=-T.SLOPE)
            res[f'{v}|{g}|dn015'] = dn
            lo, _ = T.sc_low(p, kw(d, dob_gain=g), f)
            res[f'{v}|{g}|low'] = lo
        # torque-estimate accuracy during a 5 deg slope at 0.15 m/s (no feed-forward): sensed vs model-based
        for sc_name, sc in (('nominal', None), ('R+30', dict(R=1.3)), ('eta-30', dict(eta=0.7))):
            pt = ws.motor_params(v, driver, scale=sc)
            _, L = T.sc_slope(pt, kw(d), f, T.W_MAX / 2, ocv=T.OCV_NOM, pm=p)
            t = np.array(L['t']); m = t > 2.0
            true = T.SLOPE + T.ROLL + pt['Ko'] * pt['eta'] * pt['I0']
            res[f'{v}|tauest|{sc_name}'] = dict(true=true, sensed=float(np.mean(np.array(L['tau_hat'])[m])),
                                                model=float(np.mean(np.array(L['tau_model'])[m])),
                                                sensed_std=float(np.std(np.array(L['tau_hat'])[m])),
                                                model_std=float(np.std(np.array(L['tau_model'])[m])))
    return res


def study_postbench(driver='vnh5019', f=1000.0, unc=0.10):
    """What the bench identification buys: redesign the high-speed set with R, Kt, eta known to +-10 %."""
    import itertools
    res = {}
    save_u = T.uncertainty_set
    def u10():
        for r, k, e in itertools.product((1 - unc, 1.0, 1 + unc), repeat=3):
            yield dict(R=r, Kt=k, eta=e)
    T.uncertainty_set = u10
    try:
        for v in T.VARIANTS:
            idn = S['ident'][f'{driver}|{v}']
            hi = T.design(v, driver, f, idn, sched=True, speeds=T.SPEEDS_HI)
            lo = T.design(v, driver, f, idn, sched=True, speeds=T.SPEEDS)
            p = ws.motor_params(v, driver); d = dict(lo=lo, hi=hi)
            up, _ = T.sc_slope(p, kw(d), f, T.W_MAX / 2); up3, _ = T.sc_slope(p, kw(d), f, T.W_MAX)
            dn, _ = T.sc_slope(p, kw(d), f, T.W_MAX / 2, tau=-T.SLOPE); lo_r, _ = T.sc_low(p, kw(d), f)
            res[v] = dict(wn_lo=lo['wn'], wn_hi=hi['wn'], Kp_hi=hi['Kp'], Ki_hi=hi['Ki'], Kp_lo=lo['Kp'], Ki_lo=lo['Ki'],
                          pm=hi['worst']['pm'], gm=hi['worst']['gm'], up015=up, up03=up3, dn015=dn, low=lo_r)
    finally:
        T.uncertainty_set = save_u
    return res


def study_vcomp(variant='jgb37_520_12v_330rpm_eta06', driver='vnh5019', f=1000.0):
    """Battery-voltage compensation: Nav2 ramp at a full / nominal / empty pack, compensation on vs off."""
    p = ws.motor_params(variant, driver); d = gains(driver, variant, f); res = {}
    for ocv in (12.6, 11.1, 9.9):
        for vc in (True, False):
            r, _ = T.sc_ramp(p, kw(d, vcomp=vc), f, ocv=ocv)
            res[f'{ocv}|{vc}'] = r
    return res


def capability_table():
    out = {}
    for dr in T.DRIVERS:
        for v in T.VARIANTS:
            p = ws.motor_params(v, dr)
            for V in (12.6, 11.1, 9.9):
                c_flat = ws.capability(p, V, T.ROLL, T.W_MAX)
                c_up = ws.capability(p, V, T.ROLL + T.SLOPE)
                need_ramp = p['J'] * T.ACC + T.ROLL     # torque for the 0.6 m/s^2 ramp at the top of the ramp
                out[f'{dr}|{v}|{V}'] = dict(stall=c_flat['tau_stall'], w0=c_flat['w0'], w_max_flat=c_flat['w_max'],
                                            tau_at_03=c_flat['tau_at_w'], need_ramp=need_ramp,
                                            ramp_ok=c_flat['tau_at_w'] >= need_ramp,
                                            w_max_5deg=c_up['w_max'], i_stall=min((V - p['Vd0']) / p['R'], p['ilim']))
    return out


# ------------------------------------------------------------------------------------------------ plots
def plot_ident():
    fig, axs = plt.subplots(1, 4, figsize=(12, 3))
    for ax, v in zip(axs, T.VARIANTS):
        p = ws.motor_params(v, 'vnh5019'); idn = T.identify(p)
        t = np.array(idn['t']); w = np.array(idn['w'])
        ax.plot(t, w, color=COL[0], lw=1.0, label='encoder speed (MT, 1 kHz log)')
        T4 = 4.0
        for (a, b, ws0, ws1, tau) in ((T4, 2 * T4, idn['w1'], idn['w2'], idn['tau_up']), (2 * T4, 3 * T4, idn['w2'], idn['w1'], idn['tau_down'])):
            tt = np.linspace(a, b, 200)
            ax.plot(tt, ws1 + (ws0 - ws1) * np.exp(-(tt - a) / tau), color=COL[1], lw=1.2, ls='--',
                    label='first-order fit' if a == T4 else None)
        ax.set_title(f'{T.SHORT[v]} rpm: K={idn["K"]:.2f} rad/s/V, tau={idn["tau_up"]:.2f} s', fontsize=9)
        ax.set_xlabel('time [s]'); ax.set_xlim(T4 - 0.5, 3 * T4)
    axs[0].set_ylabel('wheel speed [rad/s]'); axs[0].legend(loc='lower right', fontsize=7)
    fig.suptitle('Identification: on-ground step-duty test (VNH5019, robot on the floor, all 4 wheels same duty)', fontsize=10)
    save(fig, 'ident_step_duty.png')


def plot_variant(v, dr='vnh5019'):
    p = ws.motor_params(v, dr); sv = T.SHORT[v]
    # ---- step (small, unslewed) at the 4 rates + big raw step
    fig, axs = plt.subplots(1, 2, figsize=(11, 3.4))
    for c, f in zip(COL, T.RATES):
        d = gains(dr, v, f); _, L = T.sc_step(p, kw(d), f)
        axs[0].plot(L['t'], L['w'], color=c, lw=1.2, label=f'{int(f)} Hz')
        L2 = ws.run(p, kw(d), f_loop=f, est=T.EST, duration=2.5, ref=lambda t: T.W_MAX if t >= 0.2 else 0.0,
                    ocv=lambda t: T.OCV_NOM, use_slew=False, tau_roll=T.ROLL)
        axs[1].plot(L2['t'], L2['w'], color=c, lw=1.2, label=f'{int(f)} Hz')
    ref_line(axs[0], L['t'], L['ref']); ref_line(axs[1], L2['t'], L2['ref'])
    axs[0].set_title('small step 0.15 -> 0.18 m/s (no slew limiter)'); axs[1].set_title('raw step 0 -> 0.3 m/s (saturates; anti-windup)')
    for a in axs: a.set_xlabel('time [s]'); a.set_ylabel('wheel speed [rad/s]')
    axs[0].legend(fontsize=7); fig.suptitle(f'{sv} rpm + {dr}: step responses per loop rate', fontsize=10)
    save(fig, f'step_{sv}_{dr}.png')
    # ---- ramp (trapezoid)
    fig, axs = plt.subplots(2, 1, figsize=(9, 5), sharex=True)
    for c, f in zip(COL, T.RATES):
        d = gains(dr, v, f); _, L = T.sc_ramp(p, kw(d), f)
        axs[0].plot(L['t'], L['w'], color=c, lw=1.2, label=f'{int(f)} Hz')
        axs[1].plot(L['t'], L['duty'], color=c, lw=0.8)
    ref_line(axs[0], L['t'], L['ref'], 'Nav2 command (0.6 m/s^2)')
    axs[0].set_ylabel('wheel speed [rad/s]'); axs[1].set_ylabel('duty'); axs[1].set_xlabel('time [s]')
    axs[0].legend(fontsize=7, ncol=5); axs[0].set_title(f'{sv} rpm + {dr}: Nav2 ramp 0 -> 0.3 m/s -> 0, OCV {T.OCV_NOM} V, rolling {T.ROLL} N m')
    save(fig, f'ramp_{sv}_{dr}.png')
    # ---- slope (1 kHz): up 0.15 / 0.3 m/s step, down 0.15, up ramp-in; with/without current feed-forward
    f = 1000.0; d = gains(dr, v, f)
    fig, axs = plt.subplots(1, 4, figsize=(13, 3.2))
    cases = [('5 deg up, step, 0.15 m/s', dict(v=T.W_MAX / 2)), ('5 deg up, step, 0.3 m/s', dict(v=T.W_MAX)),
             ('5 deg down, step, 0.15 m/s', dict(v=T.W_MAX / 2, tau=-T.SLOPE)),
             ('5 deg up, entered over 0.4 m, 0.15 m/s', dict(v=T.W_MAX / 2, ramp_s=0.4 / 0.15, dur=5.0))]
    for ax, (title, a) in zip(axs, cases):
        for c, (g, lab) in zip((COL[0], COL[1]), ((0.0, 'PI + FF'), (0.5, 'PI + FF + current-sense load FF (DOB 0.5)'))):
            if g > 0 and not p['sense']: continue
            r, L = T.sc_slope(p, kw(d, dob_gain=g), f, **a)
            ax.plot(L['t'], np.array(L['w']) / a['v'] * 100, color=c, lw=1.1, label=f'{lab}: dip {r["dip"]:.0f} %')
        ax.axhline(90, color=INK2, lw=0.8, ls=':'); ax.set_title(title, fontsize=9); ax.set_xlabel('time [s]')
        ax.legend(fontsize=6.5, loc='lower right')
    axs[0].set_ylabel('speed [% of command]')
    fig.suptitle(f'{sv} rpm + {dr}, 1 kHz: 5 deg slope load 0.128 N m per wheel at t = 1 s (dotted: -10 %)', fontsize=10)
    save(fig, f'slope_{sv}_{dr}.png')
    # ---- low speed, estimators
    fig, axs = plt.subplots(2, 2, figsize=(11, 5), sharex=True)
    for col, f in enumerate((200.0, 1000.0)):
        d = gains(dr, v, f)
        for c, est in zip(COL, ('M', 'MA', 'MT_tick', 'MT_fast')):
            r, L = T.sc_low(p, kw(d), f, est=est)
            axs[0, col].plot(L['t'], L['w'], color=c, lw=0.9, label=f'{est}: p-p {r["p2p"]:.0f} %')
            axs[1, col].plot(L['t'], L['duty'], color=c, lw=0.7)
        ref_line(axs[0, col], L['t'], [0.05 / T.R_WHEEL if x > 0.2 else 0 for x in L['t']])
        axs[0, col].set_title(f'{int(f)} Hz loop: true wheel speed at 0.05 m/s', fontsize=9)
        axs[0, col].legend(fontsize=7, loc='upper right'); axs[1, col].set_xlabel('time [s]')
        axs[0, col].set_ylim(0, 3.5)
    axs[0, 0].set_ylabel('wheel speed [rad/s]'); axs[1, 0].set_ylabel('duty')
    fig.suptitle(f'{sv} rpm + {dr}: low speed 0.05 m/s, Coulomb friction + stiction, per speed estimator', fontsize=10)
    save(fig, f'lowspeed_{sv}_{dr}.png')
    # ---- battery sag + kerb
    fig, axs = plt.subplots(1, 3, figsize=(13, 3.2))
    for c, (vc, lab) in zip(COL, ((True, 'voltage compensation on'), (False, 'off (V_nom 11.1 V)'))):
        r, L = T.sc_sag(p, kw(d, vcomp=vc), f)
        axs[0].plot(L['t'], L['w'], color=c, lw=1.1, label=f'{lab}: max err {r["max_err"]:.1f} %')
    axs[0].set_title('battery 12.6 -> 11.1 V in 2 s at 0.24 m/s', fontsize=9); axs[0].legend(fontsize=7)
    axs[0].set_ylabel('wheel speed [rad/s]')
    r, L = T.sc_kerb(p, kw(d), f)
    axs[1].plot(L['t'], L['w'], color=COL[0], lw=1.1, label='wheel speed')
    ref_line(axs[1], L['t'], L['ref']); axs[1].set_title('kerb: 0.30 N m 0.15 s, then 0.10 N m 0.4 s', fontsize=9)
    axs[1].legend(fontsize=7)
    axs[2].plot(L['t'], np.array(L['load']) + T.ROLL, color=INK2, lw=1.0, ls='--', label='true load (+ rolling)')
    if p['sense']: axs[2].plot(L['t'], L['tau_hat'], color=COL[1], lw=1.0, label='estimate from current sense')
    axs[2].plot(L['t'], L['tau_model'], color=COL[2], lw=1.0, label='estimate from duty, V_batt, speed (no sensor)')
    axs[2].set_title('load-torque estimates (20 ms filter)', fontsize=9); axs[2].set_ylabel('N m'); axs[2].legend(fontsize=7)
    for a in axs: a.set_xlabel('time [s]')
    fig.suptitle(f'{sv} rpm + {dr}, 1 kHz', fontsize=10)
    save(fig, f'battery_kerb_{sv}_{dr}.png')


def plot_bode():
    fig, axs = plt.subplots(2, 4, figsize=(13, 5), sharex='col')
    for k, v in enumerate(T.VARIANTS):
        for c, f in zip(COL, T.RATES):
            d = gains('vnh5019', v, f); p = ws.motor_params(v, 'vnh5019')
            K, tau = ws.linear_plant(p); dl = ws.SpeedEstimator(T.EST, 1 / f, p['cpr']).delay(3.75)
            wv = np.logspace(-1, math.log10(0.98 * math.pi * f), 400)
            L = np.array([T.loop_tf(x, d['hi']['Kp'], d['hi']['Ki'], 1 / f, K, tau, p['te'], dl) for x in wv])
            axs[0, k].semilogx(wv, 20 * np.log10(np.abs(L)), color=c, lw=1.1, label=f'{int(f)} Hz')
            axs[1, k].semilogx(wv, np.unwrap(np.angle(L)) * 180 / math.pi, color=c, lw=1.1)
        axs[0, k].axhline(0, color=INK2, lw=0.8); axs[1, k].axhline(-180, color=INK2, lw=0.8)
        axs[0, k].set_title(f'{T.SHORT[v]} rpm', fontsize=9); axs[1, k].set_xlabel('rad/s'); axs[1, k].set_ylim(-270, 0)
    axs[0, 0].set_ylabel('|L| [dB]'); axs[1, 0].set_ylabel('phase [deg]'); axs[0, 0].legend(fontsize=7)
    fig.suptitle('Open loop L = PI(z) ZOH P(s) e^{-s delay}: VNH5019, high-speed gain set, nominal plant, motoring, 0.15 m/s', fontsize=10)
    save(fig, 'bode_vnh5019.png')


def plot_robust():
    tr = S['mc_traces']
    fig, axs = plt.subplots(1, 4, figsize=(13, 3.2), sharey=True)
    for ax, v in zip(axs, T.VARIANTS):
        for key, val in tr.items():
            dr, var, f, sc, ocv = key.split('|')
            if var != v: continue
            c = {'12.6': COL[0], '11.1': COL[1], '9.9': COL[6]}[ocv]
            ax.plot(val['t'], val['w'], color=c, lw=0.6, alpha=0.6)
        ax.plot([], [], color=COL[0], label='12.6 V'); ax.plot([], [], color=COL[1], label='11.1 V'); ax.plot([], [], color=COL[6], label='9.9 V')
        t = np.linspace(0, 4.5, 400); ax.plot(t, [T.trapezoid(x) for x in t], color=INK, lw=1.0, ls='--')
        ax.set_title(f'{T.SHORT[v]} rpm', fontsize=9); ax.set_xlabel('time [s]')
    axs[0].set_ylabel('wheel speed [rad/s]'); axs[0].legend(fontsize=7)
    fig.suptitle('Robustness, VNH5019 1 kHz: ramp with R, Kt, eta x {0.7, 1.3} (8 corners + nominal) x OCV (nominal FF/gains)', fontsize=10)
    save(fig, 'robust_ramp_vnh5019.png')


def plot_drivers(cap):
    fig, axs = plt.subplots(1, 4, figsize=(13, 3.4), sharey=True)
    for ax, v in zip(axs, T.VARIANTS):
        for c, dr in zip((COL[0], COL[1]), T.DRIVERS):
            p = ws.motor_params(v, dr)
            for V, ls in ((12.6, '-'), (11.1, '--'), (9.9, ':')):
                w = np.linspace(0, 30, 300)
                tau = [ws.capability(p, V, 0.0, x)['tau_at_w'] for x in w]
                ax.plot(w, tau, color=c, ls=ls, lw=1.1, label=f'{dr} {V} V')
        ax.axhline(T.ROLL + T.SLOPE, color=INK2, lw=0.8); ax.text(0.3, T.ROLL + T.SLOPE + 0.005, '5 deg + rolling', fontsize=7, color=INK2)
        p = ws.motor_params(v)
        ax.plot([T.W_MAX], [p['J'] * T.ACC + T.ROLL], 'o', color=COL[7], ms=5)
        ax.text(T.W_MAX + 0.3, p['J'] * T.ACC + T.ROLL, '0.6 m/s^2 at 0.3 m/s', fontsize=7, color=INK)
        ax.axvline(T.W_MAX, color=INK2, lw=0.6, ls=':')
        ax.set_xlim(0, 30); ax.set_ylim(0, 0.45); ax.set_title(f'{T.SHORT[v]} rpm', fontsize=9); ax.set_xlabel('wheel speed [rad/s]')
    axs[0].set_ylabel('max wheel torque [N m]'); axs[0].legend(fontsize=6.5)
    fig.suptitle('Available wheel torque at full duty: VNH5019 (blue) vs L298N (orange), battery 12.6 / 11.1 / 9.9 V', fontsize=10)
    save(fig, 'driver_capability.png')


def main():
    os.makedirs(PL, exist_ok=True)
    out = {}
    out['capability'] = cap = capability_table()
    print('capability done', flush=True)
    out['estimators'] = study_estimators(); print('estimators done', flush=True)
    aw, aw_tr = study_antiwindup(); out['antiwindup'] = aw; print('aw done', aw, flush=True)
    out['derivative'] = study_derivative(); print('derivative done', out['derivative'], flush=True)
    out['current_fb'] = study_current_fb(); print('current fb done', flush=True)
    if '--reuse-postbench' in sys.argv and os.path.exists(f'{HERE}/results/studies.json'):
        out['postbench'] = json.load(open(f'{HERE}/results/studies.json'))['postbench']
    else:
        out['postbench'] = study_postbench()
    print('postbench done', flush=True)
    out['vcomp'] = study_vcomp(); print('vcomp done', flush=True)
    json.dump(out, open(f'{HERE}/results/studies.json', 'w'), indent=1)
    plot_ident(); plot_bode(); plot_robust(); plot_drivers(cap)
    for v in T.VARIANTS:
        plot_variant(v, 'vnh5019')
    plot_variant('jgb37_520_12v_330rpm_eta06', 'l298n')
    # anti-windup plot
    fig, axs = plt.subplots(1, 2, figsize=(11, 3.2))
    for c, (awn, (L, Lk)) in zip(COL, aw_tr.items()):
        axs[0].plot(L['t'], L['w'], color=c, lw=1.1, label=f'{awn}: overshoot {aw[awn]["step_overshoot"]:.0f} %')
        axs[1].plot(Lk['t'], Lk['w'], color=c, lw=1.1, label=f'{awn}: after kerb +{aw[awn]["kerb"]["over_after"]:.0f} %')
    axs[0].set_title('raw step 0 -> 0.3 m/s', fontsize=9); axs[1].set_title('kerb at 0.15 m/s', fontsize=9)
    for a in axs: a.legend(fontsize=7); a.set_xlabel('time [s]')
    axs[0].set_ylabel('wheel speed [rad/s]')
    fig.suptitle('Anti-windup: 330 rpm (eta 0.6) + VNH5019, 1 kHz (back-calculation with Tt = Kp/Ki)', fontsize=10)
    save(fig, 'antiwindup_330_eta06_vnh5019.png')
    print('plots done')


if __name__ == '__main__':
    main()
