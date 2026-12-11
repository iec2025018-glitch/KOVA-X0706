#!/usr/bin/env python3
"""A5 + sysid: fit the brushed DC gear-motor model (motor_model.py) to bench data for ONE wheel corner.

TARGET MOTOR (user, 11 Dec 2026, fixed): JGB37-520 DC 12 V 330 rpm WITH Hall encoder, ratio 1:18.8
(11 PPR x 4 x 18.8 = 827 counts per wheel rev; the ratio is verified on the bench by counting).

Two input paths:
  A. cheap-tool bench tables (multimeter, luggage scale, encoder or phone video), one CSV per test in a folder:
     python3 fit_motor.py --bench DIR [--write motor_model.yaml] [--activate]
     tests, CSV formats and equipment: ~/swerve_metrics/sysid/PROCEDURES.md section 1 (templates in sysid/templates/)
     python3 fit_motor.py --selftest-bench   # synthetic bench day (truth = eta 0.45 motor), Monte-Carlo coverage
  B. one logged time series (INA219/Teensy at >= 100 Hz), the original A5 procedure (a5/BENCH_PROCEDURE.md):
     python3 fit_motor.py bench.csv --ratio 18.8 [--v-nom 12] [--wheel-inertia 1e-5] [--ambient 25]
     python3 fit_motor.py --selftest            # synthetic bench run with known parameters, checks the fit
CSV columns (header names, any order; SI units at the gearbox OUTPUT shaft):
  time [s], voltage [V at the motor terminals], current [A], wheel_speed [rad/s]
  optional: torque [N m load torque on the output shaft, + = opposing the motor], temp [degC winding/can]
Model (same as motor_model.py)
  electrical  V = R I + Ko w + Vb sign(I)                  (L/R ~ 1 ms is ignored at bench sample rates)
  mechanical  Ko eta (I - I0 sgn(w) - cv w) = torque + J dw/dt
  thermal     C dT/dt = I^2 R - (T - Ta) / Rth
  Ko = Kt N (output-side back-EMF / torque constant), tau_mech(no load) = J R / (Ko^2 eta)
Without a torque column eta cannot be separated from J (only J/eta and I0 are fitted): do the torque steps.
Prints the fitted numbers and a `bench_fit` variant block for motor_model.yaml.
"""
import argparse, glob, csv, math, sys
import numpy as np


def load(path):
    with open(path) as f:
        rd = csv.DictReader(f); rows = list(rd)
    cols = {k.strip().lower(): k for k in rows[0]}
    def col(n):
        return np.array([float(r[cols[n]]) for r in rows]) if n in cols else None
    d = dict(t=col('time'), V=col('voltage'), I=col('current'), w=col('wheel_speed'), tau=col('torque'), T=col('temp'))
    for k in ('t', 'V', 'I', 'w'):
        if d[k] is None: sys.exit(f'missing column {k}')
    return d


def smooth_deriv(t, x, win=0.05):
    """Savitzky-Golay-like local linear slope over +-win seconds (numpy only)."""
    dx = np.zeros_like(x); n = len(x)
    dt = np.median(np.diff(t)); h = max(2, int(round(win / dt)))
    for k in range(n):
        a, b = max(0, k - h), min(n, k + h + 1)
        tt = t[a:b] - t[k]
        if len(tt) >= 3 and np.ptp(tt) > 0:
            dx[k] = np.polyfit(tt, x[a:b], 1)[0]
    return dx


def fit_first_order(t, w):
    """w(t) = ws + (w0 - ws) exp(-t / tau): grid over tau, linear LS for (ws, amplitude)."""
    best = None
    for tau in np.exp(np.linspace(np.log(0.003), np.log(5.0), 400)):
        e = np.exp(-(t - t[0]) / tau); A = np.c_[np.ones_like(e), e]
        c, *_ = np.linalg.lstsq(A, w, rcond=None); sse = float(np.sum((A @ c - w) ** 2))
        if best is None or sse < best[0]: best = (sse, tau, c[0], c[0] + c[1])
    return dict(tau=best[1], w_ss=best[2], w_start=best[3], rms=math.sqrt(best[0] / len(t)))


def fit(d, ratio, v_nom=12.0, wheel_J=1e-5, ambient=None, verbose=True):
    t, V, I, w = d['t'], d['V'], d['I'], d['w']; tau = d['tau']
    out = {}
    # ---- 1. electrical: V = R I + Ko w + Vb sign(I)   (all samples with the motor powered)
    on = np.abs(V) > 0.2
    A = np.c_[I[on], w[on], np.sign(I[on])]
    (R, Ko, Vb), *_ = np.linalg.lstsq(A, V[on], rcond=None)
    out.update(R=R, Ko=Ko, Vb=Vb, elec_rms=float(np.sqrt(np.mean((A @ [R, Ko, Vb] - V[on]) ** 2))))
    # ---- 2. no-load current I0 + cv w (powered, no torque, steady: |dw/dt| small)
    wd = smooth_deriv(t, w)
    steady = on & (np.abs(wd) < 0.5) & (np.abs(w) > 1.0)
    noload = steady & ((np.abs(tau) < 0.005) if tau is not None else (np.abs(I) < np.percentile(np.abs(I[steady]), 60)))
    A = np.c_[np.sign(w[noload]), w[noload]]
    (I0, cv), *_ = np.linalg.lstsq(A, I[noload], rcond=None)
    out.update(I0=I0, cv=cv)
    # ---- 3. mechanical: Ko eta (I - I0 sgn w - cv w) = tau + J dw/dt
    ie = I - I0 * np.tanh(w / 0.5) - cv * w
    use = on & (np.abs(ie) > 0.01)
    if tau is not None:
        A = np.c_[ie[use], -wd[use]]
        (a, J), *_ = np.linalg.lstsq(A, tau[use], rcond=None)
        out.update(eta=a / Ko, J=J)
    else:
        mov = use & (np.abs(wd) > 2.0)
        J_over_eta = float(np.sum(Ko * ie[mov] * wd[mov]) / np.sum(wd[mov] ** 2))
        out.update(eta=None, J_over_eta=J_over_eta)
    # ---- 4. time constants of the no-load voltage steps (direct exponential fit, cross-check of R, Ko, J)
    edges = np.nonzero(np.abs(np.diff(V)) > 0.5)[0] + 1
    taus = []
    for k, e in enumerate(edges):
        stop = edges[k + 1] if k + 1 < len(edges) else len(t)
        seg = slice(e, min(stop, e + int(1.5 / np.median(np.diff(t)))))
        if tau is not None and np.mean(np.abs(tau[seg])) > 0.01: continue
        if abs(V[e]) < 0.5: continue
        r = fit_first_order(t[seg], w[seg])
        if abs(r['w_ss'] - r['w_start']) > 2.0: taus.append(dict(V=round(float(V[e]), 2), **{k: round(v, 4) for k, v in r.items()}))
    out['steps'] = taus
    if taus: out['tau_mech_noload'] = float(np.median([s['tau'] for s in taus]))
    # ---- 5. thermal (optional): dT/dt = P/C - (T - Ta)/(Rth C),  P = I^2 R
    if d['T'] is not None:
        T = d['T']; Ta = ambient if ambient is not None else float(T[0])
        # 1 s bins (the bench logs fast and slow parts at different rates), central differences
        b = np.floor(t).astype(int); ub = np.unique(b)
        tb = np.array([t[b == u].mean() for u in ub]); Tb = np.array([T[b == u].mean() for u in ub])
        I2 = np.array([np.mean(I[b == u] ** 2) for u in ub])
        P = I2 * R * (1 + 0.00393 * (Tb - Ta))
        Td = np.gradient(Tb, tb)
        A = np.c_[P, -(Tb - Ta)]
        (invC, invRC), *_ = np.linalg.lstsq(A, Td, rcond=None)
        out.update(C_th=1 / invC, R_th=invC / invRC, T_amb=Ta)
    # ---- derived, at v_nom
    eta = out.get('eta') or 0.6
    Ro = R; out['w0_vnom'] = (v_nom - Vb - I0 * Ro) / Ko
    out['tau_stall_vnom'] = Ko * eta * ((v_nom - Vb) / Ro - I0)
    out['I_stall_vnom'] = (v_nom - Vb) / Ro
    if out.get('J') is not None:
        out['rotor_inertia_motor_side'] = max(out['J'] - wheel_J, 0.0) / ratio ** 2
        out['tau_mech_model'] = out['J'] * Ro / (Ko * Ko * eta)
    if verbose:
        print('fit:', {k: (round(v, 6) if isinstance(v, float) else v) for k, v in out.items() if k != 'steps'})
        for s in taus: print('  step', s)
    return out


def yaml_block(o, ratio, v_nom):
    eta = o.get('eta'); note = '' if eta else '  # eta NOT identified (no torque column): placeholder 0.6'
    lines = ['  bench_fit:',
             f'    v_nom: {v_nom}', f'    ratio: {ratio}',
             f'    resistance_ohm: {o["R"]:.4f}      # leads + winding; add the brush drop Vb={o["Vb"]:.3f} V to motor_model.driver_drop_v',
             f'    kt_nm_per_a: {o["Ko"] / ratio:.6f}   # motor side; Ko = {o["Ko"]:.4f} N m/A at the output',
             f'    no_load_current_a: {o["I0"]:.4f}   # + viscous {o["cv"]:.5f} A/(rad/s) (not in the sim model)',
             f'    efficiency: {eta if eta else 0.6:.4f}{note}']
    if o.get('rotor_inertia_motor_side') is not None:
        lines.append(f'    rotor_inertia: {o["rotor_inertia_motor_side"]:.3e}')
    lines.append('    uncalibrated: bench')
    s = '\n'.join(lines)
    if o.get('C_th'):
        s += f'\n# motor_model: thermal_resistance_k_per_w: {o["R_th"]:.2f}   thermal_capacitance_j_per_k: {o["C_th"]:.2f}'
    return s


# ---------------------------------------------------------------- synthetic bench run
def synth(p, seed=0):
    """Simulate the bench procedure (BENCH_PROCEDURE.md) on a motor with parameters p; returns CSV-like dict."""
    rng = np.random.default_rng(seed)
    h = 1e-4; fs = 200.0; every = int(round(1 / (fs * h)))
    Ko, R, L, eta, I0, cv, J, Vb = p['Ko'], p['R'], p['L'], p['eta'], p['I0'], p['cv'], p['J'], p['Vb']
    # segments: (duration, V, load torque, blocked)
    seq = [(1.0, 0.0, 0.0, False)]
    for v in (3.0, 6.0, 9.0, 12.0, 6.0, 0.0, -6.0, -12.0, 0.0):    # no-load voltage steps (both directions)
        seq.append((1.5, v, 0.0, False))
    for m in (0.04, 0.08, 0.12):                                    # drum + hanging mass steps at 12 V
        seq += [(1.0, 12.0, 0.0, False), (1.5, 12.0, m, False)]
    seq += [(0.5, 0.0, 0.0, False)]
    for v in (2.0, 4.0):                                            # short locked-rotor (stall) tests
        seq += [(0.6, v, 0.0, True), (0.6, 0.0, 0.0, False)]
    T = p['Ta']; i = 0.0; w = 0.0; tt = 0.0; rows = []
    Rth, Cth = p['Rth'], p['Cth']
    for k_seg, (dur, v, tl, blk) in enumerate(seq + [(60.0, 4.0, 0.0, True), (60.0, 0.0, 0.0, False)]):
        thermal_seg = k_seg >= len(seq)
        hh = 0.01 if thermal_seg else h                                 # thermal part: quasi-static current
        n = int(round(dur / hh)); ev = 25 if thermal_seg else every    # thermal part logged at 4 Hz
        for k in range(n):
            Rt = R * (1 + 0.00393 * (T - p['Ta']))
            if thermal_seg:
                i = (v - Vb * (1 if v > 0 else 0) - Ko * w) / Rt if v > 0 else 0.0
            else:
                vb = Vb * math.tanh(i / 0.02)
                i += (v - Rt * i - Ko * w - vb) / L * hh
            tm = Ko * eta * (i - I0 * math.tanh(w / 0.5) - cv * w)
            if blk:
                w = 0.0; tau_meas = tm
            else:
                tload = tl * math.tanh(w / 0.2)
                w += (tm - tload) / J * hh; tau_meas = tload
            T += hh * (i * i * Rt - (T - p['Ta']) / Rth) / Cth
            if k % ev == 0:
                rows.append((tt + k * hh, v + rng.normal(0, 0.01), i + rng.normal(0, 0.005),
                             w + rng.normal(0, 0.03), tau_meas + rng.normal(0, 0.002), T + rng.normal(0, 0.1)))
        tt += dur
    a = np.array(rows)
    return dict(t=a[:, 0], V=a[:, 1], I=a[:, 2], w=a[:, 3], tau=a[:, 4], T=a[:, 5])


def selftest():
    N = 30
    p = dict(Ko=0.0183 * N, R=9.6, L=3e-3, eta=0.55, I0=0.085, cv=0.0012, J=1.6e-3, Vb=0.25, Ta=25.0, Rth=14.0, Cth=18.0)
    d = synth(p)
    o = fit(d, N, ambient=25.0)
    true = dict(R=p['R'], Ko=p['Ko'], eta=p['eta'], I0=p['I0'], J=p['J'], R_th=p['Rth'], C_th=p['Cth'], Vb=p['Vb'])
    tol = dict(R=0.05, Ko=0.03, eta=0.05, I0=0.15, J=0.15, R_th=0.15, C_th=0.15, Vb=0.4)
    ok = True
    print('\nparam   true      fit       err%')
    for k, v in true.items():
        e = (o[k] - v) / v
        ok &= abs(e) < tol[k]
        print(f'{k:6s} {v:9.5g} {o[k]:9.5g} {100 * e:7.2f} {"ok" if abs(e) < tol[k] else "FAIL"}')
    tm_true = p['J'] * p['R'] / (p['Ko'] ** 2 * p['eta'])
    print(f'tau_mech no-load: model {tm_true:.4f} s, step fits {o.get("tau_mech_noload", float("nan")):.4f} s')
    ok &= abs(o.get('tau_mech_noload', 0) - tm_true) / tm_true < 0.25
    # without the torque column: J/eta and I0 only
    d2 = dict(d); d2['tau'] = None; d2['T'] = None
    o2 = fit(d2, N, verbose=False)
    jr = o2['J_over_eta'] / (p['J'] / p['eta'])
    print(f'no-torque fit: J/eta ratio fit/true = {jr:.3f}, R err {100 * (o2["R"] / p["R"] - 1):.2f}%')
    ok &= abs(jr - 1) < 0.2
    print('\n' + yaml_block(o, N, 12.0))
    print('SELFTEST', 'PASS' if ok else 'FAIL')
    return ok



# ======================================================================================================================
# B. Cheap-tool bench tables (sysid, 11 Dec 2026). Tests and CSV formats: ~/swerve_metrics/sysid/PROCEDURES.md sec. 1
# ======================================================================================================================
import os  # noqa: E402
SYSID = os.path.expanduser('~/swerve_metrics/sysid')
sys.path.insert(0, SYSID)
from sysid_core import linfit, lmfit, propagate, read_csv, write_csv, vs, save_result, fmt, coverage, wmean, G  # noqa: E402

HALL_PPR = 11                   # JGB37-520 Hall encoder pulses per motor rev and channel (x4 quadrature)
RPM2RAD = 2 * math.pi / 60
# Truth of the synthetic bench day: the 330 rpm encoder motor as it may really be. Gearbox efficiency 0.45 (the
# datasheet implies 0.30, the slope-ladder what-if used 0.60); R 9.6 ohm, near the datasheet 10 ohm.
# cv: viscous no-load current per OUTPUT rad/s. cs_*: VNH5019 current sense in Teensy 12-bit ADC counts (0.14 V/A
# nominal = 173.8 counts/A at 3.3 V; +7 % board gain error and a 12-count offset).
TRUTH_330 = dict(ratio=18.8, R=9.6, kt=0.0172, eta=0.45, I0=0.11, cv=0.0008, Vb=0.25, L=2.4e-3, rotor=1.8e-6,
                 J_wheel=1.45e-4, cs_gain=173.8 * 1.07, cs_off=12.0)
# measurement noise of the cheap tools (1 sigma). *_sys are per-instrument systematic errors (one draw per bench day)
NOISE = dict(dmm_v_rel=0.003, dmm_v_abs=0.01, dmm_i_rel=0.008, dmm_i_abs=0.003, rpm_rel=0.003, scale_abs=0.010,
             scale_rel=0.005, scale_gain_sys=0.01, drum_r_sys=0.0002, enc_align_counts=3.0, cs_counts=2.0,
             r_position_rel=0.03, adc_i_a=0.010, spd_window_s=0.02)
DRUM_R = 0.0405                 # wheel tread radius 0.040 + half a 1 mm string


def truth_constants(t):
    Ko = t['kt'] * t['ratio']
    return dict(Ko=Ko, J=t['rotor'] * t['ratio'] ** 2 + t['J_wheel'])


def synth_bench(t=TRUTH_330, seed=0, noise=NOISE, outdir=None):
    """Simulate the cheap-tool bench day (PROCEDURES.md 1.1-1.7) on a motor with truth t. Returns {test: (cols, meta)};
    writes the CSVs into outdir if given (same files the user fills in)."""
    rng = np.random.default_rng(seed); nz = noise
    c = truth_constants(t); Ko, J = c['Ko'], c['J']
    R, Vb, I0, cv, eta = t['R'], t['Vb'], t['I0'], t['cv'], t['eta']
    g_sys = 1 + rng.normal(0, nz['scale_gain_sys'])                 # luggage-scale gain error (after the bottle check)
    r_true = DRUM_R + rng.normal(0, nz['drum_r_sys'])               # real string radius on the wheel
    dmm_i = lambda i: i + rng.normal(0, nz['dmm_i_rel'] * abs(i) + nz['dmm_i_abs'])
    dmm_v = lambda v: v + rng.normal(0, nz['dmm_v_rel'] * abs(v) + nz['dmm_v_abs'])
    scale = lambda kg: round((kg * g_sys + rng.normal(0, nz['scale_abs'] + nz['scale_rel'] * abs(kg))) * 100) / 100
    T = {}
    # 1.1 encoder counts per wheel turn (hand-turned N turns against a tape mark)
    cpr = HALL_PPR * 4 * t['ratio']; turns = np.array([1, 2, 5, 10, 20])
    T['motor_encoder'] = (dict(turns=turns, counts=np.round(cpr * turns + rng.normal(0, nz['enc_align_counts'], len(turns)))),
                          dict(hall_ppr=HALL_PPR, quadrature=4))
    # 1.2 VNH5019 current sense vs multimeter (duty 1.0: load by braking the wheel by hand; duty 0.5 rows)
    D = np.r_[np.ones(6), 0.5 * np.ones(3)]; Itr = np.r_[0.1, 0.3, 0.6, 0.9, 1.2, 1.5, 0.3, 0.6, 0.9]
    raw = np.round(t['cs_gain'] * D * Itr + t['cs_off'] + rng.normal(0, nz['cs_counts'], len(D)))
    T['motor_cs_cal'] = (dict(duty=D, dmm_a=np.array([dmm_i(i) for i in Itr]), cs_raw=raw), dict(cs_units='adc_counts'))
    # 1.3 locked rotor, low voltage, 3 rotor positions per voltage (commutator position changes R by a few %)
    Vl = np.repeat([0.6, 1.0, 1.5, 2.0, 2.5, 3.0], 3)
    Il = np.array([max(v - Vb, 0) / (R * (1 + rng.normal(0, nz['r_position_rel']))) for v in Vl])
    T['motor_locked'] = (dict(voltage_v=[dmm_v(v) for v in Vl], current_a=[dmm_i(i) for i in Il]), {})
    # 1.4 no load, both directions (bench supply or fixed duty; speed from the encoder)
    Vn = np.array([3.0, 4.5, 6.0, 7.5, 9.0, 10.5, 12.0, -6.0, -12.0]); s = np.sign(Vn)
    wn = s * (np.abs(Vn) - Vb - R * I0) / (Ko + R * cv); In = s * (I0 + cv * np.abs(wn))
    T['motor_noload'] = (dict(voltage_v=[dmm_v(v) for v in Vn], current_a=[dmm_i(i) for i in In],
                              speed_rpm=wn / RPM2RAD * (1 + rng.normal(0, nz['rpm_rel'], len(wn)))), {})
    # 1.5 luggage-scale pulley test: stall rows (string to a fixed luggage scale, <= 2 s each) and lift rows
    #     (a measured water mass lifted at 12 V, speed from the encoder)
    rows = dict(mode=[], voltage_v=[], current_a=[], scale_kg=[], speed_rpm=[])
    for v in (3.0, 4.5, 6.0, 7.5, 9.0):
        i = (v - Vb) / R; u = rng.uniform(0.5, 1.0)                  # stiction: part of I0 still acts at stall
        tau = Ko * eta * (i - u * I0)
        rows['mode'].append('stall'); rows['voltage_v'].append(dmm_v(v)); rows['current_a'].append(dmm_i(i))
        rows['scale_kg'].append(scale(tau / r_true / G)); rows['speed_rpm'].append(0.0)
    for m in (0.10, 0.20, 0.30, 0.40):
        v = 12.0; tau = m * G * r_true
        w = (v - Vb - R * (I0 + tau / (Ko * eta))) / (Ko + R * cv); i = I0 + cv * w + tau / (Ko * eta)
        rows['mode'].append('lift'); rows['voltage_v'].append(dmm_v(v)); rows['current_a'].append(dmm_i(i))
        rows['scale_kg'].append(round(m + rng.normal(0, 0.001), 3))   # water mass on the kitchen scale (1 g)
        rows['speed_rpm'].append(w / RPM2RAD * (1 + rng.normal(0, nz['rpm_rel'])))
    T['motor_pull'] = (rows, dict(drum_radius_m=DRUM_R, drum_radius_sigma_m=nz['drum_r_sys'],
                                  scale_gain_sigma=nz['scale_gain_sys']))
    # 1.6 spin-down (coast) from 12 V no load: encoder speed over 20 ms windows at 100 Hz
    w = (12 - Vb - R * I0) / (Ko + R * cv); tt, ww = [], []; h = 1e-4; tm = 0.0; nxt = 0.0
    while w > 0 and tm < 5:
        w += h * (-Ko * eta * (I0 * math.tanh(w / 0.5) + cv * w)) / J; tm += h
        if tm >= nxt:
            tt.append(tm); ww.append(max(w, 0) + rng.normal(0, 2 * math.pi / cpr / nz['spd_window_s'] / math.sqrt(3))); nxt += 0.01
    T['motor_spindown'] = (dict(time_s=np.array(tt), speed_rad_s=np.array(ww)), {})
    # 1.7 locked-rotor current step at 3 V, 20 kHz ADC on a 0.1 ohm shunt (or the CS pin if it has no RC filter)
    ts = np.arange(0, 0.004, 5e-5); tau_e = t['L'] / R; i_inf = (3.0 - Vb) / R
    ii = np.where(ts >= 0.0005, i_inf * (1 - np.exp(-(ts - 0.0005) / tau_e)), 0.0) + rng.normal(0, nz['adc_i_a'], len(ts))
    T['motor_lstep'] = (dict(time_s=ts, current_a=ii), dict(step_time_s=0.0005, voltage_v=3.0))
    # 1.8 load step, "release" (the clean torque step): 12 V fixed duty (open loop) lifting a 0.25 kg water mass at
    #     constant speed; at t_cut the string is cut -> load torque m g r and inertia m r^2 vanish at once, the drum
    #     speed is continuous (no impulse). CS current and encoder speed at 1 kHz (ADC noise 15 mA, speed ~0.3 rad/s).
    m_l = 0.25; t_cut = 1.2; i_ = 0.0; w = 0.0; h = 2e-5; tl, il, wl = [], [], []; nxt = 0.0; tm = 0.0
    while tm < 2.4:
        on = tm < t_cut; tau_l = m_l * G * r_true if on else 0.0; Jt = J + (m_l * r_true ** 2 if on else 0.0)
        i_ += h * (12.0 - R * i_ - Ko * w - Vb * math.tanh(i_ / 0.02)) / t['L']
        w += h * (Ko * eta * (i_ - I0 * math.tanh(w / 0.5) - cv * w) - tau_l) / Jt; tm += h
        if tm >= nxt - 1e-9:
            tl.append(round(tm, 4)); il.append(i_ + rng.normal(0, 0.015)); wl.append(w + rng.normal(0, 0.3)); nxt += 0.001
    T['motor_loadstep'] = (dict(time_s=np.array(tl), current_a=np.array(il), speed_rad_s=np.array(wl)),
                           dict(mode='open', step='release', load_mass_kg=m_l, drum_radius_m=DRUM_R, voltage_v=12.0))
    if outdir:
        for k, (cols, meta) in T.items():
            write_csv(os.path.join(outdir, f'{k}.csv'), cols, meta, comment=f'synthetic {k} (fit_motor.synth_bench seed {seed})')
    return T


def load_bench(d):
    T = {}
    for k in ('motor_encoder', 'motor_cs_cal', 'motor_locked', 'motor_noload', 'motor_pull', 'motor_spindown', 'motor_lstep',
              'motor_loadstep'):
        p = os.path.join(d, f'{k}.csv')
        if os.path.exists(p):
            T[k] = read_csv(p)
    for p in sorted(glob.glob(os.path.join(d, 'motor_loadstep_*.csv'))):      # repeats / closed loop: motor_loadstep_<x>.csv
        T[os.path.basename(p)[:-4]] = read_csv(p)
    return T


def _exp_rise(t, y, t0):
    """i(t) = A (1 - exp(-(t - t0)/tau)) for t >= t0: grid over tau, linear LS for A; LM polish; returns tau, sigma."""
    m = t >= t0; tt = t[m] - t0; yy = y[m]; best = None
    for tau in np.exp(np.linspace(np.log(2e-5), np.log(5e-3), 300)):
        e = 1 - np.exp(-tt / tau); A = float(e @ yy / (e @ e)); sse = float(np.sum((A * e - yy) ** 2))
        if best is None or sse < best[0]: best = (sse, tau, A)
    r = lmfit(lambda x, p: p[0] * (1 - np.exp(-x / p[1])), [best[2], best[1]], tt, yy)
    return float(r['p'][1]), float(r['se'][1]), float(r['p'][0])


def _onset(t, y, skip=0.3):
    """Rough load-step time when step_time_s is not given: steepest change of the 50-sample smoothed signal after the
    first `skip` s (motor start-up), minus 0.1 s (the dead-time scan of _step_tau then finds the true onset)."""
    k = 50; ys = np.convolve(y, np.ones(k) / k, mode='valid'); tc = t[k // 2: k // 2 + len(ys)]
    dy = np.abs(np.diff(ys)); ok = (tc[1:] > t[0] + skip) & (tc[1:] < t[-1] - 0.2)
    return float(tc[1:][ok][np.argmax(dy[ok])]) - 0.1


def _step_tau(t, y, t0, dmax=0.006):
    """First-order step response after t0: y = a + b (1 - exp(-(t - t0 - d)/tau)), dead time 0 <= d < dmax.
    Grid over (d, tau) + linear LS for (a, b); LM polish for the sigmas. Returns tau, se, t90 (from the onset t0 + d)."""
    pre = t < t0; post = (t >= t0) & (t <= t0 + 1.0 + dmax)
    a0 = float(np.mean(y[pre][-200:])) if pre.any() else float(y[0]); best = None
    for d in np.arange(0.0, dmax, 0.0005 if dmax <= 0.01 else 0.001):
        for tau in np.exp(np.linspace(np.log(2e-4), np.log(3.0), 200)):
            e = 1 - np.exp(-np.clip(t[post] - t0 - d, 0.0, None) / tau)
            A = np.c_[np.ones(post.sum()), e]; cc, *_ = np.linalg.lstsq(A, y[post], rcond=None); sse = float(np.sum((A @ cc - y[post]) ** 2))
            if best is None or sse < best[0]: best = (sse, d, tau, cc)
    _, d, tau, cc = best
    f = lambda x, p: p[0] + p[1] * (1 - np.exp(-np.clip(x - d, 0.0, None) / max(p[2], 1e-5)))
    r = lmfit(f, [cc[0], cc[1], tau], t[post] - t0, y[post])
    # type-B 1 %: CS/encoder filtering and the slack-string snap make the step not perfectly first-order
    return dict(tau=float(r['p'][2]), se=float(math.hypot(r['se'][2], 0.01 * r['p'][2])), dead=d, onset=t0 + d, t90=2.303 * float(r['p'][2]), a=a0, b=float(r['p'][1]))


def fit_bench(T, ratio_nominal=18.8, v_nom=12.0, wheel_J=1.45e-4, verbose=True):
    """Fit the bench tables. Returns {name: vs(value, sigma)} plus 'eta_vs_load' rows."""
    out = {}
    # ---- 1.1 encoder -> counts per wheel rev, gear ratio
    if 'motor_encoder' in T:
        c, m = T['motor_encoder']; ppr = m.get('hall_ppr', HALL_PPR) * m.get('quadrature', 4)
        r = linfit(np.c_[c['turns']], c['counts'])
        out['counts_per_rev'] = vs(r['p'][0], max(r['se'][0], 0.5 / max(c['turns'])), 'counts/rev')
        out['ratio'] = vs(r['p'][0] / ppr, out['counts_per_rev']['sigma'] / ppr, '', f'{ppr} counts per motor rev')
    N = out['ratio']['value'] if 'ratio' in out else ratio_nominal
    # ---- 1.2 current sense
    if 'motor_cs_cal' in T:
        c, m = T['motor_cs_cal']
        r = linfit(np.c_[c['duty'] * c['dmm_a'], np.ones(len(c['duty']))], c['cs_raw'])
        u = m.get('cs_units', 'adc_counts')
        dmm = float(m.get('dmm_rel_sigma', 0.008))             # multimeter gain accuracy (type B)
        out['cs_gain'] = vs(r['p'][0], math.hypot(r['se'][0], dmm * r['p'][0]),
                            f'{u} per A of motor current at duty 1 (high-side: reading = gain*duty*I + offset)')
        out['cs_offset'] = vs(r['p'][1], r['se'][1], u)
    # ---- 1.3 + 1.4 electrical: V = R I + Ko w + Vb sgn(I)   (locked rows w = 0)
    Vs, Is, ws = [], [], []
    if 'motor_locked' in T:
        c, _ = T['motor_locked']; Vs += list(c['voltage_v']); Is += list(c['current_a']); ws += [0.0] * len(c['voltage_v'])
    if 'motor_noload' in T:
        c, _ = T['motor_noload']; Vs += list(c['voltage_v']); Is += list(c['current_a']); ws += list(c['speed_rpm'] * RPM2RAD)
    Vs, Is, ws = map(np.asarray, (Vs, Is, ws))
    re = linfit(np.c_[Is, ws, np.sign(Is)], Vs)
    R, Ko, Vb = re['p']; covE = re['cov']
    out['R'] = vs(R, re['se'][0], 'ohm', 'winding + brushes + leads, at the bench temperature')
    out['Ko'] = vs(Ko, re['se'][1], 'N m/A = V s/rad at the output shaft')
    out['kt'] = vs(Ko / N, re['se'][1] / N, 'N m/A motor side')
    out['Vb'] = vs(Vb, re['se'][2], 'V', 'brush drop')
    out['elec_rms_v'] = float(np.sqrt(np.mean(re['resid'] ** 2)))
    # ---- 1.4 friction: |I| = I0 + cv |w|  (no-load rows)
    c, _ = T['motor_noload']; wn = np.abs(c['speed_rpm'] * RPM2RAD); In = np.abs(c['current_a'])
    rf = linfit(np.c_[np.ones(len(wn)), wn], In)
    I0, cv = rf['p']; covF = rf['cov']
    out['I0'] = vs(I0, rf['se'][0], 'A', 'Coulomb part of the no-load current')
    out['cv'] = vs(cv, rf['se'][1], 'A/(rad/s)', 'viscous part, per output rad/s')
    # ---- 1.5 pulley test: eta (stall rows: free intercept for stiction; lift rows: friction from the no-load fit)
    eta_rows = []
    if 'motor_pull' in T:
        c, m = T['motor_pull']; r_d = float(m.get('drum_radius_m', DRUM_R)); sr = float(m.get('drum_radius_sigma_m', 0.0002))
        sg = float(m.get('scale_gain_sigma', 0.01))
        mode = np.array(c['mode']); tau = np.asarray(c['scale_kg']) * G * r_d; I = np.asarray(c['current_a'])
        w = np.asarray(c['speed_rpm']) * RPM2RAD
        sys_rel = math.hypot(sg, sr / r_d)                     # scale gain and drum radius: common to every row
        st = mode == 'stall'
        if st.sum() >= 2:
            r = linfit(np.c_[I[st], -np.ones(st.sum())], tau[st])
            f = lambda p, Ko_=None: p[0] / Ko_
            mu, sd = propagate(lambda p, Ko_: p[0] / Ko_, r['p'], r['cov'], extra=dict(Ko_=(Ko, out['Ko']['sigma'])))
            out['eta_static'] = vs(mu[0], math.hypot(sd[0], mu[0] * sys_rel), '', 'from the stall rows (slope of torque vs current)')
            out['stiction_current'] = vs(r['p'][1] / r['p'][0], abs(r['p'][1] / r['p'][0]) * 0.3 + r['se'][1] / r['p'][0], 'A')
        lf = mode == 'lift'
        if lf.sum() >= 1:
            def eta_lift(p, Ko_, I0_, cv_):
                x = Ko_ * (I[lf] - I0_ - cv_ * w[lf])
                return float(tau[lf] @ x / (x @ x))
            # statistical part: refit with the row scatter (residual-based), plus Ko/I0/cv uncertainty by MC
            x = Ko * (I[lf] - I0 - cv * w[lf]); rr = linfit(np.c_[x], tau[lf])
            mu, sd = propagate(lambda p, Ko_, I0_, cv_: eta_lift(p, Ko_, I0_, cv_), np.zeros(0), np.zeros((0, 0)),
                               extra=dict(Ko_=(Ko, out['Ko']['sigma']), I0_=(I0, out['I0']['sigma']), cv_=(cv, out['cv']['sigma'])), n=2000)
            s_stat = rr['se'][0] if lf.sum() > 1 else 0.03 * mu[0]
            out['eta_dynamic'] = vs(mu[0], math.sqrt(sd[0] ** 2 + s_stat ** 2 + (mu[0] * sys_rel) ** 2), '',
                                    'from the lift rows (moving, the slope-climbing case)')
        for k in range(len(mode)):
            x = Ko * (I[k] - (I0 + cv * w[k] if mode[k] == 'lift' else 0.0))
            e = tau[k] / x if x > 0 else float('nan')
            eta_rows.append(dict(mode=str(mode[k]), torque_nm=round(float(tau[k]), 4), current_a=round(float(I[k]), 3),
                                 eta=round(float(e), 3)))
        out['eta_vs_load'] = eta_rows
        if lf.sum() >= 3:   # trend of eta with load (lift rows): eta(tau) = e0 + e1 tau
            ee = np.array([r_['eta'] for r_, mm in zip(eta_rows, mode) if mm == 'lift']); tt = tau[lf]
            rt = linfit(np.c_[np.ones(len(tt)), tt], ee)
            out['eta_slope_per_nm'] = vs(rt['p'][1], rt['se'][1], '1/(N m)', 'load dependence of eta (0 = constant)')
    eta = (out.get('eta_dynamic') or out.get('eta_static') or {'value': 0.6, 'sigma': 0.3})
    # ---- 1.6 spin-down: dw/dt = -a - b w  ->  J = Ko eta I0 / a
    if 'motor_spindown' in T:
        c, _ = T['motor_spindown']; t = c['time_s'] - c['time_s'][0]; w = c['speed_rad_s']
        keep = w > 0.05 * w.max()
        f = lambda x, p: np.maximum((p[0] + p[1] / p[2]) * np.exp(-p[2] * x) - p[1] / p[2], 0.0)
        r = lmfit(f, [w[0], w[0] / max(t[keep][-1], 0.1), 0.1], t[keep], w[keep], lower=[0, 1e-6, 1e-6])
        a = r['p'][1]
        mu, sd = propagate(lambda p, Ko_, e_, I0_: Ko_ * e_ * I0_ / p[1], r['p'], r['cov'],
                           extra=dict(Ko_=(Ko, out['Ko']['sigma']), e_=(eta['value'], eta['sigma']), I0_=(I0, out['I0']['sigma'])))
        out['J_out'] = vs(mu[0], sd[0], 'kg m^2', 'wheel + rotor reflected to the output shaft')
        out['rotor_inertia'] = vs((mu[0] - wheel_J) / N ** 2, sd[0] / N ** 2, 'kg m^2 at the motor shaft')
        out['spindown_decel'] = vs(a, r['se'][1], 'rad/s^2', 'Coulomb part')
    # ---- 1.7 inductance
    if 'motor_lstep' in T:
        c, m = T['motor_lstep']
        tau_e, s_tau, _ = _exp_rise(c['time_s'], c['current_a'], float(m.get('step_time_s', 0.0)))
        out['tau_e'] = vs(tau_e, s_tau, 's', 'L/R')
        out['L'] = vs(tau_e * R, math.hypot(s_tau * R, tau_e * out['R']['sigma']), 'H')
    # ---- 1.8 load step: response time of current and speed to a sudden load (vs the sim's effort_filter_s)
    LS = sorted(k for k in T if k.startswith('motor_loadstep'))
    if LS:
        opn = []
        for k in LS:
            c, m = T[k]; sfx = k[len('motor_loadstep'):]; mode = str(m.get('mode', 'open')).strip() or 'open'
            t = np.asarray(c['time_s']); y = np.asarray(c['current_a'])
            st = str(m.get('step_time_s', '')).strip()
            ts0, dmax = (float(st) - 0.05, 0.1) if st else (_onset(t, y), 0.2)     # a hand-noted step time is +-50 ms
            ri = _step_tau(t, y, ts0, dmax)
            out['loadstep_tau_current' + sfx] = vs(ri['tau'], ri['se'], 's', f"load -> current, {mode} loop; t90 {ri['t90'] * 1000:.0f} ms, onset {ri['onset']:.3f} s")
            if 'speed_rad_s' in c:
                rw = _step_tau(t, np.asarray(c['speed_rad_s']), ri['onset'], 0.006)
                out['loadstep_tau_speed' + sfx] = vs(rw['tau'], rw['se'], 's', 'load -> speed')
            if mode == 'open':
                # release (string cut): the inertia after the step is the bare wheel; lift_off: wheel + m r^2, but the snap
                # also costs ~m r^2 / (J + m r^2) of the speed at once, so the current first spikes (see PROCEDURES 1.8)
                mr2 = float(m.get('load_mass_kg', 0.0)) * float(m.get('drum_radius_m', DRUM_R)) ** 2
                opn.append((ri['tau'], ri['se'], mr2 if str(m.get('step', 'release')).strip() == 'lift_off' else 0.0))
        if len(opn) > 1:
            wv, ws = wmean(np.array([o[0] for o in opn]), np.array([o[1] for o in opn]))
            out['loadstep_tau_current'] = vs(wv, ws, 's', f'load -> current, open loop, mean of {len(opn)} steps')
        # prediction of the identified model (open loop): tau = J_total / (Ko eta (Ko / R + cv)), J incl. the mass
        if 'J_out' in out and opn:
            Jl = out['J_out']['value'] + opn[0][2]
            tm_ = Jl / (Ko * eta['value'] * (Ko / R + cv))
            out['loadstep_tau_model'] = vs(tm_, tm_ * math.hypot(out['J_out']['sigma'] / out['J_out']['value'], eta['sigma'] / eta['value']),
                                           's', 'identified model, same inertia (sim effort_filter_s is 0.3 s on top of this)')
    # ---- derived at v_nom (no driver): no-load speed, stall torque and current
    def derived(p, e_):
        R_, Ko_, Vb_, I0_, cv_ = p
        return [(v_nom - Vb_ - R_ * I0_) / (Ko_ + R_ * cv_), Ko_ * e_ * ((v_nom - Vb_) / R_ - I0_), (v_nom - Vb_) / R_]
    P = np.r_[re['p'], rf['p']]; C = np.zeros((5, 5)); C[:3, :3] = covE; C[3:, 3:] = covF
    mu, sd = propagate(derived, P, C, extra=dict(e_=(eta['value'], eta['sigma'])))
    out['w0_vnom'] = vs(mu[0], sd[0], 'rad/s', f'no-load speed at {v_nom} V ({mu[0] / RPM2RAD:.0f} rpm)')
    out['tau_stall_vnom'] = vs(mu[1], sd[1], 'N m', f'stall torque at {v_nom} V (do NOT measure directly)')
    out['I_stall_vnom'] = vs(mu[2], sd[2], 'A')
    out['_eta_used'] = eta
    if verbose:
        from sysid_core import report
        report('drive motor bench fit', {k: v for k, v in out.items() if isinstance(v, dict) and 'value' in v and not k.startswith('_')})
        for r_ in eta_rows: print('   eta row', r_)
    return out


def variant_from_fit(o, v_nom=12.0, tag='bench'):
    """bench_fit variant (motor_model.py direct form; the extra keys are opt-in in motor_model.py)."""
    e = o['_eta_used']
    v = dict(v_nom=v_nom, ratio=round(o['ratio']['value'], 3) if 'ratio' in o else 18.8,
             resistance_ohm=round(o['R']['value'], 4), kt_nm_per_a=round(o['kt']['value'], 6),
             no_load_current_a=round(o['I0']['value'], 4), efficiency=round(e['value'], 4),
             viscous_current_a_per_rad_s=round(o['cv']['value'], 6), brush_drop_v=round(o['Vb']['value'], 4))
    if 'rotor_inertia' in o and o['rotor_inertia']['value'] > 0: v['rotor_inertia'] = float(f"{o['rotor_inertia']['value']:.3e}")
    if 'tau_e' in o: v['electrical_time_constant_s'] = float(f"{o['tau_e']['value']:.3e}")
    v['uncalibrated'] = tag
    v['source'] = ('JGB37-520 12V 330rpm encoder, sysid bench fit: ' +
                   ', '.join(f'{k} {fmt(o[k]["value"], o[k]["sigma"])}' for k in ('R', 'kt', 'I0', 'Vb') if k in o) +
                   f', eta {fmt(e["value"], e["sigma"])}')
    return v


def _flow(v):
    def f(x):
        if isinstance(x, str): return '"' + x.replace('"', "'") + '"'
        return repr(x) if isinstance(x, float) else str(x)
    return '{' + ', '.join(f'{k}: {f(x)}' for k, x in v.items()) + '}'


def write_variant(yaml_path, v, name='bench_fit', activate=False):
    """Insert or replace `  <name>: {...}` under `variants:` of motor_model.yaml (text edit: comments and every other
    variant stay as they are). activate=True also sets `variant: <name>` (the default variant otherwise unchanged)."""
    lines = open(yaml_path).read().split('\n')
    new = f'  {name}: {_flow(v)}'
    idx = next((k for k, l in enumerate(lines) if l.startswith(f'  {name}:')), None)
    if idx is not None:
        lines[idx] = new
    else:
        vi = next(k for k, l in enumerate(lines) if l.startswith('variants:'))
        k = vi + 1
        while k < len(lines) and (lines[k].startswith('  ') or lines[k].strip() == '' and k + 1 < len(lines) and lines[k + 1].startswith('  ')):
            k += 1
        while lines[k - 1].strip() == '' or lines[k - 1].lstrip().startswith('#'):
            k -= 1
        lines.insert(k, new)
    if activate:
        for k, l in enumerate(lines):
            if l.startswith('  variant:'):
                lines[k] = f'  variant: {name}              # set by fit_motor.py --activate (was: {l.split(":", 1)[1].split("#")[0].strip()})'
                break
    open(yaml_path, 'w').write('\n'.join(lines))


def hardware_handoff(o):
    """Values for masqiller_bringup/config/hardware.yaml (real robot; printed, not written)."""
    s = ['# masqiller_bringup/config/hardware.yaml, joints.wheel (from the bench fit):']
    if 'counts_per_rev' in o:
        cur = '?'
        try:
            import re as _re
            hw = open(os.path.expanduser('~/ros2_ws/src/masqiller_bringup/config/hardware.yaml')).read()
            mm = _re.search(r'^\s*wheel:\s*\n(?:.*\n)*?\s*scale:\s*([0-9.]+)', hw, _re.M); cur = mm.group(1) if mm else '?'
        except OSError:
            pass
        s.append(f"#   scale: {o['counts_per_rev']['value'] / (2 * math.pi):.4f}   # counts per rad = {o['counts_per_rev']['value']:.1f} counts/rev / 2 pi (hardware.yaml now: {cur})")
    e = o['_eta_used']
    s.append(f"#   effort_scale: {o['Ko']['value'] * e['value'] / 1000:.6f}   # N m per mA above the friction current {o['I0']['value'] * 1000:.0f} mA (Ko eta / 1000)")
    if 'cs_gain' in o:
        s.append(f"# firmware current sense: I_motor [A] = (raw - {o['cs_offset']['value']:.1f}) / ({o['cs_gain']['value']:.2f} * duty)")
    return '\n'.join(s)


ROBOT_MASS_KG = 15.587   # URDF + electronics, large 5000 mAh pack (was 15.4 with the 2200 mAh pack)


def max_slope_deg(o_or_var, mass=ROBOT_MASS_KG, r=0.040, v_batt=12.0, r_drv=0.05, drop=0.0, ilim=12.0):
    """Hand value: steepest slope the four motors can hold (stall torque at the battery voltage, VNH5019 defaults)."""
    if 'R' in o_or_var:
        R = o_or_var['R']['value']; Ko = o_or_var['Ko']['value']; I0 = o_or_var['I0']['value']; eta = o_or_var['_eta_used']['value']
        vb = o_or_var['Vb']['value']
    else:
        sys.path.insert(0, os.path.expanduser('~/ros2_ws/src/swerve_sim_env/scripts/roboterrain'))
        from motor_model import motor_constants
        Nn, R, kt, I0, eta, _ = motor_constants(o_or_var); Ko = kt * Nn; vb = float(o_or_var.get('brush_drop_v', 0.0))
    i = min((v_batt - drop - vb) / (R + r_drv), ilim)
    ts = Ko * eta * (i - I0)
    return math.degrees(math.asin(min(1.0, 4 * ts / (mass * G * r)))), ts


def selftest_bench(n_mc=200, outdir=None, verbose=True):
    """Synthetic bench day with truth TRUTH_330; one detailed fit (seed 0) and a Monte-Carlo coverage check."""
    t = TRUTH_330; c = truth_constants(t)
    truth = dict(ratio=t['ratio'], R=t['R'], Ko=c['Ko'], Vb=t['Vb'], I0=t['I0'], cv=t['cv'], eta_dynamic=t['eta'],
                 eta_static=t['eta'], J_out=c['J'], L=t['L'], cs_gain=t['cs_gain'],
                 loadstep_tau_current=c['J'] / (c['Ko'] * t['eta'] * (c['Ko'] / t['R'] + t['cv'])))
    T = synth_bench(t, seed=0, outdir=outdir)
    o = fit_bench(T, verbose=verbose)
    rows = []
    for k, tv in truth.items():
        e, s = o[k]['value'], o[k]['sigma']
        rows.append(dict(param=k, truth=tv, est=e, sigma=s, z=(e - tv) / s))
    ests = {k: [] for k in truth}; sigs = {k: [] for k in truth}
    for sd in range(1, n_mc + 1):
        oo = fit_bench(synth_bench(t, seed=sd), verbose=False)
        for k in truth:
            ests[k].append(oo[k]['value']); sigs[k].append(oo[k]['sigma'])
    for r_ in rows:
        r_['cov1'], r_['cov2'] = coverage(truth[r_['param']], ests[r_['param']], sigs[r_['param']])
    ok = all(abs(r_['z']) <= 2.5 for r_ in rows) and all(r_['cov2'] >= 0.85 for r_ in rows)
    if verbose:
        print(f'\nparam          truth        estimate (seed 0)      z     MC coverage 1s/2s ({n_mc} bench days)')
        for r_ in rows:
            print(f"{r_['param']:12s} {r_['truth']:10.5g}  {fmt(r_['est'], r_['sigma']):>22s} {r_['z']:6.2f}   {r_['cov1']:.2f} / {r_['cov2']:.2f}")
    v = variant_from_fit(o, tag='synthetic selftest (truth eta 0.45)')
    return dict(ok=ok, rows=rows, fit=o, variant=v)


if __name__ == '__main__':
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('csv', nargs='?'); ap.add_argument('--ratio', type=float, default=18.8)
    ap.add_argument('--v-nom', type=float, default=12.0); ap.add_argument('--wheel-inertia', type=float, default=1e-5)
    ap.add_argument('--ambient', type=float, default=None); ap.add_argument('--selftest', action='store_true')
    ap.add_argument('--bench', metavar='DIR', help='folder with the bench-table CSVs (PROCEDURES.md 1.1-1.7)')
    ap.add_argument('--selftest-bench', action='store_true', help='synthetic bench day + Monte-Carlo coverage')
    ap.add_argument('--mc', type=int, default=200)
    ap.add_argument('--write', metavar='YAML', help='insert/replace the bench_fit variant in this motor_model.yaml')
    ap.add_argument('--activate', action='store_true', help='with --write: also set variant: bench_fit')
    ap.add_argument('--name', default='bench_fit', help='variant name to write (default bench_fit)')
    ap.add_argument('--tag', default='bench', help='uncalibrated: tag, e.g. "bench 2026-12-20, corner FL"')
    a = ap.parse_args()
    if a.selftest_bench:
        r = selftest_bench(a.mc)
        save_result('motor_selftest', dict(rows=r['rows'], variant=r['variant']))
        print('\n  ' + a.name + ': ' + _flow(r['variant']))
        print('SELFTEST-BENCH', 'PASS' if r['ok'] else 'FAIL')
        sys.exit(0 if r['ok'] else 1)
    if a.bench:
        o = fit_bench(load_bench(a.bench), a.ratio, a.v_nom)
        v = variant_from_fit(o, a.v_nom, a.tag)
        save_result('motor_fit', dict(fit=o, variant=v))
        print('\n# motor_model.yaml variant (fit_motor.py --write <yaml> [--activate] inserts it):')
        print(f'  {a.name}: {_flow(v)}')
        print(hardware_handoff(o))
        ms, ts = max_slope_deg(o)
        print(f'# hand check: 4-wheel stall holds {ms:.1f} deg (stall {ts:.3f} N m per wheel at 12.0 V, VNH5019, {ROBOT_MASS_KG} kg)')
        if a.write:
            write_variant(a.write, v, a.name, a.activate); print(f'written to {a.write} (variant {a.name}{", active" if a.activate else ""})')
        sys.exit(0)
    if a.selftest or not a.csv:
        sys.exit(0 if selftest() else 1)
    o = fit(load(a.csv), a.ratio, a.v_nom, a.wheel_inertia, a.ambient)
    print('\n# paste under `variants:` in config/masqiller_models/motor_model.yaml, then set variant: bench_fit')
    print(yaml_block(o, a.ratio, a.v_nom))
