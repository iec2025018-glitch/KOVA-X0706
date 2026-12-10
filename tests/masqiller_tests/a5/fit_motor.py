#!/usr/bin/env python3
"""A5: fit the brushed DC gear-motor model (motor_model.py) to bench data for ONE wheel corner.

Usage
  python3 fit_motor.py bench.csv --ratio 30 [--v-nom 12] [--wheel-inertia 1e-5] [--ambient 25]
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
import argparse, csv, math, sys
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


if __name__ == '__main__':
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('csv', nargs='?'); ap.add_argument('--ratio', type=float, default=30.0)
    ap.add_argument('--v-nom', type=float, default=12.0); ap.add_argument('--wheel-inertia', type=float, default=1e-5)
    ap.add_argument('--ambient', type=float, default=None); ap.add_argument('--selftest', action='store_true')
    a = ap.parse_args()
    if a.selftest or not a.csv:
        sys.exit(0 if selftest() else 1)
    o = fit(load(a.csv), a.ratio, a.v_nom, a.wheel_inertia, a.ambient)
    print('\n# paste under `variants:` in config/masqiller_models/motor_model.yaml, then set variant: bench_fit')
    print(yaml_block(o, a.ratio, a.v_nom))
