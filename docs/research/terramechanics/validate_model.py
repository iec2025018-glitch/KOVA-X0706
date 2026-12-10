#!/usr/bin/env python3
"""Validate terramechanics.py against published small-wheel test data; calibrate a Toyoura-sand parameter set.

Data (digitised by reading the published figures / tables; reading error ~ +-0.02 slip, +-0.2 N):
  [S10] M. Sutoh, J. Yusa, K. Nagatani, K. Yoshida, "Traveling performance evaluation for planetary rovers on weak
        soil", i-SAIRAS 2010 (Tohoku Univ.). Two-wheeled testbed, 6 kg (29.4 N per wheel), Toyoura sand
        (rho 1.49 g/cm3), v = 2 cm/s, slope-climbing tests 0..20 deg; the slip ratio s = 1 - v / v_d measured on each
        slope; DP per wheel = (m g / 2) sin(theta) (their eq. 10). Wheels with parallel lugs (h = 5 / 9 / 15 mm for
        D = 116 / 202 / 327 mm). Figs. 3 (b = 100 mm, three diameters) and 4 (D = 202 mm, three widths).
  [A23] A. Abubakar, R. Alhammadi, Y. Zweiri, L. Seneviratne, "Advance simulation method for wheel-terrain
        interactions of space rovers: a case study on the UAE Rashid rover", arXiv:2308.12431 (2023). Single-wheel
        rig, D = 0.1 m, 12 grousers 10 mm, lunar regolith simulant, W ~ 62 N. Table III: DP and sinkage at slip
        0 / 0.25 / 0.5 / 0.75 (their eq. 4: s = (omega R - V) / V). Width printed as 0.0075 m (taken as 0.075 m).

Method:
  1. "blind": the literature library sets (Wong 2008 Table 2.3 dry sand) for the S10 wheels.
  2. "calibrated": grid search of (phi, K, kphi scale, n) on the D = 116 mm / b = 100 mm wheel ONLY (the wheel
     closest in size to masqiller's D = 80 mm), then prediction of the other four S10 wheels (out of sample).
  3. slip-sinkage n1: fitted to the A23 sinkage-vs-slip shape z(s)/z(s_ref) with the calibrated soil.
Lugs: modelled with the equivalent radius r_eq = r_rim + h/2 (lug half height).
Outputs: validation.json, fig_dp_slip.png, fig_sinkage_slip.png, fig_masqiller_soils.png (this directory).
"""
import json
import math
import os
import sys
from dataclasses import replace
from multiprocessing import Pool

import numpy as np

sys.path.insert(0, os.path.expanduser('~/ros2_ws/src/swerve_sim_env/scripts/roboterrain'))
import terramechanics as tm  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
W_S10 = 3.0 * tm.G          # 29.4 N per wheel (paper: 6 kg testbed, F = m g / 2 sin theta)

# S10: (D mm, b mm, lug h mm) -> [(slope deg, slip)]
S10 = {
    (116, 100, 5): [(0, 0.07), (4, 0.21), (6, 0.31), (8, 0.47), (10, 0.62), (12, 0.74)],
    (202, 100, 9): [(0, 0.04), (4, 0.06), (8, 0.10), (10, 0.18), (12, 0.23), (14, 0.32), (16, 0.50), (18, 0.60),
                    (20, 0.74)],
    (327, 100, 15): [(0, 0.02), (4, 0.03), (8, 0.05), (10, 0.06), (14, 0.08), (16, 0.16), (18, 0.22), (20, 0.33)],
    (202, 50, 9): [(0, 0.03), (5, 0.07), (7, 0.11), (8, 0.16), (10, 0.18), (12, 0.33), (14, 0.48), (16, 0.69)],
    (202, 150, 9): [(0, 0.03), (6, 0.04), (10, 0.07), (12, 0.18), (14, 0.25), (16, 0.43), (18, 0.50), (20, 0.57)],
}
CAL_KEY = (116, 100, 5)
# A23 Table III: slip (their definition), DP N, sinkage m, normal force N
A23 = [(0.0, 5.2, 0.0100, 62.0), (0.25, 10.10, 0.0158, 62.3), (0.5, 16.77, 0.0169, 62.1), (0.75, 24.1, 0.0192, 62.1)]

SLIPS = np.array([0.0, 0.03, 0.06, 0.1, 0.15, 0.2, 0.25, 0.3, 0.4, 0.5, 0.6, 0.7, 0.8, 0.9])


def wheel_of(key):
    D, b, h = key
    return tm.Wheel(r=D / 2000.0 + h / 2000.0, b=b / 1000.0)   # r_rim + h/2 (h in mm)


def slope_dp(theta_deg):
    return W_S10 * math.sin(math.radians(theta_deg))


def pred_slip(soil, key):
    """Model slip for each S10 slope point: DP(s; W cos theta) = W sin theta (interpolated on SLIPS)."""
    wh = wheel_of(key)
    out = []
    for th, _ in S10[key]:
        Wn = W_S10 * math.cos(math.radians(th))
        dp = np.array([tm.solve(Wn, float(s), soil, wh).DP for s in SLIPS])
        target = slope_dp(th)
        out.append(slip_at(dp, target))
    return np.array(out)


def slip_at(dp, target):
    """first slip where the (monotone part of) DP curve reaches target; 1.0 if never (= stuck)."""
    for i in range(len(SLIPS) - 1):
        a, b = dp[i] - target, dp[i + 1] - target
        if a <= 0 <= b:
            return float(SLIPS[i] + (SLIPS[i + 1] - SLIPS[i]) * (-a) / (b - a + 1e-12))
    return 0.0 if dp[0] >= target else 1.0


def dp_curve(soil, key, Wn=W_S10):
    wh = wheel_of(key)
    return np.array([tm.solve(Wn, float(s), soil, wh).DP for s in SLIPS])


def base_soil():
    return replace(tm.SOILS['loose_sand'], n1=0.0, mp_alpha=0.0, c=0.0, name='toyoura_cal', form='bekker')


def pred_slip_fast(soil, key):
    """pred_slip with the DP curve evaluated at two loads (W, W cos 20 deg) and interpolated in load."""
    wh = wheel_of(key)
    W0, W1 = W_S10, W_S10 * math.cos(math.radians(20.0))
    d0 = np.array([tm.solve(W0, float(s), soil, wh).DP for s in SLIPS])
    d1 = np.array([tm.solve(W1, float(s), soil, wh).DP for s in SLIPS])
    out = []
    for th, _ in S10[key]:
        Wn = W_S10 * math.cos(math.radians(th))
        t = (W0 - Wn) / (W0 - W1)
        out.append(slip_at((1 - t) * d0 + t * d1, slope_dp(th)))
    return np.array(out)


D_REF, BL_REF = 0.2, 0.1 * 0.05      # normalisation of k^ so that k is comparable across m (MG&S forms)


def make_soil(form, phi, K, k, n, m=0.0):
    if form == 'mgs2011':  # p = k^ z^n D^m, k^ = k kphi_LLL D_REF^-m
        return replace(base_soil(), form='mgs2011', phi_deg=phi, K=K, k_hat=1528.43e3 * k * D_REF ** (-m), m_hat=m, n=n)
    if form == 'mgs2013':  # p = k^ z^n (b l)^m
        return replace(base_soil(), form='mgs2013', phi_deg=phi, K=K, k_hat=1528.43e3 * k * BL_REF ** (-m), m_hat=m, n=n)
    if form == 'reece':   # p = gamma b k'phi (z/b)^n, gamma of Toyoura sand at 1.49 g/cm3
        return replace(base_soil(), form='reece', phi_deg=phi, K=K, kphi_r=k, kc_r=0.0, n=n, gamma=1490 * tm.G)
    return replace(base_soil(), phi_deg=phi, K=K, kphi=1528.43e3 * k, kc=0.0, n=n)


def cost(args):
    """per-wheel sum of squared slip errors for one parameter set (all S10 wheels)."""
    form, params = args
    so = make_soil(form, *params)  # (phi, K, k, n[, m])
    sse = []
    for key in S10:
        meas = np.array([s for _, s in S10[key]])
        sse.append(float(np.sum((pred_slip_fast(so, key) - meas) ** 2)))
    return np.array(sse), args


T_AVAIL = 0.108      # N m: JGB37-520 12 V 330 rpm stall torque through the VNH5019 (motor_model.yaml, coordinator)


def wheel_metrics(soil, wh, W):
    """sinkage, torque and pull of one wheel; motor-limited pull: DP at the slip where T(s) = T_AVAIL."""
    ss = np.array([0.0, 0.05, 0.1, 0.15, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7, 0.8, 0.9])
    q = [tm.solve(W, float(s), soil, wh) for s in ss]
    T = np.array([x.T for x in q])
    DP = np.array([x.DP for x in q])
    if T[0] >= T_AVAIL:
        s_m, dp_m = 0.0, None        # the motor stalls before the wheel turns at zero slip
    else:
        i = int(np.argmax(T >= T_AVAIL)) if (T >= T_AVAIL).any() else len(ss) - 1
        if T[i] >= T_AVAIL and i > 0:
            t = (T_AVAIL - T[i - 1]) / (T[i] - T[i - 1])
            s_m, dp_m = ss[i - 1] + t * (ss[i] - ss[i - 1]), DP[i - 1] + t * (DP[i] - DP[i - 1])
        else:
            s_m, dp_m = ss[-1], DP[-1]
    return dict(z_rest_mm=1e3 * tm.static_sinkage(W, soil, wh), z_s02_mm=1e3 * q[4].z, buried=not q[4].ok,
                T0_Nm=T[0], T02_Nm=T[4], R0_over_W=(T[0] / wh.r - DP[0]) / W, DP02_over_W=DP[4] / W,
                DPmax_over_W=float(DP.max() / W), s_motor=float(s_m),
                DP_motor_over_W=None if dp_m is None else float(dp_m / W))


def masqiller_band(fits):
    """masqiller wheel (D 80, b 30, smooth) in Toyoura-like loose sand with each fitted pressure-sinkage form."""
    wh, W = tm.Wheel(), tm.masqiller_load()
    out = {}
    for form, f in fits.items():
        so = make_soil(form, *f['joint']['params'])
        out[form] = dict(params=f['joint']['params'], loo=f['loo_rmse_all'], **wheel_metrics(so, wh, W))
        print(f'D80 band [{form}]: ' + ', '.join(f'{k} {v:.3f}' if isinstance(v, float) else f'{k} {v}'
                                                for k, v in out[form].items() if k != 'params'))
    return out


def main():
    res = {'data_sources': {'S10': 'Sutoh et al., i-SAIRAS 2010', 'A23': 'Abubakar et al., arXiv:2308.12431'}}
    # ---------------------------------------------------------------- 1. blind
    blind = {}
    for nm in ('dry_sand', 'loose_sand'):
        so = replace(tm.SOILS[nm], n1=0.0, mp_alpha=0.0)
        e = {}
        for key in S10:
            meas = np.array([s for _, s in S10[key]])
            e[str(key)] = float(np.sqrt(np.mean((pred_slip(so, key) - meas) ** 2)))
        blind[nm] = e
    res['blind_rmse_slip'] = blind
    print('blind RMSE (slip):', json.dumps(blind, indent=1))
    # ---------------------------------------------------------------- 2. calibrate: joint fit + leave-one-wheel-out
    grids = {'bekker': [(phi, K, ks, n) for phi in (30, 33, 36, 39, 42) for K in (0.002, 0.004, 0.007, 0.012, 0.02, 0.03)
                        for ks in np.geomspace(0.05, 50, 13) for n in (0.5, 0.7, 0.9, 1.1, 1.3, 1.5)],
             'reece': [(phi, K, kr, n) for phi in (30, 33, 36, 39, 42) for K in (0.002, 0.004, 0.007, 0.012, 0.02, 0.03)
                       for kr in np.geomspace(20, 20000, 13) for n in (0.5, 0.7, 0.9, 1.1, 1.3, 1.5)],
             'mgs2011': [(phi, K, ks, n, m) for phi in (36, 39, 42) for K in (0.004, 0.007, 0.012)
                         for ks in np.geomspace(0.05, 50, 13) for n in (0.5, 0.7, 0.9, 1.1)
                         for m in (-1.5, -1.0, -0.5, 0.0, 0.5, 1.0)],
             'mgs2013': [(phi, K, ks, n, m) for phi in (36, 39, 42) for K in (0.004, 0.007, 0.012)
                         for ks in np.geomspace(0.05, 50, 13) for n in (0.5, 0.7, 0.9, 1.1)
                         for m in (-0.75, -0.5, -0.25, 0.0, 0.25, 0.5)]}
    keys = list(S10)
    npts = np.array([len(S10[k]) for k in keys])
    fits = {}
    if os.environ.get('REUSE'):       # reuse the grid search of the last run (validation.json), redo the rest
        fits = json.load(open(os.path.join(HERE, 'validation.json')))['fits']
        grids = {}
    for form, grid in grids.items():
        with Pool(6) as p:
            costs = p.map(cost, [(form, g) for g in grid], chunksize=10)
        S = np.array([c for c, _ in costs])            # (combos, wheels)
        P = [a[1] for _, a in costs]
        jbest = int(np.argmin(S.sum(1)))
        joint = dict(params=[float(x) for x in P[jbest]], rmse_all=float(math.sqrt(S[jbest].sum() / npts.sum())),
                     rmse_per_wheel={str(k): float(math.sqrt(S[jbest, i] / npts[i])) for i, k in enumerate(keys)})
        loo = {}
        for i, k in enumerate(keys):
            mask = np.ones(len(keys), bool)
            mask[i] = False
            b = int(np.argmin(S[:, mask].sum(1)))
            loo[str(k)] = dict(rmse_slip=float(math.sqrt(S[b, i] / npts[i])), params=[float(x) for x in P[b]])
        loo_all = float(math.sqrt(sum(loo[str(k)]['rmse_slip'] ** 2 * npts[i] for i, k in enumerate(keys)) / npts.sum()))
        # calibration on the small wheel only, then predict the rest
        bs = int(np.argmin(S[:, 0]))
        small = dict(params=[float(x) for x in P[bs]],
                     rmse_per_wheel={str(k): float(math.sqrt(S[bs, i] / npts[i])) for i, k in enumerate(keys)})
        fits[form] = dict(joint=joint, loo=loo, loo_rmse_all=loo_all, small_only=small)
        print(f'[{form}] joint {joint}\n   LOO rmse all {loo_all:.3f}: ' +
              ', '.join(f"{k}: {v['rmse_slip']:.3f}" for k, v in loo.items()) +
              f"\n   D116-only fit {small['params']}: " + ', '.join(f'{k}: {v:.3f}' for k, v in small['rmse_per_wheel'].items()))
    res['fits'] = fits
    # the form with the lowest leave-one-wheel-out error is used (mgs2011 in the 2026-12-11 run: the small-wheel
    # diameter-dependent pressure-sinkage of Meirion-Griffith & Spenko 2011); the other forms give the band
    res['best_loo_form'] = min(fits, key=lambda f: fits[f]['loo_rmse_all'])
    form = res['best_loo_form']
    res['chosen_form'] = form
    phi, K, kk, n = fits[form]['joint']['params'][:4]
    cal = make_soil(form, *fits[form]['joint']['params'])
    res['masqiller_band'] = masqiller_band(fits)
    best_e = fits[form]['joint']['rmse_all']
    print(f'chosen form {form}: phi {phi} K {K} k {kk:.4g} n {n}  (joint rmse {best_e:.3f})')
    # ---------------------------------------------------------------- 3. n1 from A23 sinkage shape
    whA = tm.Wheel(r=0.05 + 0.005, b=0.075)
    sA = np.array([q[0] / (1 + q[0]) for q in A23])     # their s=(wR-V)/V -> standard 1 - V/(wR)
    zA = np.array([q[2] for q in A23])
    WA = float(np.mean([q[3] for q in A23]))
    best_n1 = None
    for n1 in np.arange(0.0, 1.51, 0.05):
        so = replace(cal, n1=float(n1))
        zm = np.array([tm.solve(WA, float(s), so, whA).z for s in sA])
        # shape only (soil differs): compare z(s)/z(s=0.2) for the three driven points
        e = float(np.sqrt(np.mean((zm[1:] / zm[1] - zA[1:] / zA[1]) ** 2)))
        if best_n1 is None or e < best_n1[1]:
            best_n1 = (float(n1), e, zm.tolist())
    print(f'n1 fit (A23 sinkage shape): n1 {best_n1[0]:.2f}, rmse of ratio {best_n1[1]:.3f}, z model {best_n1[2]}')
    cal = replace(cal, n1=best_n1[0])
    res['calibrated'] = dict(form=form, phi_deg=phi, K=K, kphi=cal.kphi, kphi_r=cal.kphi_r, gamma=cal.gamma, kc=0.0,
                             k_hat=cal.k_hat, m_hat=cal.m_hat, n=n, c=0.0, n1=best_n1[0], c1=cal.c1, c2=cal.c2, rmse_slip_joint=best_e)
    res['A23_sinkage'] = dict(slip_std=sA.tolist(), z_meas=zA.tolist(), z_model=best_n1[2],
                              rmse_ratio=best_n1[1], note='shape only: z(s)/z(s=0.2); soil differs (lunar simulant)')
    # ---------------------------------------------------------------- 4. out-of-sample errors
    oos = {}
    pred_all = {}
    for key in S10:
        meas = np.array([s for _, s in S10[key]])
        pred = pred_slip(replace(cal, n1=0.0), key)  # joint-fit parameters (in-sample)
        pred_n1 = pred_slip(cal, key)
        dps = np.array([slope_dp(t) for t, _ in S10[key]])
        oos[str(key)] = dict(rmse_slip=float(np.sqrt(np.mean((pred - meas) ** 2))),
                             rmse_slip_with_n1=float(np.sqrt(np.mean((pred_n1 - meas) ** 2))),
                             mae_slip=float(np.mean(np.abs(pred - meas))), n=len(meas))
        pred_all[key] = (dps, meas, pred, pred_n1)
    res['calibrated_errors'] = oos
    print('calibrated errors:', json.dumps(oos, indent=1))
    # DP error at measured slip for the calibration wheel (N)
    dpm = []
    for (th, s) in S10[CAL_KEY]:
        Wn = W_S10 * math.cos(math.radians(th))
        dpm.append(tm.solve(Wn, s, replace(cal, n1=0.0), wheel_of(CAL_KEY)).DP - slope_dp(th))
    res['D116_dp_error_N'] = dict(rmse=float(np.sqrt(np.mean(np.square(dpm)))), per_point=[round(x, 2) for x in dpm])
    json.dump(res, open(os.path.join(HERE, 'validation.json'), 'w'), indent=1)
    # ---------------------------------------------------------------- plots
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    cols = {(116, 100, 5): '#1f77b4', (202, 100, 9): '#d62728', (327, 100, 15): '#2ca02c',
            (202, 50, 9): '#9467bd', (202, 150, 9): '#ff7f0e'}
    fig, ax = plt.subplots(1, 2, figsize=(12, 4.8))
    for key, (dps, meas, pred, _) in pred_all.items():
        D, b, h = key
        lab = f'D{D} b{b}'
        a = ax[0] if b == 100 else ax[1]
        a.plot(dps, meas, 'o', color=cols[key], label=f'{lab} measured [S10]')
        Wn = W_S10
        dp = dp_curve(replace(cal, n1=0.0), key, Wn)
        a.plot(dp, SLIPS, '-', color=cols[key], label=f'{lab} model ({res["chosen_form"]} joint fit)')
        dpb = dp_curve(replace(tm.SOILS['dry_sand'], n1=0.0, mp_alpha=0.0), key, Wn)
        a.plot(dpb, SLIPS, ':', color=cols[key], alpha=0.7, label=f'{lab} model (blind, Wong dry sand)')
    for a, t in zip(ax, ('b = 100 mm, three diameters', 'D = 202 mm, three widths (b 100 in left panel)')):
        a.set_xlabel('drawbar pull per wheel (N)  [slope tests: (m g/2) sin theta]')
        a.set_ylabel('slip ratio s')
        a.set_xlim(-12, 12)
        a.set_ylim(0, 1)
        a.grid(alpha=0.3)
        a.set_title(t, fontsize=10)
        a.legend(fontsize=6.5, loc='upper left')
    fig.suptitle('Wong-Reece model vs Sutoh et al. 2010 (Toyoura sand, 29.4 N/wheel); joint fit on all 5 wheels (LOO errors in validation.json)',
                 fontsize=10)
    fig.tight_layout()
    fig.savefig(os.path.join(HERE, 'fig_dp_slip.png'), dpi=130)
    # sinkage vs slip
    fig, ax = plt.subplots(figsize=(6, 4.2))
    ax.plot(sA, zA * 1e3, 'ks', label='A23 measured (Rashid wheel, lunar simulant)')
    ss = np.linspace(0, 0.9, 19)
    for n1, sty in ((0.0, ':'), (best_n1[0], '-')):
        so = replace(cal, n1=n1)
        zm = np.array([tm.solve(WA, float(s), so, whA).z for s in ss])
        scale = zA[1] / tm.solve(WA, float(sA[1]), so, whA).z
        ax.plot(ss, zm * 1e3 * scale, sty, label=f'model n1={n1:.2f} (scaled to z(0.2))')
    wm = tm.Wheel()
    for nm, sty in (('loose_sand', 'C3-'),):
        so = replace(cal, n1=best_n1[0])
        zm = np.array([tm.solve(tm.masqiller_load(), float(s), so, wm).z for s in ss])
        ax.plot(ss, zm * 1e3, sty, label='masqiller wheel, calibrated loose sand (absolute)')
    ax.set_xlabel('slip ratio s (standard definition)')
    ax.set_ylabel('sinkage (mm)')
    ax.grid(alpha=0.3)
    ax.legend(fontsize=7)
    ax.set_title('slip-sinkage', fontsize=10)
    fig.tight_layout()
    fig.savefig(os.path.join(HERE, 'fig_sinkage_slip.png'), dpi=130)
    print('wrote', HERE)
    return res


if __name__ == '__main__':
    main()
