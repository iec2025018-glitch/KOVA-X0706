"""Static load-balancing / leaning analysis for masqiller (extends RQ1 with per-corner lifts). numpy only.

Policies compared (all keep the lowest corner at lift 0, the lowest-CoG choice; see check_heave()):
  off      all lifts 0 (the RQ1 baseline)
  level    what corner_leveler does today: tilt the lift plane until the body is level in the world, or the
           lifts saturate (0 .. 80 mm)
  optimal  lift plane (roll lean, pitch lean, twist) chosen by search to maximise the minimum tip margin,
           ties broken by the minimum wheel load
Outputs: lb_results.json and figures fig_*.png in this folder.
"""
import json
import math
import os
import sys
import time

import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from lb_model import LBModel, LIFT_MAX, DIAG, G, tip_slope  # noqa: E402

plt.rcParams['text.parse_math'] = False
H = os.path.dirname(os.path.abspath(__file__))
M = LBModel()
W_ALL = [-0.120, -0.060, 0.0, 0.054, 0.108]
MARGIN = 10.0                                           # deg reserve, as RQ1 (guard warns at 15, stops at 5)
MU = {'granite': 0.85, 'asphalt': 0.80, 'packed dirt': 0.60, 'wet concrete': 0.55, 'gravel': 0.50,
      'grass': 0.40, 'sand': 0.35, 'wet grass': 0.22}  # A6 literature presets, as RQ1
# drive motor: JGB37-520 12 V 330 rpm (motor_model.yaml default), vendor stall 1.1 kg.cm at the output shaft
TAU_STALL = 1.1 * 0.0980665                             # N.m
F_MOTOR = TAU_STALL / 0.040                             # N per wheel at stall (upper bound of what it can push)
C_RR = 0.02                                             # rolling resistance on a hard board (assumption)
OUT = {'mass_kg': round(M.m, 3), 'margin_reserve_deg': MARGIN, 'motor': {'variant': 'jgb37_520_12v_330rpm',
       'stall_torque_Nm': round(TAU_STALL, 4), 'F_per_wheel_N': round(F_MOTOR, 2), 'c_rr': C_RR}}


def travel(w):
    hx = abs(M.lin(w)[3][0, 0]); hy = M.half_track(w)
    return math.degrees(math.atan(LIFT_MAX / (2 * hy))), math.degrees(math.atan(LIFT_MAX / (2 * hx)))


def ground_rp(alpha, psi):
    """world roll / pitch (REP-103) of a robot lying flat on the plane"""
    a, p = math.radians(alpha), math.radians(psi)
    gx, gy = math.sin(a) * math.cos(p), math.sin(a) * math.sin(p)      # downhill unit vector (in-plane) x, y parts
    return math.degrees(math.asin(max(-1, min(1, -gy)))), math.degrees(math.asin(max(-1, min(1, gx))))


def world_tilt(st):
    """body roll / pitch in the world from the solved state: gravity direction in the base frame"""
    g = st['g']
    return math.degrees(math.atan2(-g[1], -g[2])), math.degrees(math.atan2(g[0], math.hypot(g[1], g[2])))


# ---------------------------------------------------------------- policies
def pol_off(w, a, psi):
    return np.zeros(4)


def pol_level(w, a, psi, iters=4):
    """fixed point of the IMU leveller: lean until world roll/pitch = 0 or travel runs out"""
    rmax, pmax = travel(w)
    # start from the geometric guess (lean = ground tilt, clamped): the real loop reaches it quasi-statically while
    # the slope builds up, so it never has to start from lifts 0 on a slope it could not stand on
    gr, gp = ground_rp(a, psi)
    rl, pl = -gr, gp
    for _ in range(40):
        if M.feasible(M.lifts_from(w, rl, pl)):
            break
        rl *= 0.97; pl *= 0.97
    for _ in range(iters):
        l = M.lifts_from(w, rl, pl)
        if not M.feasible(l):
            break
        st = M.solve(w, l, a, psi)
        if not st['ok']:
            break
        r, p = world_tilt(st)
        rl -= r; pl += p                                            # body roll + -> lower the left (lean -)
        # clamp to the travel (combined)
        for _ in range(30):
            if M.feasible(M.lifts_from(w, rl, pl)):
                break
            rl *= 0.97; pl *= 0.97
    return M.lifts_from(w, rl, pl)


def evaluate(w, l, a, psi, cont=True):
    st = M.solve(w, l, a, psi, cont=cont)
    if not st['ok']:
        return dict(ok=False, margin=-90.0, nmin=0.0, N=[0, 0, 0, 0])
    return dict(ok=True, margin=st['margin'], nmin=float(st['N'].min()), N=st['N'].tolist(),
                tilt=world_tilt(st), rel=st['body_tilt_deg'])


def pol_opt(w, a, psi, twist_opt=True, n=21, ret_eval=False):
    rmax, pmax = travel(w)
    sp, cp = math.sin(math.radians(psi)), math.cos(math.radians(psi))
    use_r, use_p = abs(sp) > 0.05, abs(cp) > 0.05
    rs = np.linspace(-rmax, rmax, n) if use_r else [0.0]
    ps = np.linspace(-pmax, pmax, n) if use_p else [0.0]
    if use_r and use_p:
        rs, ps = np.linspace(-rmax, rmax, 13), np.linspace(-pmax, pmax, 13)
    best, bl = None, np.zeros(4)
    for rl in rs:
        for pl in ps:
            l = M.lifts_from(w, rl, pl)
            if not M.feasible(l):
                continue
            e = evaluate(w, l, a, psi, cont=False)
            key = (round(e['margin'], 2), e['nmin'])
            if best is None or key > best[0]:
                best, bl = (key, rl, pl, e), l
    # the leveller's fixed point is always a candidate (the grid solves run without continuation and can miss it)
    gr, gp = ground_rp(a, psi)
    lv = pol_level(w, a, psi)
    e_lv = evaluate(w, lv, a, psi)
    if e_lv['ok'] and (best is None or (round(e_lv['margin'], 2), e_lv['nmin']) > best[0]):
        # recover the lean angles of lv (lifts_from inverse for a plane without twist)
        hx = abs(M.lin(w)[3][0, 0]); hy = M.half_track(w)
        rl0 = math.degrees(math.atan(((lv[0] + lv[2]) - (lv[1] + lv[3])) / 2 / (2 * hy)))
        pl0 = math.degrees(math.atan(((lv[0] + lv[1]) - (lv[2] + lv[3])) / 2 / (2 * hx)))
        best, bl = ((round(e_lv['margin'], 2), e_lv['nmin']), rl0, pl0, e_lv), lv
    if best is None:
        return (np.zeros(4), None) if ret_eval else np.zeros(4)
    _, rl, pl, e = best
    # local refinement (golden steps) around the grid optimum
    step_r = (2 * rmax / (len(rs) - 1)) if len(rs) > 1 else 0.0
    step_p = (2 * pmax / (len(ps) - 1)) if len(ps) > 1 else 0.0
    for _ in range(6):
        step_r *= 0.5; step_p *= 0.5
        for dr, dp in ((step_r, 0), (-step_r, 0), (0, step_p), (0, -step_p)):
            if dr == 0 and dp == 0:
                continue
            l = M.lifts_from(w, rl + dr, pl + dp)
            if not M.feasible(l):
                continue
            e2 = evaluate(w, l, a, psi, cont=False)
            if (round(e2['margin'], 2), e2['nmin']) > (round(e['margin'], 2), e['nmin']):
                rl, pl, e, bl = rl + dr, pl + dp, e2, l
    if twist_opt:
        for T in np.linspace(-0.04, 0.04, 33):
            l = M.lifts_from(w, rl, pl, twist=T)
            if not M.feasible(l):
                continue
            e2 = evaluate(w, l, a, psi, cont=False)
            if e2['ok'] and e2['margin'] >= e['margin'] - 0.05 and e2['nmin'] > e['nmin'] + 0.05:
                e, bl = e2, l
    return (bl, e) if ret_eval else bl


def pol_opt_plane(w, a, psi):
    # uniform slope: twist only redistributes along the diagonals (no margin effect); searched in diagonal() only
    return pol_opt(w, a, psi, twist_opt=False)


POL = {'off': pol_off, 'level': pol_level, 'optimal': pol_opt_plane}


# ---------------------------------------------------------------- A: side slope (right side downhill)
def side_slope():
    res = {}
    alphas = np.arange(0, 47.5, 2.5)
    for w in W_ALL:
        d = {'track_mm': round(2 * M.half_track(w) * 1000), 'travel_roll_deg': round(travel(w)[0], 1)}
        for name, pol in POL.items():
            rows = []
            for a in alphas:
                l = pol(w, a, -90.0)
                e = evaluate(w, l, a, -90.0)
                rows.append(dict(alpha=float(a), lifts_mm=[round(v * 1e3, 1) for v in l], margin=round(e['margin'], 2),
                                 nmin=round(e['nmin'], 2), ok=e['ok']))
            d[name] = rows
            d[name + '_tip_deg'] = round(tip_slope(M, w, -90.0, lambda a: pol(w, a, -90.0)), 2)
            d[name + '_safe_deg'] = round(tip_slope(M, w, -90.0, lambda a: pol(w, a, -90.0), margin_req=MARGIN), 2)
            print(f'side w {w:+.3f} {name:8s} tip {d[name + "_tip_deg"]:5.1f}  safe {d[name + "_safe_deg"]:5.1f}', flush=True)
        res[f'{w:+.3f}'] = d
    return res


def narrowest(res_side):
    """narrowest track that keeps the 10 deg reserve AND does not slide (atan mu), per surface and slope"""
    out = {}
    tracks = [res_side[k]['track_mm'] for k in res_side]
    for s, mu in MU.items():
        slide = math.degrees(math.atan(mu))
        d = {'slide_deg': round(slide, 1)}
        for pol in POL:
            safe = [res_side[k][pol + '_safe_deg'] for k in res_side]
            lim = [min(sf, slide) for sf in safe]
            d[pol + '_limit_by_track'] = dict(zip(tracks, [round(v, 1) for v in lim]))
        out[s] = d
    return out


# ---------------------------------------------------------------- B: uphill (climbing forward)
def climb_capacity(N, mu):
    return float(sum(min(F_MOTOR, mu * n) for n in N))


def uphill():
    res = {}
    alphas = np.arange(0, 32.5, 2.5)
    for w in (-0.12, 0.0, 0.108):
        d = {}
        for name in ('off', 'level', 'optimal'):
            rows = []
            for a in alphas:
                l = POL[name](w, a, 180.0)
                e = evaluate(w, l, a, 180.0)
                rows.append(dict(alpha=float(a), lifts_mm=[round(v * 1e3, 1) for v in l], margin=round(e['margin'], 2),
                                 N=[round(v, 2) for v in e['N']], nmin=round(e['nmin'], 2), ok=e['ok']))
            d[name] = rows
            d[name + '_tip_deg'] = round(tip_slope(M, w, 180.0, lambda a: POL[name](w, a, 180.0)), 2)
        # motor-limited climb per surface: max alpha with sum_i min(F_motor, mu N_i) >= m g (sin a + c_rr cos a)
        clim = {}
        for s, mu in MU.items():
            cc = {}
            for name in ('off', 'optimal'):
                best = 0.0
                for a in np.arange(0, 30.01, 0.25):
                    e = evaluate(w, POL[name](w, a, 180.0) if name != 'off' else np.zeros(4), a, 180.0)
                    need = M.m * G * (math.sin(math.radians(a)) + C_RR * math.cos(math.radians(a)))
                    if e['ok'] and climb_capacity(e['N'], mu) >= need:
                        best = float(a)
                    else:
                        break
                cc[name] = best
            # what limits it: traction (some wheel at mu N < F_motor) or the motors
            clim[s] = cc
        d['climb_limit_deg'] = clim
        res[f'{w:+.3f}'] = d
        print('uphill', w, d['off_tip_deg'], d['optimal_tip_deg'], clim['granite'], clim['wet grass'], flush=True)
    return res


# ---------------------------------------------------------------- C: diagonal slopes
def diagonal():
    res = {}
    for w in (-0.12, 0.0):
        d = {}
        for psi in (-135.0, -45.0):
            rows = []
            for a in (10.0, 15.0, 20.0, 25.0):
                r = {'alpha': a}
                for name in ('off', 'level'):
                    e = evaluate(w, POL[name](w, a, psi), a, psi)
                    r[name] = dict(margin=round(e['margin'], 2), nmin=round(e['nmin'], 2))
                l0, e0 = pol_opt(w, a, psi, twist_opt=False, ret_eval=True)
                l1, e1 = pol_opt(w, a, psi, twist_opt=True, ret_eval=True)
                r['optimal_no_twist'] = dict(margin=round(e0['margin'], 2), nmin=round(e0['nmin'], 2),
                                             lifts_mm=[round(v * 1e3, 1) for v in l0]) if e0 else None
                r['optimal'] = dict(margin=round(e1['margin'], 2), nmin=round(e1['nmin'], 2),
                                    lifts_mm=[round(v * 1e3, 1) for v in l1]) if e1 else None
                rows.append(r)
                print('diag', w, psi, a, r['off'], r['level'], r['optimal'], flush=True)
            d[f'psi{int(psi)}'] = rows
        d['tip'] = {f'psi{int(psi)}': {n: round(tip_slope(M, w, psi, lambda a: POL[n](w, a, psi)), 2)
                                       for n in ('off', 'level')} for psi in (-135.0, -45.0)}
        res[f'{w:+.3f}'] = d
    return res


# ---------------------------------------------------------------- D: twisted ground (cross-axle), flat on average
def twisted():
    res = {}
    for w in (-0.12, 0.0, 0.108):
        rows = []
        for t in np.arange(0.0, 0.0625, 0.005):
            h = DIAG * t / 2                                          # FL, RR up by t/2; FR, RL down by t/2
            e_off = M.solve(w, np.zeros(4), 0.0, 0.0, h=h)
            # compensation: lift twist equal to the ground twist (the corner_leveler loop's fixed point)
            l = M.lifts_from(w, 0.0, 0.0, twist=-t / 2)
            e_on = M.solve(w, l, 0.0, 0.0, h=h)
            rows.append(dict(twist_mm=round(t * 1e3, 1), off_N=e_off['N'].round(2).tolist(), on_N=e_on['N'].round(2).tolist(),
                             off_nmin=round(float(e_off['N'].min()), 2), on_nmin=round(float(e_on['N'].min()), 2),
                             off_spread=round(float(np.ptp(e_off['N'])), 2), on_spread=round(float(np.ptp(e_on['N'])), 2),
                             on_lifts_mm=(l * 1e3).round(1).tolist()))
        res[f'{w:+.3f}'] = rows
        # ground twist at which a wheel lifts off, without compensation
        off = [r for r in rows if r['off_nmin'] <= 0.01]
        print('twist', w, 'lift-off at', off[0]['twist_mm'] if off else '>60', 'mm', flush=True)
    return res


def check_heave():
    """is 'lowest corner at 0' really best? compare base 0 / 20 / 40 mm at a few side slopes (optimal lean)"""
    out = {}
    for w in (-0.12, 0.0):
        for a in (15.0, 25.0):
            rmax = travel(w)[0]
            row = {}
            for base in (0.0, 0.02, 0.04):
                best = -90
                for rl in np.linspace(-rmax, 0, 21):
                    l = M.lifts_from(w, rl, 0.0, base=base)
                    if M.feasible(l):
                        best = max(best, evaluate(w, l, a, -90.0)['margin'])
                row[f'base{int(base * 1000)}'] = round(best, 2)
            out[f'w{w:+.3f}_a{int(a)}'] = row
    return out


# ---------------------------------------------------------------- figures
def figures(res):
    S = res['side_slope']
    cols = {'-0.120': '#3a6ea5', '+0.000': '#d9822b', '+0.108': '#5a8f3d'}
    fig, axs = plt.subplots(1, 2, figsize=(10, 4.0), dpi=150)
    for k, c in cols.items():
        d = S[k]
        for name, ls in (('off', ':'), ('level', '--'), ('optimal', '-')):
            a = [r['alpha'] for r in d[name] if r['ok']]
            axs[0].plot(a, [r['margin'] for r in d[name] if r['ok']], ls, color=c, lw=1.6,
                        label=f"{d['track_mm']} mm, {name}")
            axs[1].plot(a, [r['nmin'] / (M.m * G / 4) for r in d[name] if r['ok']], ls, color=c, lw=1.6)
    axs[0].axhline(MARGIN, color='#888', lw=0.8); axs[0].text(1, MARGIN + 0.8, '10° reserve', fontsize=7, color='#555')
    axs[0].set_xlabel('Side slope (°)'); axs[0].set_ylabel('Minimum tip margin (°)'); axs[0].set_ylim(0, 60)
    axs[1].set_xlabel('Side slope (°)'); axs[1].set_ylabel('Lightest wheel / (mg/4)'); axs[1].set_ylim(0, 1.05)
    axs[0].legend(fontsize=6.5, frameon=False, ncol=1)
    axs[0].set_title('Tip margin on a side slope: lifts off (dotted), level (dashed), optimal (solid)', fontsize=8.5, loc='left')
    axs[1].set_title('Lightest wheel load (1 = equal share)', fontsize=8.5, loc='left')
    for ax in axs:
        for s in ('top', 'right'):
            ax.spines[s].set_visible(False)
    fig.tight_layout(); fig.savefig(f'{H}/fig_side_slope.png'); plt.close(fig)

    # safe side slope vs track
    fig, ax = plt.subplots(figsize=(6.4, 4.0), dpi=150)
    tr = [S[k]['track_mm'] for k in S]
    for name, ls, c in (('off', ':', '#666'), ('level', '--', '#d9822b'), ('optimal', '-', '#3a6ea5')):
        ax.plot(tr, [S[k][name + '_safe_deg'] for k in S], ls, marker='o', ms=3, color=c, lw=1.8, label=f'{name}: tip − 10°')
    for s, mu in MU.items():
        sl = math.degrees(math.atan(mu)); ax.axhline(sl, color='#bbb', lw=0.7, ls=(0, (4, 3)))
        ax.text(700, sl, f' {s}', va='center', fontsize=6.5, color='#555')
    ax.set_xlabel('Track width (mm)'); ax.set_ylabel('Steepest safe side slope (°)'); ax.set_xlim(220, 760)
    ax.legend(fontsize=7, frameon=False, loc='lower right')
    ax.set_title('Leaning lets the narrow track take the slopes only the mid track could', fontsize=8.5, loc='left')
    for s in ('top', 'right'):
        ax.spines[s].set_visible(False)
    fig.tight_layout(); fig.savefig(f'{H}/fig_safe_vs_track.png'); plt.close(fig)

    # twisted ground
    fig, ax = plt.subplots(figsize=(6.0, 3.6), dpi=150)
    for k, c in cols.items():
        rows = res['twisted_ground'][k]
        t = [r['twist_mm'] for r in rows]
        ax.plot(t, [r['off_nmin'] for r in rows], ':', color=c, lw=1.6, label=f'{k} m offset, lifts fixed')
        ax.plot(t, [r['on_nmin'] for r in rows], '-', color=c, lw=1.6, label=f'{k} m offset, twist compensated')
    ax.set_xlabel('Ground twist: FL+RR minus FR+RL bump height (mm)'); ax.set_ylabel('Lightest wheel load (N)')
    ax.legend(fontsize=6.5, frameon=False)
    for s in ('top', 'right'):
        ax.spines[s].set_visible(False)
    fig.tight_layout(); fig.savefig(f'{H}/fig_twist.png'); plt.close(fig)

    # uphill
    U = res['uphill']['+0.000']
    fig, ax = plt.subplots(figsize=(6.0, 3.6), dpi=150)
    for name, ls in (('off', ':'), ('optimal', '-')):
        a = [r['alpha'] for r in U[name] if r['ok']]
        ax.plot(a, [r['N'][0] for r in U[name] if r['ok']], ls, color='#3a6ea5', lw=1.6, label=f'front wheel, {name}')
        ax.plot(a, [r['N'][2] for r in U[name] if r['ok']], ls, color='#d9822b', lw=1.6, label=f'rear wheel, {name}')
    ax.axhline(F_MOTOR / 0.22, color='#888', lw=0.8, ls='--')
    ax.text(1, F_MOTOR / 0.22 + 0.8, 'load below which μ=0.22 cannot carry the stall force', fontsize=6.5, color='#555')
    ax.axvline(res['uphill']['+0.000']['climb_limit_deg']['granite']['off'], color='#c33', lw=0.8)
    ax.text(res['uphill']['+0.000']['climb_limit_deg']['granite']['off'] + 0.4, 5, 'motor climb limit', fontsize=6.5, color='#c33', rotation=90)
    ax.set_xlabel('Uphill slope (°)'); ax.set_ylabel('Wheel load (N)'); ax.legend(fontsize=6.5, frameon=False)
    for s in ('top', 'right'):
        ax.spines[s].set_visible(False)
    fig.tight_layout(); fig.savefig(f'{H}/fig_uphill.png'); plt.close(fig)


if __name__ == '__main__':
    t0 = time.time()
    OUT['twisted_ground'] = twisted()
    OUT['heave_check'] = check_heave(); print('heave', OUT['heave_check'], flush=True)
    OUT['side_slope'] = side_slope()
    OUT['narrowest'] = narrowest(OUT['side_slope'])
    OUT['uphill'] = uphill()
    OUT['diagonal'] = diagonal()
    OUT['runtime_s'] = round(time.time() - t0, 1)
    json.dump(OUT, open(f'{H}/lb_results.json', 'w'), indent=1)
    figures(OUT)
    print('done', OUT['runtime_s'], 's')
