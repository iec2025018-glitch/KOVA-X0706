"""Dynamic (quasi-static inertial) margin and lift-rate transients for masqiller load balancing. numpy only.

1. Turning on a side slope: lateral acceleration a = v^2 / R added as a d'Alembert load (worst case: turning toward
   uphill, so the inertial force points downhill). Safe side slope (min margin >= 10 deg) vs speed and radius.
2. Crab on a side slope: the driver's 0.6 m/s^2 ramp across / along the slope.
3. Spin on a side slope: the leveller holds the lifts while |wz| > 0.15 rad/s, so the posture set for one heading
   is carried round. Margin vs yaw with lifts frozen (levelled for yaw 0) vs lifts at 0.
4. Slope entry transient: flat -> 20 deg side slope over a transition of length L at speed v. Ground roll ramps
   alpha(t); the lean follows the corner_leveler law (gain schedule by commanded speed: hold above 0.15 m/s,
   0.4 x gain + 0.8 s tilt low-pass + 1.5 deg deadband in the 0.03..0.15 m/s band), the corners slew at 12 mm/s
   (lift_actuator.py / stepper_model.yaml max_vel 0.012). Margin(t) from a lookup over (alpha, lean) built with the
   static model. Reports worst margin and the time spent below the 10 deg reserve.
Output: lb_dynamic.json, fig_entry.png, fig_spin.png
"""
import json
import math
import os
import sys

import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from lb_model import LBModel, LIFT_MAX, G  # noqa: E402

plt.rcParams['text.parse_math'] = False
H = os.path.dirname(os.path.abspath(__file__))
M = LBModel()
RES = 10.0
LIFT_V = 0.012           # m/s per corner
K_LEVEL = 0.6            # 1/s (corner_leveler k_level)
OUT = {}


def rmax(w):
    return math.degrees(math.atan(LIFT_MAX / (2 * M.half_track(w))))


def level_lean(w, a):
    """roll lean (deg, negative = right/downhill side raised) that levels the body on a right-downhill side slope"""
    lo, hi = -rmax(w), 0.0
    st = M.solve(w, M.lifts_from(w, lo, 0), a, -90.0)
    if st['ok'] and math.degrees(math.atan2(-st['g'][1], -st['g'][2])) > 0:
        return lo                                     # travel runs out before level
    for _ in range(30):
        mid = 0.5 * (lo + hi)
        st = M.solve(w, M.lifts_from(w, mid, 0), a, -90.0)
        r = math.degrees(math.atan2(-st['g'][1], -st['g'][2])) if st['ok'] else 99
        if r > 0:
            hi = mid
        else:
            lo = mid
    return 0.5 * (lo + hi)


def margin(w, lean, a, psi=-90.0, acc=(0.0, 0.0)):
    st = M.solve(w, M.lifts_from(w, lean, 0), a, psi, acc=acc)
    return st['margin'] if st['ok'] else -90.0


def safe_slope(w, acc, policy):
    def m(a):
        lean = level_lean(w, a) if policy == 'level' else 0.0
        return margin(w, lean, a, acc=acc)
    a = 0.0
    while a < 60 and m(a + 1.0) >= RES:
        a += 1.0
    lo, hi = a, a + 1.0
    for _ in range(8):
        mid = 0.5 * (lo + hi)
        if m(mid) >= RES:
            lo = mid
        else:
            hi = mid
    return round(lo, 1)


# ---------------------------------------------------------------- 1 + 2: turning and crab
def turning():
    out = {}
    cases = [('static', 0.0, None), ('crab ramp 0.6 m/s^2 uphill-accel', 0.6, None),
             ('v 0.3, R 0.5', 0.3, 0.5), ('v 0.3, R 0.25', 0.3, 0.25), ('v 0.6 (driver cap), R 0.5', 0.6, 0.5),
             ('v 1.38 (motor free), R 0.5', 1.38, 0.5), ('v 1.38 (motor free), R 1.0', 1.38, 1.0)]
    for w in (-0.12, 0.0, 0.108):
        d = {}
        for name, v, R in cases:
            a_lat = v if R is None else v * v / R                     # m/s^2 toward uphill (+y: left side up)
            d[name] = {'a_lat_mps2': round(a_lat, 3),
                       'off': safe_slope(w, (0.0, a_lat), 'off'), 'level': safe_slope(w, (0.0, a_lat), 'level')}
            print('turn', w, name, d[name], flush=True)
        out[f'{w:+.3f}'] = d
    return out


# ---------------------------------------------------------------- 3: spin with frozen lifts
def spin():
    out = {}
    yaws = np.arange(0, 361, 15)
    for w in (-0.12, 0.0):
        d = {}
        for a in (10.0, 15.0, 20.0):
            lean = level_lean(w, a)
            lv = M.lifts_from(w, lean, 0)
            row = {'lean_deg': round(lean, 2), 'lifts_mm': (lv * 1e3).round(1).tolist()}
            for name, lifts in (('off', np.zeros(4)), ('frozen_level', lv)):
                ms = []
                for yw in yaws:
                    st = M.solve(w, lifts, a, -90.0 - yw)           # robot yawed by +yw: fall line moves to -90 - yw
                    ms.append(st['margin'] if st['ok'] else -90.0)
                row[name] = [round(v, 2) for v in ms]
                row[name + '_min'] = round(min(ms), 2)
                row[name + '_argmin_yaw'] = int(yaws[int(np.argmin(ms))])
            d[f'a{int(a)}'] = row
            print('spin', w, a, row['off_min'], row['frozen_level_min'], row['frozen_level_argmin_yaw'], flush=True)
        out[f'{w:+.3f}'] = d
    out['yaws'] = yaws.tolist()
    return out


# ---------------------------------------------------------------- 4: slope entry transient
def entry():
    out = {}
    A = np.arange(0.0, 20.01, 1.0)
    for w in (-0.12, 0.0):
        rm = rmax(w)
        Ls = np.linspace(-rm, 0.0, 17)
        tab = np.array([[margin(w, l, a) for l in Ls] for a in A])          # margin[alpha, lean]
        wr = np.array([[0.0] * len(Ls) for _ in A])                          # body world roll
        for i, a in enumerate(A):
            for j, l in enumerate(Ls):
                st = M.solve(w, M.lifts_from(w, l, 0), a, -90.0)
                wr[i, j] = math.degrees(math.atan2(-st['g'][1], -st['g'][2])) if st['ok'] else 0.0

        def interp2(T, a, l):
            i = min(max(np.searchsorted(A, a) - 1, 0), len(A) - 2); fa = (a - A[i]) / (A[i + 1] - A[i])
            j = min(max(np.searchsorted(Ls, l) - 1, 0), len(Ls) - 2); fl = (l - Ls[j]) / (Ls[j + 1] - Ls[j])
            fa = min(max(fa, 0), 1); fl = min(max(fl, 0), 1)
            return ((1 - fa) * ((1 - fl) * T[i, j] + fl * T[i, j + 1]) + fa * ((1 - fl) * T[i + 1, j] + fl * T[i + 1, j + 1]))
        hy = M.half_track(w)
        d = {'level_lean_20deg': round(level_lean(w, 20.0), 2), 'static_margin_20deg_off': round(margin(w, 0.0, 20.0), 2),
             'static_margin_20deg_level': round(margin(w, level_lean(w, 20.0), 20.0), 2)}
        runs = {}
        for v in (0.05, 0.10, 0.15, 0.30):
            for L in (0.28, 1.0):
                for mode in ('default', 'adapt_at_speed'):
                    if mode == 'adapt_at_speed' and v <= 0.15:
                        continue
                    dt = 0.02; t = 0.0; lean = 0.0; lean_cmd = 0.0; roll_f = 0.0
                    T_tr = L / v; t_end = T_tr + 15.0
                    worst, below, trace = 99.0, 0.0, []
                    while t < t_end:
                        a = 20.0 * min(1.0, t / T_tr)
                        wroll = interp2(wr, a, lean)
                        # leveller law: hold above 0.15 m/s (default); drive band 0.4 x gain, filtered tilt, 1.5 deg deadband
                        if v <= 0.15 or mode == 'adapt_at_speed':
                            g = 0.4 if v > 0.03 else 1.0
                            roll_f += dt / (0.8 + dt) * (wroll - roll_f)
                            if abs(roll_f) > 1.5:
                                lean_cmd -= g * K_LEVEL * math.radians(roll_f) * dt * 180 / math.pi
                            lean_cmd = min(0.0, max(-rm, lean_cmd))
                        # corner slew: the downhill corners move 2 hy tan(lean) at <= 12 mm/s
                        h_now, h_cmd = 2 * hy * math.tan(math.radians(-lean)), 2 * hy * math.tan(math.radians(-lean_cmd))
                        h_now += max(-LIFT_V * dt, min(LIFT_V * dt, h_cmd - h_now))
                        lean = -math.degrees(math.atan(h_now / (2 * hy)))
                        m = interp2(tab, a, lean)
                        worst = min(worst, m)
                        if m < RES:
                            below += dt
                        if int(t / dt) % 10 == 0:
                            trace.append((round(t, 2), round(a, 2), round(lean, 2), round(m, 2)))
                        t += dt
                    key = f'v{v:.2f}_L{L:.2f}_{mode}'
                    runs[key] = dict(worst_margin=round(worst, 2), time_below_reserve_s=round(below, 2),
                                     final_margin=round(m, 2), transition_s=round(T_tr, 2), trace=trace)
                    print('entry', w, key, runs[key]['worst_margin'], runs[key]['time_below_reserve_s'], runs[key]['final_margin'], flush=True)
        d['runs'] = runs
        # lift height needed to keep the reserve at each slope, and the entry speed that lets the lifts keep up
        need = []
        for a in A:
            ok = [l for l in Ls[::-1] if interp2(tab, a, l) >= RES]      # smallest lean (closest to 0) that is enough
            need.append(None if not ok else round(2 * hy * math.tan(math.radians(-ok[0])) * 1e3, 1))
        d['lift_needed_mm_for_reserve'] = dict(zip([int(a) for a in A], need))
        out[f'{w:+.3f}'] = d
    return out


def figs(R):
    fig, ax = plt.subplots(figsize=(6.4, 3.8), dpi=150)
    for key, c in (('v0.10_L0.28_default', '#3a6ea5'), ('v0.15_L0.28_default', '#5a8f3d'),
                   ('v0.30_L0.28_default', '#c33'), ('v0.30_L0.28_adapt_at_speed', '#d9822b')):
        tr = R['entry']['-0.120']['runs'][key]['trace']
        ax.plot([q[0] for q in tr], [q[3] for q in tr], color=c, lw=1.6, label=key.replace('_', ' '))
    ax.axhline(RES, color='#888', lw=0.8, ls='--'); ax.text(0.2, RES + 0.6, '10° reserve', fontsize=7, color='#555')
    ax.set_xlabel('Time from the start of the slope (s)'); ax.set_ylabel('Min tip margin (°)')
    ax.set_title('Narrow track (236 mm) driving onto a 20° side slope (0.28 m transition)', fontsize=8.5, loc='left')
    ax.legend(fontsize=6.5, frameon=False)
    for s in ('top', 'right'):
        ax.spines[s].set_visible(False)
    fig.tight_layout(); fig.savefig(f'{H}/fig_entry.png'); plt.close(fig)

    fig, ax = plt.subplots(figsize=(6.4, 3.8), dpi=150)
    yaws = R['spin']['yaws']
    for w, c in (('-0.120', '#3a6ea5'), ('+0.000', '#d9822b')):
        r = R['spin'][w]['a15']
        ax.plot(yaws, r['off'], ':', color=c, lw=1.6, label=f'{w} m, lifts 0')
        ax.plot(yaws, r['frozen_level'], '-', color=c, lw=1.6, label=f'{w} m, lifts frozen (levelled at yaw 0)')
    ax.axhline(RES, color='#888', lw=0.8, ls='--')
    ax.set_xlabel('Yaw turned during a spin on a 15° side slope (°)'); ax.set_ylabel('Min tip margin (°)')
    ax.legend(fontsize=6.5, frameon=False)
    for s in ('top', 'right'):
        ax.spines[s].set_visible(False)
    fig.tight_layout(); fig.savefig(f'{H}/fig_spin.png'); plt.close(fig)


if __name__ == '__main__':
    OUT['entry'] = entry()
    OUT['spin'] = spin()
    OUT['turning'] = turning()
    json.dump(OUT, open(f'{H}/lb_dynamic.json', 'w'), indent=1)
    figs(OUT)
    print('done')
