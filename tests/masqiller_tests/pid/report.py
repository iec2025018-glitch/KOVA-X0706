#!/usr/bin/env python3
"""Markdown tables from results/summary.json (+ results/studies.json if present) -> results/tables.md (and stdout)."""
import json
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import tune as T   # noqa: E402

S = json.load(open(f'{HERE}/results/summary.json'))
ST = json.load(open(f'{HERE}/results/studies.json')) if os.path.exists(f'{HERE}/results/studies.json') else None
out = []
P = out.append


def f(x, n=1):
    if x is None: return '-'
    if isinstance(x, float) and (x == float('inf')): return 'never'
    return f'{x:.{n}f}'


P('## Identified plant (simulated on-ground step-duty test, u in volts at the motor)\n')
P('| driver | motor | K [rad/s/V] | tau motoring [s] (model) | tau braking model [s] |')
P('|---|---|---|---|---|')
for k, v in S['ident'].items():
    dr, var = k.split('|')
    P(f'| {dr} | {T.SHORT[var]} | {v["K"]:.3f} | {v["tau_up"]:.3f} ({v["tau_model"]:.3f}) | {v["tau_brake_model"]:.3f} |')

P('\n## Gains (zeta = 1; u [V] = FF + Kp e + I; duty = u / (V_batt - V_drop); x brake scale eta^2 while back-driven)\n')
P('Low-speed set (worst-case margins at 0.05 / 0.15 / 0.3 m/s) below 0.075 m/s, high-speed set (0.10 / 0.15 / 0.3 m/s) above 0.10 m/s.\n')
P('| driver | motor | loop Hz | no brake schedule: wn | LOW set: wn / Kp / Ki | worst PM / GM | HIGH set: wn / Kp / Ki | worst PM / GM | nominal (hi, 0.15 m/s) PM / GM / wc |')
P('|---|---|---|---|---|---|---|---|---|')
for k, c in S['chosen'].items():
    dr, var, hz = k.split('|')
    lo, hi = c['lo'], c['hi']; n = hi['nominal']; pl = S['design'][k]['plain']
    P(f'| {dr} | {T.SHORT[var]} | {hz} | {pl["wn"]:.1f} | {lo["wn"]:.1f} / {lo["Kp"]:.2f} / {lo["Ki"]:.1f} | '
      f'{lo["worst"]["pm"]:.0f} / {lo["worst"]["gm"]:.1f} | {hi["wn"]:.1f} / {hi["Kp"]:.2f} / {hi["Ki"]:.1f} | '
      f'{hi["worst"]["pm"]:.0f} / {hi["worst"]["gm"]:.1f} | {n["pm"]:.0f} / {f(n["gm"])} / {f(n["wc"])} |')

P('\n## Time-domain checks, nominal plant, OCV 11.7 V (true wheel speed; dip / error in % of the command)\n')
P('| driver | motor | Hz | ramp overshoot % | ramp steady err % | ramp sat [s] | small-step overshoot % / settle 5 % [s] | '
  '5 deg up step 0.3 m/s dip % / recovery 2 % [s] | up 0.15 m/s | up 0.15 low-set only | up 0.15, entered over 0.4 m | down 0.15 | down 0.05 step | down 0.05 entered over 0.4 m | kerb min [rad/s] / overshoot after % | 0.05 m/s p-p % | sag err % vcomp on / off |')
P('|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|')
for k, e in S['eval'].items():
    dr, var, hz = k.split('|')
    r = e['ramp']
    sl = lambda x: f'{x["dip"]:.0f} / {f(x["recovery"], 2)}'
    P(f'| {dr} | {T.SHORT[var]} | {hz} | {r["overshoot"]:.1f} | {r["ss_err"]:.2f} | {r["sat_s"]:.2f} | '
      f'{e["step"]["overshoot"]:.0f} / {e["step"]["settle5"]:.2f} | {sl(e["slope_up_03"])} | {sl(e["slope_up_015"])} | '
      f'{sl(e["lo_only_up_015"])} | {sl(e["slope_up_015_ramp"])} | {sl(e["slope_dn_015"])} | {sl(e["slope_dn_005"])} | {sl(e["slope_dn_005_ramp"])} | '
      f'{e["kerb"]["min"]:.2f} / {e["kerb"]["over_after"]:.0f} | {e["low"]["p2p"]:.0f} | {e["sag"]["max_err"]:.1f} / {e["sag_novcomp"]["max_err"]:.1f} |')

P('\n## Robustness Monte Carlo: R, Kt, eta x {0.7, 1.3} corners + nominal, x OCV {12.6, 11.1, 9.9} V (27 runs each)\n')
P('Worst case over the runs the MOTOR can do (steady capability at full duty with 10 % margin; n feasible / 27 shown); '
  'runs the motor cannot do saturate whatever the controller does.\n')
P('| driver | motor | Hz | ramp: n feas | overshoot % | steady err % | duty std (hold) | 5 deg up 0.15: n feas | dip % / rec [s] | 5 deg down 0.15 (all 27) dip % / rec [s] | 0.05 m/s: n feas | p-p % | stuck frac |')
P('|---|---|---|---|---|---|---|---|---|---|---|---|---|')
for k, m in S['mc'].items():
    dr, var, hz = k.split('|')
    P(f'| {dr} | {T.SHORT[var]} | {hz} | {m["n_ramp_feasible"]} | {f(m["ramp_overshoot_max"])} | {f(m["ramp_ss_err_max"])} | {f(m["ramp_duty_std_max"], 3)} | '
      f'{m["n_up_feasible"]} | {f(m["up_dip_max"], 0)} / {f(m["up_rec_max"], 2)} | {m["dn_dip_max"]:.0f} / {f(m["dn_rec_max"], 2)} | '
      f'{m["n_low_feasible"]} | {f(m["low_p2p_max"], 0)} | {f(m["low_stuck_max"], 2)} |')

if ST:
    P('\n## Capability at full duty (steady state; 5 deg = 0.128 N m + 0.03 rolling)\n')
    P('| driver | motor | V_batt | stall torque [N m] | no-load w [rad/s] | max w flat | torque left at 0.3 m/s | needed for 0.6 m/s^2 at 0.3 m/s | max w on 5 deg [rad/s] |')
    P('|---|---|---|---|---|---|---|---|---|')
    for k, c in ST['capability'].items():
        dr, var, V = k.split('|')
        P(f'| {dr} | {T.SHORT[var]} | {V} | {c["stall"]:.3f} | {c["w0"]:.1f} | {c["w_max_flat"]:.1f} | {c["tau_at_03"]:.3f} | '
          f'{c["need_ramp"]:.3f} | {max(c["w_max_5deg"], 0):.1f} |')
    P('\n## Speed estimators (330 eta 0.6 + VNH5019, chosen gains per rate)\n')
    P('| Hz | estimator | 0.05 m/s: true speed p-p % | stuck frac | duty std | meas err rms % | 0.3 m/s: meas err rms % | duty std |')
    P('|---|---|---|---|---|---|---|---|')
    for k, v in ST['estimators'].items():
        hz, est = k.split('|'); lo = v['low']
        P(f'| {hz} | {est} | {lo["p2p"]:.0f} | {lo["stuck"]:.2f} | {lo["duty_std"]:.3f} | {lo["meas_rms"]:.0f} | {v["high_meas_rms"]:.1f} | {v["high_duty_std"]:.3f} |')
    P('\n## Anti-windup (330 eta 0.6 + VNH5019, 1 kHz)\n')
    P('| method | raw 0->0.3 m/s step overshoot % | kerb: min speed / overshoot after % |')
    P('|---|---|---|')
    for k, v in ST['antiwindup'].items():
        P(f'| {k} | {v["step_overshoot"]:.1f} | {v["kerb"]["min"]:.2f} / {v["kerb"]["over_after"]:.0f} |')
    P('\n## Derivative term (330 eta 0.6 + VNH5019, 1 kHz, 5 ms filter)\n')
    P('| Kd [V s/rad] | 5 deg up 0.15 m/s dip % | 0.05 m/s duty std | 0.05 m/s p-p % |')
    P('|---|---|---|---|')
    for k, v in ST['derivative'].items():
        P(f'| {k} | {v["dip"]:.1f} | {v["low_duty_std"]:.3f} | {v["low_p2p"]:.0f} |')
    P('\n## VNH5019 current feedback: load-torque observer feed-forward (dob gain), 1 kHz\n')
    P('| motor | dob gain | up 0.15 dip % / rec [s] | up 0.3 dip % / rec [s] | down 0.15 dip % | 0.05 m/s p-p % |')
    P('|---|---|---|---|---|---|')
    cf = ST['current_fb']
    for var in T.VARIANTS:
        for g in ('0.0', '0.5', '0.8'):
            a = cf[f'{var}|{g}|up015']; b = cf[f'{var}|{g}|up03']; c = cf[f'{var}|{g}|dn015']; lo = cf[f'{var}|{g}|low']
            P(f'| {T.SHORT[var]} | {g} | {a["dip"]:.1f} / {f(a["recovery"], 2)} | {b["dip"]:.1f} / {f(b["recovery"], 2)} | {c["dip"]:.1f} | {lo["p2p"]:.0f} |')
    P('\n## Load-torque estimate on a 5 deg slope at 0.15 m/s (true = slope + rolling + motor friction)\n')
    P('| motor | plant | true [N m] | from current sense (mean / std) | from duty + V_batt + speed (mean / std) |')
    P('|---|---|---|---|---|')
    for var in T.VARIANTS:
        for sc in ('nominal', 'R+30', 'eta-30'):
            x = cf[f'{var}|tauest|{sc}']
            P(f'| {T.SHORT[var]} | {sc} | {x["true"]:.3f} | {x["sensed"]:.3f} / {x["sensed_std"]:.3f} | {x["model"]:.3f} / {x["model_std"]:.3f} |')

if ST and 'postbench' in ST:
    P('\n## After the bench test: R, Kt, eta known to +-10 % (VNH5019, 1 kHz, redesigned with the same rules)\n')
    P('| motor | LOW wn / Kp / Ki | HIGH wn / Kp / Ki | worst PM / GM (hi) | up 0.15 dip % / rec [s] | up 0.3 dip % / rec [s] | down 0.15 dip % / rec [s] | 0.05 m/s p-p % |')
    P('|---|---|---|---|---|---|---|---|')
    for var, x in ST['postbench'].items():
        P(f'| {T.SHORT[var]} | {x["wn_lo"]:.1f} / {x["Kp_lo"]:.2f} / {x["Ki_lo"]:.1f} | {x["wn_hi"]:.1f} / {x["Kp_hi"]:.2f} / {x["Ki_hi"]:.1f} | '
          f'{x["pm"]:.0f} / {x["gm"]:.1f} | {x["up015"]["dip"]:.0f} / {f(x["up015"]["recovery"], 2)} | {x["up03"]["dip"]:.0f} / {f(x["up03"]["recovery"], 2)} | '
          f'{x["dn015"]["dip"]:.0f} / {f(x["dn015"]["recovery"], 2)} | {x["low"]["p2p"]:.0f} |')

open(f'{HERE}/results/tables.md', 'w').write('\n'.join(out) + '\n')
print('\n'.join(out))
