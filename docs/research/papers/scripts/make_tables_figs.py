#!/usr/bin/env python3
"""Collect the EXISTING masqiller results into tables (CSV + Markdown) and IEEE-sized figures (PDF + PNG).

    ~/.venvs/masq_rl/bin/python ~/swerve_metrics/research/papers/scripts/make_tables_figs.py

Read-only on every input. Writes only to ~/swerve_metrics/research/papers/{tables,figs}.
Nothing here runs a simulation. Every number comes from a file listed in SOURCES; anything not in a file is not
plotted. All results are SIMULATION results; the motor constants are datasheet values (unbenched).

Inputs
  fastsim/rl/{slip,slope}_eval.csv, *_baseline.json      PPO vs scripted heuristic vs zero action (fastsim lite)
  research/stuck_wheel/results/results.csv (+ _v3)       Gazebo stuck-wheel pilot (n = 1 per cell)
  research/reconfig_bt/results/mixed*.csv                Gazebo mixed course pilot, 330 rpm motor
  swerve_sim_env/config/masqiller_models/motor_model.yaml + reconfig_core.climb_limit_from_motor (pure function)
  masqiller_tests/results/rtf_interim.md                 RTF numbers (copied by hand below, single runs)
"""
import csv
import glob
import json
import math
import os
import sys

import numpy as np
import yaml
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt                              # noqa: E402

H = os.path.expanduser('~')
P = os.path.join(H, 'swerve_metrics/research/papers')
TAB, FIG = os.path.join(P, 'tables'), os.path.join(P, 'figs')
RL = os.path.join(H, 'swerve_metrics/fastsim/rl')
SW = os.path.join(H, 'swerve_metrics/research/stuck_wheel/results')
RB = os.path.join(H, 'swerve_metrics/research/reconfig_bt/results')
YAML = os.path.join(H, 'ros2_ws/src/swerve_sim_env/config/masqiller_models/motor_model.yaml')
sys.path.insert(0, os.path.join(H, 'ros2_ws/src/masqiller_reconfig/scripts'))
import reconfig_core as rc                                   # noqa: E402  (pure numpy, read-only use)

# validated palette (dataviz validate_palette.js, light surface: all checks PASS); fixed order, never cycled
C_BLUE, C_VERM, C_GREEN, C_GOLD, C_GREY = '#0072B2', '#D55E00', '#009E73', '#B07A00', '#7F7F7F'
MOTOR_LABEL = {'m330': '330 rpm', 'm107enc': '107 rpm', 'm555': '555 class'}
MOTORS = ('m330', 'm107enc', 'm555')

plt.rcParams.update({
    'font.size': 8, 'axes.titlesize': 8, 'axes.labelsize': 8, 'legend.fontsize': 7, 'xtick.labelsize': 7,
    'ytick.labelsize': 7, 'font.family': 'serif', 'font.serif': ['DejaVu Serif', 'Times New Roman', 'Times'],
    'pdf.fonttype': 42, 'ps.fonttype': 42, 'axes.spines.top': False, 'axes.spines.right': False,
    'axes.grid': True, 'grid.color': '#DDDDDD', 'grid.linewidth': 0.5, 'axes.axisbelow': True,
    'lines.linewidth': 1.5, 'savefig.dpi': 300, 'savefig.bbox': 'tight', 'savefig.pad_inches': 0.02})
COL_W = 3.5    # IEEE single column (in)
SOURCES = {}


def wilson(k, n, z=1.96):
    """95 % Wilson score interval for k successes in n trials -> (p, lo, hi)."""
    if n == 0:
        return float('nan'), float('nan'), float('nan')
    p = k / n; d = 1 + z * z / n
    c = (p + z * z / (2 * n)) / d; h = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / d
    return p, max(0.0, c - h), min(1.0, c + h)


def two_prop_p(k1, n1, k2, n2):
    """two-sided p of the pooled two-proportion z test (UNPAIRED; the eval set is paired, see PLAN.md)."""
    p = (k1 + k2) / (n1 + n2); se = math.sqrt(p * (1 - p) * (1 / n1 + 1 / n2))
    if se == 0:
        return 1.0
    z = (k1 / n1 - k2 / n2) / se
    return math.erfc(abs(z) / math.sqrt(2))


def write_table(name, rows, cols, title, notes=()):
    with open(os.path.join(TAB, name + '.csv'), 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=cols); w.writeheader()
        for r in rows:
            w.writerow({c: r.get(c, '') for c in cols})
    with open(os.path.join(TAB, name + '.md'), 'w') as f:
        f.write('# %s\n\n' % title)
        f.write('| ' + ' | '.join(cols) + ' |\n|' + '---|' * len(cols) + '\n')
        for r in rows:
            f.write('| ' + ' | '.join(str(r.get(c, '')) for c in cols) + ' |\n')
        if notes:
            f.write('\n' + '\n'.join('- ' + n for n in notes) + '\n')


def save(fig, name):
    for ext in ('pdf', 'png'):
        fig.savefig(os.path.join(FIG, '%s.%s' % (name, ext)))
    plt.close(fig)


# ------------------------------------------------------------------------------------------- 1. RL (fastsim)
def rl_tables_figs():
    N_EVAL, N_MOTOR = 240, 80                       # ppo_masq.py TASK_CFG eval_envs 240, motors cycled per env
    # slope eval per-angle bins: denominators recovered from the fractions (exact integers for both policies)
    SLOPE_BINS = (('succ_3_6deg', '3-6 deg', 82), ('succ_6_9deg', '6-9 deg', 68), ('succ_9_12deg', '9-12 deg', 90))
    rows, curve = [], {}
    for task in ('slip', 'slope'):
        ev = list(csv.DictReader(open(os.path.join(RL, task + '_eval.csv'))))
        base = json.load(open(os.path.join(RL, task + '_baseline.json')))
        SOURCES['rl_' + task] = [os.path.join(RL, task + '_eval.csv'), os.path.join(RL, task + '_baseline.json')]
        curve[task] = ev
        last = ev[-1]
        pols = [('zero action', base['zero']), ('scripted heuristic', base['heuristic']),
                ('PPO (update %s, %.1fM steps)' % (last['update'], float(last['env_steps']) / 1e6),
                 {k: float(v) for k, v in last.items()})]
        for name, d in pols:
            for m in ('all',) + MOTORS:
                key = 'success' if m == 'all' else 'succ_' + m
                n = N_EVAL if m == 'all' else N_MOTOR
                k = int(round(float(d[key]) * n)); p, lo, hi = wilson(k, n)
                rows.append(dict(task=task, policy=name, motor=m, n=n, successes=k, success=round(p, 3),
                                 ci95_lo=round(lo, 3), ci95_hi=round(hi, 3)))
            if task == 'slope':
                for key, lab, n in SLOPE_BINS:
                    k = int(round(float(d[key]) * n)); p, lo, hi = wilson(k, n)
                    rows.append(dict(task=task, policy=name, motor='all, grade ' + lab, n=n, successes=k,
                                     success=round(p, 3), ci95_lo=round(lo, 3), ci95_hi=round(hi, 3)))
    # PPO vs heuristic tests (unpaired, conservative wrt the paired design)
    tests = []
    for task in ('slip', 'slope'):
        r = [x for x in rows if x['task'] == task]
        for m in ('all',) + MOTORS:
            a = [x for x in r if x['motor'] == m and x['policy'].startswith('PPO')][0]
            b = [x for x in r if x['motor'] == m and x['policy'] == 'scripted heuristic'][0]
            tests.append(dict(task=task, motor=m, ppo='%d/%d' % (a['successes'], a['n']),
                              heuristic='%d/%d' % (b['successes'], b['n']),
                              diff=round(a['success'] - b['success'], 3),
                              p_two_prop=('%.2g' % two_prop_p(a['successes'], a['n'], b['successes'], b['n']))))
    cols = ['task', 'policy', 'motor', 'n', 'successes', 'success', 'ci95_lo', 'ci95_hi']
    write_table('rl_eval_success', rows, cols, 'fastsim RL evaluation: success with 95 % Wilson intervals (SIMULATION)',
                notes=['Source: fastsim/rl/{slip,slope}_eval.csv (last row) and *_baseline.json, 24 Dec 2026 ~21:15.',
                       'Fixed-seed DR scenario set (seed 12345), 240 episodes, motor classes cycled (80 each), one training seed.',
                       '555 class here = rl_envs.motor_spec 150-220 rpm, 3.3-8 kg.cm: NOT the GM37-555PM 250 rpm now in the yaml (19.3 kg.cm, outside the training range).',
                       'Slope training continued on the second laptop (peak 47.5 % at ~25M steps, then declined to 35 % by 51M per PROGRESS_LOG 22:01); those evals are not in these files. Rows here are the local CSV only.',
                       'Episode counts are success fraction x n, rounded (fractions are exact multiples of 1/n).'])
    write_table('rl_ppo_vs_heuristic', tests, ['task', 'motor', 'ppo', 'heuristic', 'diff', 'p_two_prop'],
                'PPO vs scripted heuristic, same 240 scenarios (SIMULATION, 1 seed)',
                notes=['Unpaired two-proportion z test; the scenarios are paired, so McNemar on per-episode outcomes is the '
                       'right test once per-episode results are logged (requested in PLAN.md).',
                       'Single training seed: seed-to-seed variance is NOT included. Do not claim significance in the paper from this table alone.'])
    # learning-curve table
    lc = []
    for task, ev in curve.items():
        for e in ev:
            lc.append(dict(task=task, update=e['update'], env_steps_M=round(float(e['env_steps']) / 1e6, 2),
                           wall_h=e['wall_h'], success=e['success'], succ_m330=e['succ_m330'],
                           succ_m107enc=e['succ_m107enc'], succ_m555=e['succ_m555']))
    write_table('rl_learning_curves', lc, ['task', 'update', 'env_steps_M', 'wall_h', 'success', 'succ_m330',
                                           'succ_m107enc', 'succ_m555'], 'fastsim PPO eval during training (SIMULATION)')

    # fig: success per motor class, both tasks
    fig, axs = plt.subplots(1, 2, figsize=(COL_W * 2, 1.9), sharey=True)
    for ax, task in zip(axs, ('slip', 'slope')):
        r = [x for x in rows if x['task'] == task]
        pol = [('zero action', C_GREY, 'x'), ('scripted heuristic', C_VERM, 's')]
        pol.append(([x['policy'] for x in r if x['policy'].startswith('PPO')][0], C_BLUE, 'o'))
        xs = np.arange(4)
        for j, (pn, col, mk) in enumerate(pol):
            pts = [[x for x in r if x['policy'] == pn and x['motor'] == m][0] for m in ('all',) + MOTORS]
            y = np.array([q['success'] for q in pts]); lo = np.array([q['ci95_lo'] for q in pts])
            hi = np.array([q['ci95_hi'] for q in pts])
            lab = 'PPO (motor-randomised)' if pn.startswith('PPO') else pn
            ax.errorbar(xs + (j - 1) * 0.22, y, yerr=[y - lo, hi - y], fmt=mk, color=col, ms=4.5, capsize=2,
                        elinewidth=1, label=lab)
        ax.set_xticks(xs); ax.set_xticklabels(['all\n(n=240)'] + [MOTOR_LABEL[m] + '\n(n=80)' for m in MOTORS])
        ax.set_title({'slip': '(a) slip recovery', 'slope': '(b) slope climb (3-12 deg)'}[task], loc='left')
        ax.set_ylim(-0.03, 1.05); ax.grid(axis='x', visible=False)
    axs[0].set_ylabel('success rate (95 % CI)')
    axs[0].legend(loc='lower left', frameon=False, bbox_to_anchor=(0.0, 0.0))
    save(fig, 'fig_rl_success_by_motor')

    # fig: learning curves
    fig, axs = plt.subplots(1, 2, figsize=(COL_W * 2, 1.7), sharey=True)
    for ax, task in zip(axs, ('slip', 'slope')):
        ev = curve[task]; x = [float(e['env_steps']) / 1e6 for e in ev]
        for key, col, mk, lab in (('succ_m330', C_VERM, 's', '330 rpm'), ('succ_m107enc', C_GREEN, '^', '107 rpm enc.'),
                                  ('succ_m555', C_GOLD, 'D', '555 class'), ('success', C_BLUE, 'o', 'all motors')):
            ax.plot(x, [float(e[key]) for e in ev], marker=mk, ms=3, color=col, label=lab,
                    lw=2 if key == 'success' else 1.2)
        hb = json.load(open(os.path.join(RL, task + '_baseline.json')))['heuristic']['success']
        ax.axhline(hb, color=C_BLUE, ls='--', lw=1, label='heuristic, all motors' if task == 'slip' else None)
        ax.set_xlabel('environment steps (M)'); ax.set_ylim(-0.03, 1.05)
        ax.set_title({'slip': '(a) slip recovery', 'slope': '(b) slope climb'}[task], loc='left')
    axs[0].set_ylabel('eval success')
    h, l = axs[0].get_legend_handles_labels()
    fig.legend(h, l, loc='lower center', bbox_to_anchor=(0.5, 0.98), ncol=5, frameon=False)
    save(fig, 'fig_rl_learning_curves')


# ------------------------------------------------------------------------------------------- 2. climb limits
def climb_tables_figs():
    cfg = yaml.safe_load(open(YAML)); SOURCES['climb'] = [YAML, 'reconfig_core.climb_limit_from_motor']
    var = [('jgb37_520_12v_330rpm', 'JGB37-520 330 rpm (catalogue eta)', C_VERM, '-'),
           ('jgb37_520_12v_330rpm_eta06', 'JGB37-520 330 rpm, eta 0.6 (what-if)', C_VERM, ':'),
           ('jgb37_520_12v_107rpm_enc', 'JGB37-520 107 rpm enc.', C_GREEN, '-'),
           ('ga37_555_12v_200rpm_enc', 'GA37-555 200 rpm (placeholder)', C_GOLD, '--'),
           ('gm37_555pm_12v_250rpm_enc', 'GM37-555PM 250 rpm (sim default)', C_BLUE, '-'),
           ('gm37_555pm_12v_160rpm_enc', 'GM37-555PM 160 rpm', C_BLUE, '--')]
    rows = []
    fig, ax = plt.subplots(figsize=(COL_W, 2.0))
    for v, lab, col, ls in var:
        if v not in cfg['variants']:
            continue
        for mass in (14.96, 16.3):
            r = dict(variant=v, label=lab, mass_kg=mass, source=cfg['variants'][v].get('uncalibrated', ''))
            for spd in (0.0, 0.1, 0.3, 0.5, 0.75):
                th, info = rc.climb_limit_from_motor(cfg, v, mass=mass, v=spd)
                r['climb_deg_at_%.2f' % spd] = round(th, 1)
            r['stall_tau_nm'] = info['stall_tau_nm']; r['eta'] = info['eta']
            rows.append(r)
        cur = rc.climb_curve_from_motor(cfg, v, mass=14.96, v_max=1.0)
        a = np.array(cur)
        ax.plot(a[:, 0], a[:, 1], color=col, ls=ls, label=lab)
    ax.axhline(math.degrees(math.atan(0.8)) - 2, color=C_GREY, lw=0.8, ls='-.')
    ax.text(0.02, math.degrees(math.atan(0.8)) - 2 + 0.6, 'grip cap atan(0.8) - 2 deg', ha='left', fontsize=6,
            color='#444444')
    ax.set_xlabel('ground speed (m/s)'); ax.set_ylabel('motor-limited climb (deg)')
    ax.set_xlim(0, 1.0); ax.set_ylim(0, 45)
    ax.legend(frameon=False, fontsize=5.8, loc='upper center', bbox_to_anchor=(0.45, -0.22), ncol=2)
    save(fig, 'fig_climb_limit_vs_speed')
    cols = ['variant', 'label', 'source', 'mass_kg', 'eta', 'stall_tau_nm'] + ['climb_deg_at_%.2f' % s for s in
                                                                             (0.0, 0.1, 0.3, 0.5, 0.75)]
    write_table('motor_climb_limits', rows, cols, 'Motor-derived climb limit (reconfig_core.climb_limit_from_motor; MODEL)',
                notes=['Pure function of motor_model.yaml: no simulation. 0.00 m/s = hold (stall line).',
                       'All motor constants are datasheet/placeholder values (yaml `uncalibrated`), not bench fits.',
                       'Grip (atan mu), tip and gearbox back-drive caps are NOT applied here; the policy applies them on top. 90.0 = asin clipped at 1: the motor out-pulls gravity, so grip (36.7 deg at mu 0.8) is the real limit.',
                       '14.96 kg = URDF base; 16.3 kg = with the large battery (reconfig_core CLIMB_FALLBACK comment). Check the URDF mass before quoting.'])


# ------------------------------------------------------------------------------------------- 3. stuck wheel
def stuck_tables_figs():
    rows = []
    for f, ver in ((os.path.join(SW, 'results.csv'), 'pre-v3'), (os.path.join(SW, 'results_v3.csv'), 'v3')):
        if not os.path.exists(f):
            continue
        SOURCES.setdefault('stuck', []).append(f)
        for r in csv.DictReader(open(f)):
            r['ver'] = r.get('ver') or ver; rows.append(r)
    cols = ['ver', 'motor', 'course', 'strategy', 'trapped', 'depth_est', 'success', 't_escape', 'sub', 'peak_roll',
            'peak_pitch', 'peak_i_motor', 'energy_j', 'exit', 'reason']
    write_table('stuck_wheel_pilot', rows, cols, 'Gazebo stuck-wheel pilot (SIMULATION, n = 1 per cell)',
                notes=['P30/P45/P60 = pothole lanes (nominal 30/45/60 mm); SOFT = soil-model pocket (robot was not trapped there).',
                       'base = current mission_bt chain (reverse 5 s, push-pull 10 s, unload+reverse 14 s, traction vector 14 s); '
                       'escape = stuck_escape.py (orient, lean, tripod, check, pull, place, restore, verify).',
                       'energy_j = battery energy over the whole trial incl. 22 W electronics (not escape-only).',
                       'One trial per cell: these are existence proofs, not rates. The GM37-555 (sim default) rows are still running.'])
    # fig: outcome grid + time / energy for the trapped rows
    t = [r for r in rows if r['trapped'] == '1' and r['ver'] == 'pre-v3']
    if not t:
        return
    fig, axs = plt.subplots(1, 2, figsize=(COL_W * 2, 1.75))
    labels, xs = [], []
    for i, m in enumerate(('m330', 'm107enc')):
        for j, c in enumerate(('P30', 'P45', 'P60')):
            labels.append(c)
            for k, (s, col, mk) in enumerate((('base', C_VERM, 's'), ('escape', C_BLUE, 'o'))):
                r = [q for q in t if q['motor'] == m and q['course'] == c and q['strategy'] == s]
                x = i * 3.6 + j + (k - 0.5) * 0.3
                if not r:
                    if k == 0:
                        axs[0].text(i * 3.6 + j, 0.5, 'not\ntrapped', ha='center', va='center', fontsize=6, color='#333333')
                    continue
                r = r[0]; ok = r['success'] == '1'
                axs[0].scatter([x], [1 if ok else 0], marker=mk, s=28, facecolors=col if ok else 'white',
                               edgecolors=col, linewidths=1.2, zorder=3,
                               label=({'base': 'rolling chain (base)', 'escape': 'lift-tripod escape'}[s]
                                      if (i, j) == (0, 0) else None))
                if ok:
                    axs[1].bar([x], [float(r['t_escape'])], width=0.28, color=col, edgecolor='white', linewidth=0.5)
                else:
                    axs[1].text(x, 0.5, 'fail', rotation=90, ha='center', va='bottom', fontsize=6, color='#333333')
            xs.append(i * 3.6 + j)
    for ax in axs:
        ax.set_xticks(xs); ax.set_xticklabels(labels); ax.grid(axis='x', visible=False)
        for i, mlab in enumerate(('330 rpm motor', '107 rpm enc. motor')):
            ax.text(i * 3.6 + 1, -0.25, mlab, transform=ax.get_xaxis_transform(), ha='center', va='top', fontsize=7)
    axs[0].set_yticks([0, 1]); axs[0].set_yticklabels(['stuck', 'escaped']); axs[0].set_ylim(-0.5, 1.6)
    axs[0].set_title('(a) outcome (filled = success)', loc='left')
    axs[0].legend(frameon=False, loc='upper center', ncol=2, fontsize=6.5)
    axs[1].set_ylabel('time to escape (s)'); axs[1].set_title('(b) time to escape, successful trials', loc='left')
    save(fig, 'fig_stuck_wheel_pilot')


# ------------------------------------------------------------------------------------------- 4. reconfig mixed course
def reconfig_tables():
    rows = []
    for f in sorted(glob.glob(os.path.join(RB, 'mixed*.csv'))):
        if 'invalid' in f or 'partial' in f:
            continue
        SOURCES.setdefault('reconfig', []).append(f)
        for r in csv.DictReader(open(f)):
            if r.get('valid', '1') in ('0',):
                continue
            r['file'] = os.path.basename(f); rows.append(r)
    cols = ['file', 'mode', 'rep', 'outcome', 'success', 'x_end', 'min_margin', 'peak_roll', 'peak_pitch',
            'min_gap_clear_mm', 'slip_onsets', 'stuck_onsets', 'blocked_onsets', 'bt_stuck', 'impassable', 'margin_crit']
    write_table('reconfig_mixed_pilot', rows, cols,
                'Gazebo mixed course (gap, rock, 25 deg side slope, ditch), JGB37-520 330 rpm motor (SIMULATION, 11 Dec)',
                notes=['No mode finished the course with the 330 rpm motor (drive torque limited); x_end = progress (m).',
                       'Superseded by the policyfix code and the GM37-555 default; these rows motivate the motor-aware design but '
                       'are NOT the paper results. Re-run requested in PLAN.md.',
                       'min_gap_clear_mm < 0 = collision with the passage walls (fixed widths too wide).'])


# ------------------------------------------------------------------------------------------- 5. RTF
def rtf_tables_figs():
    SOURCES['rtf'] = [os.path.join(H, 'swerve_metrics/masqiller_tests/results/rtf_interim.md')]
    rows = [dict(run='b1_base', change='baseline', rtf=0.147, cpu_s_per_sim_s=24.2, gz=4.5, python=18.7),
            dict(run='b1_fast', change='EventsExecutor (all rclpy nodes)', rtf=0.240, cpu_s_per_sim_s=13.1, gz=4.3, python=7.8),
            dict(run='b1_both', change='+ /clock throttled to 200 Hz', rtf=0.292, cpu_s_per_sim_s=8.7, gz=3.7, python=4.3)]
    write_table('rtf_interim', rows, ['run', 'change', 'rtf', 'cpu_s_per_sim_s', 'gz', 'python'],
                'Gazebo + ROS 2 real-time factor, reconf demo world (single runs, loaded machine)',
                notes=['Copied from masqiller_tests/results/rtf_interim.md (24 Dec). One run each on a machine loaded by other '
                       'agents: no variance estimate yet; behavioural equivalence (same trajectory) not yet validated.'])
    fig, axs = plt.subplots(1, 2, figsize=(COL_W, 1.6))
    x = np.arange(3); lab = ['base', '+Events-\nExecutor', '+clock\n200 Hz']
    axs[0].bar(x, [r['rtf'] for r in rows], color=C_BLUE, width=0.6, edgecolor='white')
    for xi, r in zip(x, rows):
        axs[0].text(xi, r['rtf'] + 0.005, '%.2f' % r['rtf'], ha='center', va='bottom', fontsize=6.5)
    axs[0].set_ylabel('real-time factor'); axs[0].set_ylim(0, 0.36)
    axs[1].bar(x, [r['gz'] for r in rows], color=C_GOLD, width=0.6, edgecolor='white', label='gz server')
    axs[1].bar(x, [r['python'] for r in rows], bottom=[r['gz'] for r in rows], color=C_GREEN, width=0.6,
               edgecolor='white', label='Python nodes')
    axs[1].set_ylabel('CPU-s per sim-s'); axs[1].set_ylim(0, 31); axs[1].legend(frameon=False, fontsize=6, loc='upper right')
    for ax in axs:
        ax.set_xticks(x); ax.set_xticklabels(lab, fontsize=6); ax.grid(axis='x', visible=False)
    fig.tight_layout(w_pad=1.0)
    save(fig, 'fig_rtf_interim')


if __name__ == '__main__':
    os.makedirs(TAB, exist_ok=True); os.makedirs(FIG, exist_ok=True)
    rl_tables_figs(); climb_tables_figs(); stuck_tables_figs(); reconfig_tables(); rtf_tables_figs()
    json.dump(SOURCES, open(os.path.join(TAB, 'SOURCES.json'), 'w'), indent=1)
    for f in sorted(os.listdir(FIG)):
        print('%-40s %7.1f kB' % (f, os.path.getsize(os.path.join(FIG, f)) / 1024))
