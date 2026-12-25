#!/usr/bin/env python3
"""fig_ablation_progress.py (25 Dec 19:20): position along the reconf course (x, m) vs sim time for the reconfiguration
ablation (risk_suite runs ABL_<mode>, _r2 and _r3, n = 3 each, all fixes 34-38 live).
Out-and-back: out to x ~24 m, back to 0. Fixed = home width + lift, no terrain-driven reconfiguration (and no terrain
speed limits)."""
import csv, os, math
import matplotlib; matplotlib.use('Agg')
import matplotlib.pyplot as plt
RS = os.path.expanduser('~/swerve_metrics/masqiller_tests/risk_suite/runs')
runs = [('ABL_anticipatory', 'anticipatory (plans ahead)', '#1f5fbf', '-'),
        ('ABL_reactive', 'reactive (short reach)', '#d17a00', '-'),
        ('ABL_fixed', 'fixed width + lift', '#7a7a7a', '-'),
        ('ABL_anticipatory_r2', None, '#1f5fbf', ':'), ('ABL_reactive_r2', None, '#d17a00', ':'),
        ('ABL_fixed_r2', None, '#7a7a7a', ':'),
        ('ABL_anticipatory_r3', None, '#1f5fbf', '--'), ('ABL_reactive_r3', None, '#d17a00', '--'),
        ('ABL_fixed_r3', None, '#7a7a7a', '--')]
fig, ax = plt.subplots(figsize=(6.4, 3.8), dpi=150)
for tag, lab, c, ls in runs:
    t, x = [], []
    for r in csv.DictReader(open(os.path.join(RS, tag, 'mon.csv'))):
        try:
            ti, xi = float(r['t_sim']), float(r['x'])
        except ValueError:
            continue
        if not math.isnan(xi): t.append(ti); x.append(xi)
    ax.plot(t, x, color=c, lw=2 if lab else 1.5, ls=ls, label=lab)
    if lab:
        ax.annotate(lab.split(' (')[0], (t[-1], x[-1]), xytext=(4, 0), textcoords='offset points', fontsize=8,
                    color='#333333', va='center')
ax.axhline(24.3, color='#cccccc', lw=0.8); ax.text(2, 24.8, 'far end of the course', fontsize=8, color='#666666')
ax.set_xlim(0, 225); ax.set_ylim(-1, 27)
ax.set_xlabel('sim time (s)'); ax.set_ylabel('position along the course (m)')
ax.set_title('Reconfiguration ablation, reconf course out-and-back, n = 3 per mode', fontsize=10)
for s in ('top', 'right'): ax.spines[s].set_visible(False)
ax.grid(axis='y', color='#e6e6e6', lw=0.8); ax.set_axisbelow(True)
ax.legend(frameon=False, fontsize=8, loc='upper left', bbox_to_anchor=(0.53, 0.82), title='solid = run 1, dotted / dashed = repeats', title_fontsize=7, alignment='left')
fig.tight_layout(); fig.savefig('fig_ablation_progress.png'); print('fig_ablation_progress.png')
