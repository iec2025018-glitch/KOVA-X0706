"""FROZEN 10 Dec version (CAD robot, 14.96 kg, before the electronics update); see rq1_envelope.py for the current one."""
"""RQ1 first analysis: when does widening / lowering the masqiller pay off on a side slope?
Inputs (all measured in sim or from config, see RQ1_ANALYSIS.md):
  A7 tilt table: CoG heights per lift, contact track, spring losses per width.
  A6 grip presets: mu per surface (literature, uncalibrated).
  Motor model: 4 W width / lift actuators.
Limit on a side slope = min(tip limit - safety margin, slide limit atan(mu))."""
import json, math, os
import numpy as np
import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
plt.rcParams['text.parse_math'] = False
H = os.path.dirname(os.path.abspath(__file__))
a7 = json.load(open(os.path.expanduser('~/swerve_metrics/masqiller_tests/a7/a7_results.json')))
rows = a7['cog']['rows']
cog = {r['ride_height']: r['cog_z_above_ground'] for r in rows}          # 0, .04, .08 -> m
tracks = sorted({r['track_m'] for r in rows})                             # 0.236, 0.476, 0.692
loss_pts = dict(zip(tracks, [5.3, 1.9, 1.4]))                            # A7 spring loss, sideways (deg)
MARGIN = 10.0                                                             # deg kept in reserve (guard warns at 15, stops at 5)
MU = {'granite': 0.85, 'asphalt': 0.80, 'packed dirt': 0.60, 'wet concrete': 0.55, 'gravel': 0.50,
      'grass': 0.40, 'sand': 0.35, 'wet grass': 0.22}
def tip(track, lift):
    loss = np.interp(track, tracks, [loss_pts[t] for t in tracks])
    return math.degrees(math.atan2(track / 2, cog[lift])) - loss
# check against the A7 measured table
A7_TIP = {(0.236, 0.0): 28.4, (0.236, 0.04): 25.8, (0.236, 0.08): 23.5, (0.476, 0.0): 51.6, (0.476, 0.04): 49.0,
          (0.476, 0.08): 46.6, (0.692, 0.0): 61.7, (0.692, 0.04): 59.5, (0.692, 0.08): 57.4}
err = max(abs(tip(t, l) - v) for (t, l), v in A7_TIP.items())
W = np.linspace(tracks[0], tracks[-1], 229)
out = {'check_max_err_deg': round(err, 2), 'margin_deg': MARGIN, 'surfaces': {}}
for s, mu in MU.items():
    slide = math.degrees(math.atan(mu)); d = {'mu': mu, 'slide_limit_deg': round(slide, 1)}
    for lift in (0.0, 0.04, 0.08):
        safe = np.array([tip(w, lift) - MARGIN for w in W])
        lim = np.minimum(safe, slide)
        need = W[np.argmax(safe >= slide)] if (safe >= slide).any() else None
        d[f'lift{int(lift*1000)}'] = {'narrow_limit_deg': round(float(lim[0]), 1), 'mid_limit_deg': round(float(np.interp(0.476, W, lim)), 1),
                                    'wide_limit_deg': round(float(lim[-1]), 1),
                                    'track_where_grip_takes_over_mm': None if need is None else round(float(need) * 1000)}
    out['surfaces'][s] = d
# reconfiguration cost: per side 0.12 m narrow->mid at an assumed 0.05 m/s arm speed, 4 W belt motor
t_w = 0.12 / 0.05; e_w = 4.0 * t_w; t_l = 0.08 / 0.012; e_l = 4 * 4.0 * t_l
# driving cost estimate: rolling resistance 0.05 on grass, 0.3 m/s, motor+driver 50 %, 4 x 0.08 A no-load at 11.1 V
p_roll = 0.05 * 14.96 * 9.81 * 0.3 / 0.5 + 4 * 0.08 * 11.1; e_m = p_roll / 0.3
out['cost'] = {'widen_narrow_to_mid_s': t_w, 'widen_J': e_w, 'all_lifts_0_to_80mm_s': round(t_l, 1), 'lifts_J': round(e_l),
               'drive_J_per_m_estimate': round(e_m), 'widen_equals_drive_m': round(e_w / e_m, 2)}
json.dump(out, open(f'{H}/rq1_envelope_10dec.json', 'w'), indent=1)
# ---- figure: safe side slope vs track, three lifts; surface slide limits as reference lines
fig, ax = plt.subplots(figsize=(7.2, 4.3), dpi=150)
cols = {0.0: '#3a6ea5', 0.04: '#d9822b', 0.08: '#5a8f3d'}
for lift, c in cols.items():
    ax.plot(W * 1000, [tip(w, lift) - MARGIN for w in W], color=c, lw=2, label=f'tip limit − {MARGIN:.0f}°, lift {int(lift*1000)} mm')
for s, mu in MU.items():
    sl = math.degrees(math.atan(mu)); ax.axhline(sl, color='#888', lw=0.8, ls=(0, (4, 3)))
    ax.text(700, sl, f' {s} (μ {mu})', va='center', fontsize=7, color='#444')
for t, name in zip(tracks, ['narrow', 'mid', 'wide']):
    ax.axvline(t * 1000, color='#ccc', lw=0.6); ax.text(t * 1000 + (4 if name == 'narrow' else 0), 3, name, ha='left' if name == 'narrow' else ('right' if name == 'wide' else 'center'), fontsize=7, color='#555')
ax.set_xlim(230, 700); ax.set_ylim(0, 55)
ax.set_xlabel('Track width at the contacts (mm)'); ax.set_ylabel('Steepest safe side slope (°)')
ax.set_title('Side slope: the robot tips (coloured) or slides (grey), whichever comes first', fontsize=9.5, loc='left')
for k in ('top', 'right'): ax.spines[k].set_visible(False)
ax.legend(fontsize=7, frameon=False, loc='upper left')
fig.tight_layout(); fig.savefig(f'{H}/rq1_envelope_10dec.png'); print(json.dumps(out, indent=1))
