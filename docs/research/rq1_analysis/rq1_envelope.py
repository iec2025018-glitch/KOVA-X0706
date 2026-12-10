"""RQ1 analysis: when does widening / lowering the masqiller pay off on a side slope?

11 Dec electronics update. The tip limits now come straight from the URDF the sim spawns, through the A7-validated
spring model (masqiller_description/scripts/tip_model.py, the same code the stability guard runs at start-up):
  small  electronics:=true battery:=small (3S 2200 mAh, centre pocket)  15.38 kg  <- the baseline from 11 Dec
  large  electronics:=true battery:=large (3S 5000 mAh, side pocket)    15.59 kg
  old    the 10 Dec CAD robot (14.96 kg), for comparison
Side-slope tip = min(left, right) of the "springs, wheel-centre contact" tip (a real tyre; the conservative A7 column),
on a 5 mm width grid instead of the 10 Dec linear interpolation between three widths.
Inputs: A6 grip presets (literature mu), motor model 4 W width / lift actuators.
Limit on a side slope = min(tip limit - safety margin, slide limit atan(mu)).
The frozen 10 Dec version is rq1_envelope_10dec.py (-> rq1_envelope_10dec.json / .png)."""
import json
import math
import os
import subprocess
import sys

import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
plt.rcParams['text.parse_math'] = False
H = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.expanduser('~/ros2_ws/src/masqiller_description/scripts'))
import tip_model  # noqa: E402

UDIR = os.path.expanduser('~/swerve_metrics/masqiller_tests/a7/elec_update')
ROBOTS = {'old': ('v1', 'false', 'small'), 'small': ('v2', 'true', 'small'), 'large': ('v2', 'true', 'large')}
MARGIN = 10.0                                                             # deg kept in reserve (guard warns at 15, stops at 5)
MU = {'granite': 0.85, 'asphalt': 0.80, 'packed dirt': 0.60, 'wet concrete': 0.55, 'gravel': 0.50,
      'grass': 0.40, 'sand': 0.35, 'wet grass': 0.22}
LIFTS = (0.0, 0.04, 0.08)
WOFF = np.round(np.arange(-0.120, 0.1081, 0.005), 4)
WOFF[-1] = 0.108


def urdf(tag):
    mount, el, bat = ROBOTS[tag]
    p = os.path.join(UDIR, f'urdf_{mount}_{el}_{bat}.urdf')
    if not os.path.exists(p):
        pre = subprocess.run(['ros2', 'pkg', 'prefix', 'masqiller_description'], capture_output=True, text=True).stdout.strip()
        with open(p, 'w') as f:
            subprocess.run(['xacro', f'{pre}/share/masqiller_description/urdf/masqiller.urdf.xacro', 'sim:=true',
                            f'sensor_mount:={mount}', f'electronics:={el}', f'battery:={bat}'], stdout=f, check=True)
    return open(p).read()


models = {t: tip_model.TipModel(urdf(t)) for t in ROBOTS}
track = {t: [] for t in ROBOTS}
side = {t: {h: [] for h in LIFTS} for t in ROBOTS}
for t, m in models.items():
    for w in WOFF:
        c = m._contacts(m._static(float(w), 0.0)[2], np.array([0, 0, 1.0]))
        track[t].append(c['front_left'][1] - c['front_right'][1])
        for h in LIFTS:
            side[t][h].append(min(m.tip_deg(float(w), h, '+y'), m.tip_deg(float(w), h, '-y')))
TR = np.array(track['small'])                                             # contact track (m); same for every robot
# check: the 10 Dec A7 table (roll right, springs centre) is reproduced by the 'old' robot
A7_TIP = {(-0.12, 0.0): 28.4, (-0.12, 0.04): 25.8, (-0.12, 0.08): 23.5, (0.0, 0.0): 51.6, (0.0, 0.04): 49.0,
          (0.0, 0.08): 46.6, (0.108, 0.0): 61.7, (0.108, 0.04): 59.5, (0.108, 0.08): 57.4}
err = max(abs(models['old'].tip_deg(w, h, '-y') - v) for (w, h), v in A7_TIP.items())


def envelope(tag):
    d0 = {}
    for s, mu in MU.items():
        slide = math.degrees(math.atan(mu))
        d = {'mu': mu, 'slide_limit_deg': round(slide, 1)}
        for lift in LIFTS:
            safe = np.array(side[tag][lift]) - MARGIN
            lim = np.minimum(safe, slide)
            need = TR[np.argmax(safe >= slide)] if (safe >= slide).any() else None
            d[f'lift{int(lift * 1000)}'] = {
                'narrow_limit_deg': round(float(lim[0]), 1),
                'mid_limit_deg': round(float(np.interp(0.476, TR, lim)), 1),
                'wide_limit_deg': round(float(lim[-1]), 1),
                'track_where_grip_takes_over_mm': None if need is None else round(float(need) * 1000)}
        d0[s] = d
    return d0


out = {'version': '11 Dec 2026 electronics update', 'baseline_robot': 'small',
       'masses_kg': {t: round(m.mass, 3) for t, m in models.items()},
       'cog_lift0_mm': {t: [round(1e3 * v, 1) for v in m.cog(0.0, 0.0)] for t, m in models.items()},
       'check_old_vs_A7_table_max_err_deg': round(err, 2), 'margin_deg': MARGIN,
       'side_tip_deg': {t: {f'lift{int(h * 1000)}': {'narrow': round(side[t][h][0], 1), 'mid': round(float(np.interp(0.476, TR, side[t][h])), 1),
                                                       'wide': round(side[t][h][-1], 1)} for h in LIFTS} for t in ROBOTS},
       'surfaces': envelope('small'), 'surfaces_large_battery': envelope('large'), 'surfaces_old_robot': envelope('old')}
# reconfiguration cost: per side 0.12 m narrow->mid at an assumed 0.05 m/s arm speed, 4 W belt motor
t_w = 0.12 / 0.05
e_w = 4.0 * t_w
t_l = 0.08 / 0.012
e_l = 4 * 4.0 * t_l
# driving cost estimate: rolling resistance 0.05 on grass, 0.3 m/s, motor+driver 50 %, 4 x 0.08 A no-load at 11.1 V
p_roll = 0.05 * models['small'].mass * 9.81 * 0.3 / 0.5 + 4 * 0.08 * 11.1
e_m = p_roll / 0.3
out['cost'] = {'widen_narrow_to_mid_s': t_w, 'widen_J': e_w, 'all_lifts_0_to_80mm_s': round(t_l, 1), 'lifts_J': round(e_l),
               'drive_J_per_m_estimate': round(e_m), 'widen_equals_drive_m': round(e_w / e_m, 2)}
json.dump(out, open(f'{H}/rq1_envelope.json', 'w'), indent=1)

# ---- figure: safe side slope vs track, three lifts (2200 mAh robot solid, 10 Dec robot thin dashed); slide limits grey
fig, ax = plt.subplots(figsize=(7.2, 4.3), dpi=150)
cols = {0.0: '#3a6ea5', 0.04: '#d9822b', 0.08: '#5a8f3d'}
for lift, c in cols.items():
    ax.plot(TR * 1000, np.array(side['small'][lift]) - MARGIN, color=c, lw=2,
            label=f'tip limit − {MARGIN:.0f}°, lift {int(lift * 1000)} mm (with electronics, 2200 mAh)')
    ax.plot(TR * 1000, np.array(side['old'][lift]) - MARGIN, color=c, lw=0.8, ls=(0, (2, 2)))
ax.plot([], [], color='#555', lw=0.8, ls=(0, (2, 2)), label='10 Dec robot (no electronics)')
for s, mu in MU.items():
    sl = math.degrees(math.atan(mu))
    ax.axhline(sl, color='#888', lw=0.8, ls=(0, (4, 3)))
    ax.text(700, sl, f' {s} (μ {mu})', va='center', fontsize=7, color='#444')
for t, name in zip((0.236, 0.476, 0.692), ['narrow', 'mid', 'wide']):
    ax.axvline(t * 1000, color='#ccc', lw=0.6)
    ax.text(t * 1000 + (4 if name == 'narrow' else 0), 3, name,
            ha='left' if name == 'narrow' else ('right' if name == 'wide' else 'center'), fontsize=7, color='#555')
ax.set_xlim(230, 700)
ax.set_ylim(0, 55)
ax.set_xlabel('Track width at the contacts (mm)')
ax.set_ylabel('Steepest safe side slope (°)')
ax.set_title('Side slope: the robot tips (coloured) or slides (grey), whichever comes first (11 Dec, with electronics)',
             fontsize=9, loc='left')
for k in ('top', 'right'):
    ax.spines[k].set_visible(False)
ax.legend(fontsize=6.5, frameon=False, loc='upper left')
fig.tight_layout()
fig.savefig(f'{H}/rq1_envelope.png')
print(json.dumps({k: v for k, v in out.items() if k not in ('surfaces_large_battery', 'surfaces_old_robot')}, indent=1))
