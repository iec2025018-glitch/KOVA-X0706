#!/usr/bin/env python3
"""Plots + summary of the soil sim tests: results/results_<TAG>.json -> fig_sim_dp_slip.png, fig_sim_strip.png, sim_summary.json.
Usage: python3 plot_sim.py TAG [TAG2 ...]   (first TAG = main run)."""
import csv
import json
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.expanduser('~/ros2_ws/src/swerve_sim_env/scripts/roboterrain'))
import terramechanics as tm  # noqa: E402
import yaml  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
RES = os.path.join(HERE, 'results')
ZONES = yaml.safe_load(open(os.path.join(HERE, 'soil_zones.yaml')))
BEDS = {z['name']: z for z in ZONES['zones']}
WT = (14.96 + 0.42) * tm.G     # runs before 11 Dec (battery small); newer results carry mass_kg (soil_tests.py)


def soil_obj(name):
    if name in ZONES.get('soils', {}):
        d = dict(ZONES['soils'][name])
        return tm.replace(tm.SOILS[d.pop('base')], name=name, **d)
    return tm.SOILS[name]


def main(tags):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    runs = {t: json.load(open(os.path.join(RES, f'results_{t}.json'))) for t in tags}
    main_run = runs[tags[0]]
    global WT
    WT = float(main_run.get('mass_kg', WT / tm.G)) * tm.G
    summ = {}
    dp = main_run['tests'].get('dp', {})
    if dp:
        beds = [b for b in dp if b != 'rigid']
        fig, axs = plt.subplots(1, len(beds), figsize=(4.2 * len(beds), 4.0), squeeze=False)
        for ax, bed in zip(axs[0], beds):
            soil = soil_obj(BEDS[bed]['soil'])
            ss = np.linspace(-0.2, 0.97, 30)
            Wn = WT / 4
            dpm = [4 * tm.solve(Wn, float(s), soil, tm.Wheel()).DP / WT for s in ss]
            ax.plot(ss, dpm, 'k-', label='model: 4 DP(s) / W_tot')
            errs = []
            for t, run in runs.items():
                rows = run['tests'].get('dp', {}).get(bed, [])
                xs = [r['slip'] for r in rows]
                ys = [r['k'] for r in rows]
                ax.plot(xs, ys, 'o', label=f'sim {t}: applied drawbar k vs measured slip')
                for r in rows:
                    if r.get('s_model') is not None and r['slip'] == r['slip']:
                        errs.append(r['slip'] - r['s_model'])
                    elif r['slip'] == r['slip']:
                        errs.append(None)
                if t == tags[0]:
                    summ[bed] = dict(points=[(r['k'], r['slip'], r.get('s_model'), r['v']) for r in rows],
                                     rmse_slip=(float(np.sqrt(np.mean(np.square([e for e in errs if e is not None]))))
                                                if any(e is not None for e in errs) else None),
                                     n_model_stall=sum(e is None for e in errs))
            ax.set_title(f'{bed} ({soil.name})', fontsize=9)
            ax.set_xlabel('slip s')
            ax.set_ylabel('drawbar pull / W_tot')
            ax.set_xlim(-0.25, 1.02)
            ax.grid(alpha=0.3)
            ax.legend(fontsize=6)
        fig.suptitle('soil_contact in Gazebo vs standalone model: drawbar pull - slip (masqiller, 4 wheels)', fontsize=10)
        fig.tight_layout()
        fig.savefig(os.path.join(HERE, 'fig_sim_dp_slip.png'), dpi=130)
    # strip trace
    tr = os.path.join(RES, f'trace_{tags[0]}.csv')
    if os.path.exists(tr):
        rows = [r for r in csv.DictReader(open(tr)) if r['label'] == 'strip']
        if rows:
            t = np.array([float(r['t']) for r in rows])
            t -= t[0]
            fig, ax = plt.subplots(3, 1, figsize=(7, 7), sharex=True)
            ax[0].plot(t, [float(r['x']) for r in rows], label='x (m)')
            ax[0].plot(t, [math.degrees(float(r['yaw'])) / 10 for r in rows], label='yaw / 10 (deg)')
            for c in ('front_left', 'rear_left'):
                ax[1].plot(t, [float(r[f's_{c}']) if r[f's_{c}'] else np.nan for r in rows], label=f'slip {c}')
                ax[2].plot(t, [float(r[f'z_mm_{c}']) if r[f'z_mm_{c}'] else np.nan for r in rows], label=f'model z {c} (mm)')
                ax[2].plot(t, [float(r[f'passes_{c}']) * 5 if r[f'passes_{c}'] else np.nan for r in rows], '--',
                           label=f'passes x5 {c}')
            for a in ax:
                a.grid(alpha=0.3)
                a.legend(fontsize=7)
            ax[2].set_xlabel('t (s)')
            fig.suptitle('RQ2 case: left wheels in loose sand, right wheels on rigid floor', fontsize=10)
            fig.tight_layout()
            fig.savefig(os.path.join(HERE, 'fig_sim_strip.png'), dpi=130)
    json.dump(dict(dp=summ, rest=main_run['tests'].get('rest'), slope=main_run['tests'].get('slope'),
                   strip={k: v for k, v in main_run['tests'].get('strip', {}).items() if k != 'segments'}),
              open(os.path.join(HERE, f'sim_summary_{tags[0]}.json'), 'w'), indent=1)
    print(json.dumps(summ, indent=1))


if __name__ == '__main__':
    main(sys.argv[1:])
