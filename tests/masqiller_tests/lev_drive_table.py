"""Summarise results/ld_*.txt (lev_drive.py reports) as a markdown table."""
import glob, json, os, sys
P = os.path.expanduser('~/swerve_metrics/masqiller_tests/results')
print('| Run | Rest spread / pitch | Drive spread mean / max (mm) | Drive abs roll mean / max | Drive abs pitch mean / max | Tracking % (phases) | Lifts moved during drive (mm) | Modes during drive | 10 s after stop: spread, roll, pitch | Tip |')
print('|---|---|---|---|---|---|---|---|---|---|')
for f in sys.argv[1:] or sorted(glob.glob(P + '/ld_*.txt')):
    line = [l for l in open(f) if l.startswith('REPORT ')]
    if not line: print(f'| {os.path.basename(f)[:-4]} | no report |'); continue
    r = json.loads(line[0][7:]); d = r['drive']; a = r['after_stop_10s']
    trk = ' / '.join(str(p['tracking_pct']) for p in r['phases'].values())
    print(f"| {os.path.basename(f)[:-4]} | {r['rest']['spread_mm']} mm / {r['rest']['pitch']}° | {d['spread_mean']} / {d['spread_max']} | "
          f"{d['roll_mean']}° / {d['roll_max']}° | {d['pitch_mean']}° / {d['pitch_max']}° | {trk} | {d['lift_move_mm']} | "
          f"{', '.join(f'{k} {v:.0%}' for k, v in d['modes'].items())} | {a['spread_mm']} mm, {a['roll']}°, {a['pitch']}° | {'YES' if r['tip'] else 'no'} |")
