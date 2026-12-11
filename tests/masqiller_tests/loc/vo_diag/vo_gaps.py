import sys, math, numpy as np
L='/home/asus_kash/swerve_metrics/masqiller_tests/loc'; sys.path.insert(0, L)
import analyze
gt, pose, tw, info, *_ = analyze.load(f'{L}/data/dev2.jsonl')
vi = info['/visual_odom/info']
ts = np.array([r['t'] for r in vi]); print('processed frames', len(ts), 'span', ts[0], ts[-1], 'ok', sum(r['ok'] for r in vi))
g = np.diff(ts); print('gap between processed frames: median %.2f s, mean %.2f, p90 %.2f, max %.1f; frac<=0.15s %.2f' % (np.median(g), g.mean(), np.percentile(g, 90), g.max(), np.mean(g <= 0.15)))
print('expected at 10 Hz:', int((ts[-1]-ts[0])*10)+1)
yaw = np.unwrap(gt[:, 6])
okt = ts[[r['ok'] for r in vi]]
# yaw turned by GT while VO published vs not (each published frame covers [t-dt, t])
cov = 0.0
for r in vi:
    if r['ok']:
        cov += abs(np.interp(r['t'], gt[:,0], yaw) - np.interp(r['t']-r['dt'], gt[:,0], yaw))
tot = abs(np.diff(yaw[(gt[:,0]>=ts[0])&(gt[:,0]<=ts[-1])])).sum()
print('GT |yaw| turned %.0f deg, of which inside published VO steps %.0f deg (%.0f%%)' % (math.degrees(tot), math.degrees(cov), 100*cov/tot))
