"""final_eval_mt.py episode layout (n = 200 per task, seed 4242, odd slots on Yosemite) re-run with the FIXED env,
Yosemite-patch tasks only; uses final_eval_mt.job itself. -> CSV rows like mt_final_episodes.csv (+ code hash)."""
import os, sys, csv, time
os.environ.setdefault('OMP_NUM_THREADS', '1')
MJD = os.path.expanduser('~/swerve_metrics/fastsim/mujoco'); sys.path.insert(0, MJD)
import final_eval_mt as F
out = sys.argv[1]; pol = os.path.expanduser('~/swerve_metrics/rl_runs/mt/best_policy.npz'); code = F.code_hash()
new = not os.path.exists(out); w = csv.writer(open(out, 'a'))
keys = ['task','controller','episode','seed','motor','yosemite','patch','difficulty','ditch_width_mm','depth_mm','outcome','success','time_s','ret']
if new: w.writerow(keys + ['code'])
for task in sys.argv[2].split(','):
    for ctrl in sys.argv[3].split(','):
        t0 = time.time(); rows = F.job((task, ctrl, pol, 200, 4242))
        for r in rows: w.writerow([r[k] for k in keys] + [code])
        sys.stdout.write('%s %s %.0fs\n' % (task, ctrl, time.time() - t0)); sys.stdout.flush()
