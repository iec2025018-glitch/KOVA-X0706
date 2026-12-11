"""Per-tick detector dump of one scenario under the timing replay.
python3 dump_timing.py <file.jsonl> <motor> <scenario> <seed> <x: 0|1|2> <t0> <t1> [keep=js,imu,ekf] [params json]"""
import sys, os
sys.path.insert(0, os.path.expanduser('~/swerve_metrics/masqiller_tests/slip'))
sys.path.insert(0, os.path.expanduser('~/swerve_metrics/research/timing_model'))
import analyze as A
from slip_timing_replay import shift_rows
f, motor, scen, seed, x, t0, t1 = sys.argv[1], sys.argv[2], sys.argv[3], int(sys.argv[4]), float(sys.argv[5]), float(sys.argv[6]), float(sys.argv[7])
keep = set((sys.argv[8] if len(sys.argv) > 8 else 'js,imu,ekf').split(','))
rows = A.load(os.path.expanduser('~/swerve_metrics/masqiller_tests/slip/data/' + f))
td = next(d['t'] for t, k, d, sc in rows if k == 'mark' and d.get('ev') == 'drive' and sc == scen)
rows = [r for r in rows if r[0] <= td + t1 + 1]
m = A.MOTOR[motor]
prm = dict(current_kout=m['current_kout'], current_i0=m['current_i0'], current_stall_torque=m['current_stall_torque'],
           degrade=True, enc_cpr=m['enc_cpr'], degrade_seed=seed)
import json
prm.update(json.loads(sys.argv[9]) if len(sys.argv) > 9 else {})
if x >= 2:
    prm.update(link_latency=[0.004, 0.010], enc_window=0.040, link_drop=0.02)
rr = rows if x == 0 else shift_rows(rows, seed, x=x)
drop = {'js', 'imu', 'ekf'} - keep
rr = [[t, k, {kk: vv for kk, vv in d.items() if kk != 'ts'}, sc] if k in drop and k != 'ekf' else
      [t, k, d[:3], sc] if k == 'ekf' and 'ekf' in drop else [t, k, d, sc] for t, k, d, sc in rr]
outs, core = A.replay(rr, prm)
for t, o, sc in outs:
    if td + t0 <= t <= td + t1:
        b = o['body']
        print(f"{t-td:6.2f} {b['v_source']:12s} k{b['kmin']:.2f} ekf{b['ekf'][0]:+.3f},{b['ekf'][2]:+.3f} obs{b['observer'][0]:+.3f}{'C' if b['observer_coupled'] else 'D'} inn{b['innovation']:.3f} vx{b['vx']:+.3f} wz{b['wz']:+.3f} | " +
              ' '.join(f"{w['state'][:4]}/{w['raw'][:4]} s{w['slip']:+.2f} r{w['rim_v']:+.3f} g{w['ground_v']:+.3f} c{(w['cmd_v'] or 0):+.2f}" for w in o['wheels']))
