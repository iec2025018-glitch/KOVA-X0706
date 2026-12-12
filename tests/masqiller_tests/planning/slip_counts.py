"""results/<tag>.txt -> one line per gate: Nav2 k/n, GT <= 0.10 / <= 0.25 counts (of the Nav2 successes, as in
RT_GATES_12DEC.md), per-goal GT error list and EKF error list. python3 slip_counts.py <tag> ..."""
import json
import sys

for tag in sys.argv[1:]:
    goals = [json.loads(l[5:]) for l in open(f'/home/asus_kash/swerve_metrics/masqiller_tests/planning/results/{tag}.txt')
             if l.startswith('GOAL ')]
    ok = [g for g in goals if g.get('status') == 'SUCCEEDED' and g.get('valid', True)]
    n10 = sum(1 for g in ok if g['final_err_m'] <= 0.10)
    n25 = sum(1 for g in ok if g['final_err_m'] <= 0.25)
    gt_any10 = sum(1 for g in goals if g.get('final_err_m', 9) <= 0.10)
    gt_any25 = sum(1 for g in goals if g.get('final_err_m', 9) <= 0.25)
    print(f"{tag}: Nav2 {len(ok)}/{len(goals)}  GT<=0.10 {n10}  GT<=0.25 {n25}  (any status: {gt_any10} / {gt_any25})")
    print('  status  ', ' '.join((g.get('status', '?')[:4] + (str(g.get('error_code')) if g.get('status') != 'SUCCEEDED' else ''))
                                 for g in goals))
    print('  GT err  ', ' '.join(f"{g.get('final_err_m', float('nan')):.2f}" for g in goals))
    print('  EKF err ', ' '.join(f"{g.get('ekf_err_m', float('nan')):.2f}" for g in goals))
