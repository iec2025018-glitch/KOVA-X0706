"""results/<tag>.txt (nav_test.py GOAL/VALIDITY lines) -> markdown per-goal table (RT_GATES_12DEC.md)."""
import json
import sys

for tag in sys.argv[1:]:
    p = f'/home/asus_kash/swerve_metrics/masqiller_tests/planning/results/{tag}.txt'
    goals, val, rep = [], None, None
    for line in open(p):
        if line.startswith('GOAL '):
            goals.append(json.loads(line[5:]))
        elif line.startswith('VALIDITY '):
            val = json.loads(line[9:])
        elif line.startswith('REPORT '):
            rep = json.loads(line[7:])
    print(f'\n**{tag}**: ' + (f"{val['succeeded_valid']}/{val['valid_goals']} valid succeeded, run valid={val['valid']}, "
                             f"RTF {val['rtf_min']}-{val['rtf_max']}, ctrl_hz_min {val['ctrl_hz_min']}" if val else 'no VALIDITY line'))
    if rep and 'rtf_settle' in rep:
        print(f"(rtf_settle {rep['rtf_settle']}; log_counts {rep.get('log_counts')})")
    print('\n| # | goal (world) | status | err | sim s | wall s | RTF | path m | final GT (x, y, z) | EKF err | roll/pitch | CM | valid |')
    print('|---|---|---|---|---|---|---|---|---|---|---|---|---|')
    for i, g in enumerate(goals, 1):
        print(f"| {i} | {g['goal_world']} | {g.get('status')} {g.get('error_code') or ''} | {g.get('final_err_m')} | {g.get('time_s')} | "
              f"{g.get('wall_s')} | {g.get('rtf')} | {g.get('path_m')} | {g.get('final_gt')} | {g.get('ekf_err_m')} | "
              f"{g.get('final_roll_pitch_deg')} | {g.get('collision_monitor_actions')} | {g.get('valid')}{' ' + str(g.get('invalid_reason')) if g.get('invalid_reason') else ''} |")
