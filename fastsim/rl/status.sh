#!/bin/bash
# Show training status: process alive, last log lines, latest eval vs baseline.
for T in slope slip; do
  P=$(cat ~/rl_runs/$T/pid 2>/dev/null)
  if [ -n "$P" ] && ps -p $P -o cmd= | grep -q "ppo_masq.py --task $T"; then S="running pid $P"; else S="NOT running (pid $P)"; fi
  echo "== $T: $S"
  grep -v Warn ~/rl_runs/$T/train.log | tail -3
  ~/.venvs/masq_rl/bin/python - "$T" <<'PY'
import json, sys, os
t = sys.argv[1]; f = os.path.expanduser('~/swerve_metrics/fastsim/rl/%s_summary.json' % t)
if os.path.exists(f):
    s = json.load(open(f)); e = s['latest_eval']; b = s['baseline']
    print('  %.2f / %.1f h, %.1fM steps, %d sps | eval ret %.2f succ %.3f (best ret %.2f) | heuristic ret %.2f succ %.3f | zero ret %.2f | nan_skips %d' % (
        s['wall_h'], s['budget_h'], s['env_steps'] / 1e6, s['sps'], e['ret'], e['success'], s['best_eval_return'],
        b['heuristic']['ret'], b['heuristic']['success'], b['zero']['ret'], s['nan_skips']))
    print('  per motor succ: ' + ', '.join('%s %.2f (heur %.2f)' % (m, e['succ_' + m], b['heuristic']['succ_' + m]) for m in ('m330', 'm107enc', 'm555')))
PY
done
