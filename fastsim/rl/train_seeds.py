#!/usr/bin/env python3
"""Extra-seed launcher for ppo_masq.py (paper B1), 24 Dec 2026: no edit to ppo_masq.py.

    nice -n 19 ~/.venvs/masq_rl/bin/python train_seeds.py --task slope_gm --seed 1 --max-steps 25e6 \
        --out ~/swerve_metrics/fastsim/rl/seeds/slope_gm_s1 --ckdir ~/rl_runs/seeds_s1 --threads 1 --eval-every 40

* registers task 'slope_gm' = rl_envs.SlopeClimbGM (m555 re-centred on the GM37-555PM 250 rpm sheet, x0.85-1.15
  torque, x0.92-1.08 rpm; everything else as 'slope') with the 'slope' PPO config;
* keeps EVERY eval checkpoint: each latest.pt save is also written as snap_u<update>.pt;
* registers 'slope_gm_smooth' = rl_envs.SlopeClimbGMSmooth (opt-in action low-pass, --action-smoothing A, default 0.7);
* stops cleanly after the first eval at or above --max-steps (the summary JSON of that eval is written first).
Other arguments go to ppo_masq.main() unchanged (--hours stays the wall-clock cap / lr-anneal horizon).
"""
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import rl_envs as R                                         # noqa: E402
import ppo_masq as P                                        # noqa: E402


def main():
    argv = sys.argv[1:]; max_steps = float('inf')
    if '--max-steps' in argv:
        k = argv.index('--max-steps'); max_steps = float(argv[k + 1]); del argv[k:k + 2]
    if '--action-smoothing' in argv:
        k = argv.index('--action-smoothing'); R.SlopeClimbGMSmooth.smooth = float(argv[k + 1]); del argv[k:k + 2]
    R.TASKS['slope_gm'] = R.SlopeClimbGM; R.TASKS['slope_gm_smooth'] = R.SlopeClimbGMSmooth
    P.TASK_CFG['slope_gm'] = dict(P.TASK_CFG['slope']); P.TASK_CFG['slope_gm_smooth'] = dict(P.TASK_CFG['slope'])
    import torch
    state = dict(stop=False)
    _save = torch.save

    def save(obj, path, *a, **kw):
        _save(obj, path, *a, **kw)
        if isinstance(obj, dict) and str(path).endswith('latest.pt.tmp') and 'upd' in obj:
            _save(obj, os.path.join(os.path.dirname(path), 'snap_u%05d.pt' % obj['upd']))
            if obj['steps'] >= max_steps: state['stop'] = True
    torch.save = save
    _replace = os.replace

    def replace(src, dst, *a, **kw):
        _replace(src, dst, *a, **kw)
        if state['stop'] and str(dst).endswith('_summary.json'):
            print('train_seeds: max steps %.0f reached, stopping' % max_steps, flush=True); raise SystemExit(0)
    P.os.replace = replace
    sys.argv = [sys.argv[0]] + argv
    os.makedirs(argv[argv.index('--out') + 1], exist_ok=True) if '--out' in argv else None
    P.main()


if __name__ == '__main__':
    main()
