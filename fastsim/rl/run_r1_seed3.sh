#!/bin/bash
# waits for slope_gm seed 2 (pid 51617) and its held-out eval, trains seed 3 WITH action smoothing 0.7 (opt-in) to
# 25M steps, then selects seed 3 by validation success and re-runs the held-out eval with every extra checkpoint.
while kill -0 51617 2>/dev/null; do sleep 60; done
cd ~/swerve_metrics/fastsim/rl || exit 1
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1
~/.venvs/masq_rl/bin/python -u train_seeds.py --task slope_gm_smooth --action-smoothing 0.7 --seed 3 --max-steps 25e6 \
  --hours 8.4 --threads 1 --eval-every 40 --resume --out ~/swerve_metrics/fastsim/rl/seeds/slope_gm_smooth_s3 \
  --ckdir ~/rl_runs/seeds_s3 >> ~/rl_runs/heldout/train_slope_gm_smooth_s3.log 2>&1
python3 select_ckpt.py seeds/slope_gm_smooth_s3 slope_gm_smooth ~/rl_runs/seeds_s3/slope_gm_smooth >> ~/rl_runs/heldout/after_s3.log 2>&1
while systemctl --user is-active -q masq-r1-after-s2.scope; do sleep 60; done
S2=$(python3 -c "import json; print(json.load(open('seeds/slope_gm_s2/slope_gm_selected.json'))['checkpoint'])")
S3=$(python3 -c "import json; print(json.load(open('seeds/slope_gm_smooth_s3/slope_gm_smooth_selected.json'))['checkpoint'])")
~/.venvs/masq_rl/bin/python -u eval_heldout.py --task slope \
  --extra ppo_lap2_u720_retsel=$HOME/rl_runs/laptop2_slope/best.pt --extra ppo_lap2_u1600_latest=$HOME/rl_runs/laptop2_slope/latest.pt \
  --extra ppo_gm_s1_sel=$HOME/rl_runs/seeds_s1/slope_gm/snap_u00760.pt --extra ppo_gm_s2_sel=$S2 \
  --extra ppo_gm_smooth_s3_sel=$S3@0.7 >> ~/rl_runs/heldout/eval_slope.log 2>&1
