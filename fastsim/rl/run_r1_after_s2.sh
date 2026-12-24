#!/bin/bash
# waits for slope_gm seed 2 (pid 51617) to finish, then selects its checkpoint by validation success and scores it held-out
while kill -0 51617 2>/dev/null; do sleep 60; done
cd ~/swerve_metrics/fastsim/rl || exit 1
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
python3 select_ckpt.py seeds/slope_gm_s2 slope_gm ~/rl_runs/seeds_s2/slope_gm >> ~/rl_runs/heldout/after_s2.log 2>&1
U=$(python3 -c "import json; print(json.load(open('seeds/slope_gm_s2/slope_gm_selected.json'))['checkpoint'])")
~/.venvs/masq_rl/bin/python -u eval_heldout.py --task slope --extra ppo_gm_s1_sel=$HOME/rl_runs/seeds_s1/slope_gm/snap_u00760.pt   --extra ppo_gm_s2_sel=$U >> ~/rl_runs/heldout/eval_slope.log 2>&1
