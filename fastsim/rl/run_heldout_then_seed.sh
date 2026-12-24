#!/bin/bash
# 1 core: held-out eval of one task, then (if SEED given) one extra slope_gm seed capped at 25M steps.
# usage: run_heldout_then_seed.sh slip|slope [SEED]
TASK=$1; SEED=$2
cd ~/swerve_metrics/fastsim/rl || exit 1
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1
~/.venvs/masq_rl/bin/python -u eval_heldout.py --task $TASK > ~/rl_runs/heldout/eval_$TASK.log 2>&1
if [ -n "$SEED" ]; then
  ~/.venvs/masq_rl/bin/python -u train_seeds.py --task slope_gm --seed $SEED --max-steps 25e6 --hours 8.4 \
    --threads 1 --eval-every 40 --out ~/swerve_metrics/fastsim/rl/seeds/slope_gm_s$SEED --ckdir ~/rl_runs/seeds_s$SEED \
    > ~/rl_runs/heldout/train_slope_gm_s$SEED.log 2>&1
fi
