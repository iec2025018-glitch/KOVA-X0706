#!/bin/bash
# chain B (1 core): slope_gm seed 1 (resumed from its latest.pt) to 25M steps, then seed 2 to 25M.
cd ~/swerve_metrics/fastsim/rl || exit 1
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1
seed() {
  ~/.venvs/masq_rl/bin/python -u train_seeds.py --task slope_gm --seed $1 --max-steps 25e6 --hours 8.4 \
    --threads 1 --eval-every 40 --out ~/swerve_metrics/fastsim/rl/seeds/slope_gm_s$1 --ckdir ~/rl_runs/seeds_s$1 $2 \
    >> ~/rl_runs/heldout/train_slope_gm_s$1.log 2>&1
}
seed 1 --resume
seed 2 --resume       # --resume is a no-op when there is no latest.pt yet
