#!/bin/bash
# R1 after the 22:59 reboot: 2 single-thread chains inside one memory-capped scope (run via systemd-run).
#   chain A: slope held-out eval, then slope_gm seed 2;   chain B: slope_gm seed 1
cd ~/swerve_metrics/fastsim/rl || exit 1
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1
seed() {
  ~/.venvs/masq_rl/bin/python -u train_seeds.py --task slope_gm --seed $1 --max-steps 25e6 --hours 8.4 \
    --threads 1 --eval-every 40 --out ~/swerve_metrics/fastsim/rl/seeds/slope_gm_s$1 --ckdir ~/rl_runs/seeds_s$1 \
    >> ~/rl_runs/heldout/train_slope_gm_s$1.log 2>&1
}
( ~/.venvs/masq_rl/bin/python -u eval_heldout.py --task slope > ~/rl_runs/heldout/eval_slope.log 2>&1; seed 2 ) &
( seed 1 ) &
wait
