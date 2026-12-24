#!/bin/bash
# chain A (1 core): motor-aware sweep on the validation seed, then the 8-motor held-out slope eval (incl. tuned).
cd ~/swerve_metrics/fastsim/rl || exit 1
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1
~/.venvs/masq_rl/bin/python -u sweep_motoraware.py --n 300 --seed 777 >> ~/rl_runs/heldout/sweep.log 2>&1
~/.venvs/masq_rl/bin/python -u eval_heldout.py --task slope >> ~/rl_runs/heldout/eval_slope.log 2>&1
