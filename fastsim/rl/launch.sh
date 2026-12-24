#!/bin/bash
# Start (or resume with --resume) PPO training for one task in the background, niced, 2 threads.
# usage: launch.sh slope|slip [hours] [--resume]
TASK=$1; HOURS=${2:-8.5}; EXTRA=$3
mkdir -p ~/rl_runs/$TASK
cd ~/swerve_metrics/fastsim/rl || exit 1
OMP_NUM_THREADS=2 OPENBLAS_NUM_THREADS=2 MKL_NUM_THREADS=2 nohup setsid nice -n 10 \
  ~/.venvs/masq_rl/bin/python -u ppo_masq.py --task $TASK --hours $HOURS --threads 2 --eval-every 40 $EXTRA \
  >> ~/rl_runs/$TASK/train.log 2>&1 < /dev/null &
echo $! > ~/rl_runs/$TASK/pid
echo "$TASK pid $(cat ~/rl_runs/$TASK/pid) log ~/rl_runs/$TASK/train.log"
