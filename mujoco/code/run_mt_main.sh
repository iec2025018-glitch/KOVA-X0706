#!/bin/bash
# Multi-task RL on the MAIN laptop (handover from laptop 2, 24/25 Dec 2026): resumes rl_runs/mt/latest.pt.
# Limits (main laptop also runs the GPU RL agent + Gazebo): 4 workers + trainer (torch 2 threads), nice 10,
# memory cap 3 GB (systemd scope). Then the held-out final evaluation (seed 4242, 200 episodes per task) - only when
# the trainer ends normally (budget reached); a stopped / switched trainer (non-zero exit) ends this script.
cd "$(dirname "$0")"
PY=~/.venvs/masq_rl/bin/python
export OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
systemd-run --user --scope -q -p MemoryMax=3G -p MemorySwapMax=0 nice -n 10 $PY ppo_mt.py --hours 5.6 --workers 4 --envs 30 --threads 2 --resume
rc=$?
if [ $rc -ne 0 ]; then echo "trainer exited rc=$rc (stopped or switched): no final evaluation"; exit $rc; fi
echo "=== training finished $(date) : final evaluation ==="
systemd-run --user --scope -q -p MemoryMax=3G -p MemorySwapMax=0 nice -n 10 $PY final_eval_mt.py --procs 2
[ -f paper_tests_mj.py ] && systemd-run --user --scope -q -p MemoryMax=3G -p MemorySwapMax=0 nice -n 10 $PY paper_tests_mj.py --procs 2
echo "=== all done $(date) ==="
