#!/bin/bash
# Keeps the user's view on laptop 2 (Windows) fed while RL trains on the main laptop: every 10 min copies the newest
# policy (view_mt.py there reloads it each episode) and the progress CSVs (rl_progress.py redraws every 60 s).
# Runs until the main-laptop trainer has finished (pid file), then one last copy.
W=asus@10.224.208.138; R=C:/Users/asus/masq_rl
SM=~/swerve_metrics; PIDF=$SM/rl_runs/mt/main_trainer.pid
while :; do
  for f in latest_policy.npz best_policy.npz; do
    [ -f $SM/rl_runs/mt/$f ] && scp -q -o BatchMode=yes -o ConnectTimeout=10 $SM/rl_runs/mt/$f $W:$R/rl_runs/mt/$f.part && \
      ssh -o BatchMode=yes -o ConnectTimeout=10 $W "move /y $(echo $R | tr / '\\')\\rl_runs\\mt\\$f.part $(echo $R | tr / '\\')\\rl_runs\\mt\\$f >nul"
  done
  for f in mt_train.csv mt_eval.csv mt_baseline.json stuck_eval.csv mt_summary.json mt_log.txt mt_final_summary.json; do
    [ -f $SM/fastsim/rl/$f ] && scp -q -o BatchMode=yes -o ConnectTimeout=10 $SM/fastsim/rl/$f $W:$R/fastsim/rl/$f
  done
  echo "$(date +%H:%M:%S) synced"
  if [ -f $PIDF ] && ! kill -0 "$(cat $PIDF)" 2>/dev/null; then echo "trainer gone: last sync done"; break; fi
  sleep 600
done
