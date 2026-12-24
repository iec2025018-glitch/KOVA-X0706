#!/bin/bash
# queue_L.sh: (DOM 53) lift-compensation live check. Waits for the install (elevation_mapper.py contains lift_compensation),
# runs L1_liftcomp (reconf, lean, 4 legs) with /elevation_map/stats sampled every 30 s, evaluates (l_eval.py); on PASS runs
# L2_liftcomp_g2 (12 % SoC side-slope case).
RS=$HOME/swerve_metrics/masqiller_tests/risk_suite; cd $RS
until grep -q lift_compensation $HOME/ros2_ws/src/masqiller_navigation/scripts/elevation_mapper.py; do sleep 10; done
echo "$(date +%T) install seen" > runs/queue_L.status; sleep 20
sampler() { ( source /opt/ros/lyrical/setup.bash; source $HOME/ros2_ws/install/setup.bash
  export ROS_DOMAIN_ID=53 GZ_IP=127.0.0.1 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
  sleep 60; while [ ! -f runs/$1/summary.json ]; do echo "== $(date +%T)"; timeout 8 ros2 topic echo --once --full-length /elevation_map/stats 2>&1 | head -40; sleep 30; done ) > /tmp/claude-1000/s/866732605056/scratchpad/stats_$1.txt 2>&1; }
run() { local tag=$1 t=$2; shift 2; mkdir -p /tmp/claude-1000/s/866732605056/scratchpad; sampler $tag & SP=$!
  env DOM=53 MEM_MIN=3000 PROFILE=lean T_SIM=$t LEGS=4 T_WALL=3600 "$@" ./rs_run.sh $tag reconf > runs/$tag.out 2>&1
  sleep 2; kill $SP 2>/dev/null; pkill -P $SP 2>/dev/null; cp /tmp/claude-1000/s/866732605056/scratchpad/stats_$tag.txt runs/$tag/stats_samples.txt
  python3 rs_analyze.py runs/$tag > runs/$tag.analyze.txt 2>&1; python3 l_eval.py runs/$tag > runs/$tag.leval.txt 2>&1; }
run L1_liftcomp 360
echo "$(date +%T) L1 $(tail -n 1 runs/L1_liftcomp.leval.txt)" >> runs/queue_L.status
if grep -q "LIFTCOMP PASS" runs/L1_liftcomp.leval.txt; then
  run L2_liftcomp_g2 240 "SPAWN_EXTRA=motor_config:=$RS/cfg/motor_soc12.yaml"
  echo "$(date +%T) L2 $(tail -n 1 runs/L2_liftcomp_g2.leval.txt) | $(tail -n 1 runs/L2_liftcomp_g2.analyze.txt)" >> runs/queue_L.status
fi
echo "$(date +%T) done" >> runs/queue_L.status
