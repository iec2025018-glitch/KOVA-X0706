#!/bin/bash
# queue_L2.sh: (DOM 53) L2_liftcomp_g2 (12 % SoC, reconf slope) after L1 = PASS on the rocks with one 0.5 s ground_z -0.116 blip.
RS=$HOME/swerve_metrics/masqiller_tests/risk_suite; cd $RS
sampler() { ( source /opt/ros/lyrical/setup.bash; source $HOME/ros2_ws/install/setup.bash
  export ROS_DOMAIN_ID=53 GZ_IP=127.0.0.1 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
  sleep 60; while [ ! -f runs/$1/summary.json ]; do echo "== $(date +%T)"; timeout 8 ros2 topic echo --once --full-length /elevation_map/stats 2>&1 | head -40; sleep 30; done ) > /tmp/claude-1000/s/866732605056/scratchpad/stats_$1.txt 2>&1; }
tag=L2_liftcomp_g2; sampler $tag & SP=$!
env DOM=53 MEM_MIN=3000 PROFILE=lean T_SIM=240 LEGS=4 T_WALL=3000 "SPAWN_EXTRA=motor_config:=$RS/cfg/motor_soc12.yaml" ./rs_run.sh $tag reconf > runs/$tag.out 2>&1
sleep 2; kill $SP 2>/dev/null; pkill -P $SP 2>/dev/null; cp /tmp/claude-1000/s/866732605056/scratchpad/stats_$tag.txt runs/$tag/stats_samples.txt
python3 rs_analyze.py runs/$tag > runs/$tag.analyze.txt 2>&1; python3 l_eval.py runs/$tag > runs/$tag.leval.txt 2>&1
echo "$(date +%T) L2 $(tail -n 1 runs/$tag.leval.txt) | $(tail -n 1 runs/$tag.analyze.txt)" >> runs/queue_L.status
