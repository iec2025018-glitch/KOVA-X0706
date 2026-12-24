#!/bin/bash
# queue_R8.sh <queue_R7 pid>: R7 done -> wait for the zanchor install (cloud_zalign_max in src) and no gz younger than 90 s ->
# R8_zanchor_lean (reconf, lean, 4 legs, DOM 52, /elevation_map/stats sampled) -> Y2b meadow (v7 if runs/USE_V7 exists, else v6z)
# -> Y5_turn_lean (DEMO_TURN=1 out-and-back on yosemite_reconf, the exhibition fallback check).
RS=$HOME/swerve_metrics/masqiller_tests/risk_suite; cd $RS; SP_DIR=/tmp/claude-1000/s/866732605056/scratchpad; mkdir -p $SP_DIR
while kill -0 $1 2>/dev/null; do sleep 10; done
python3 p_eval.py runs/R7_passage_lean > runs/R7_passage_lean.peval.txt 2>&1
n=0; until grep -rqs cloud_zalign_max $HOME/ros2_ws/src/masqiller_navigation $HOME/swerve_metrics/masqiller_tests/planning/demo; do sleep 10; n=$((n+1)); [ $n -gt 120 ] && { echo "$(date +%T) zanchor install not seen in 20 min" >> runs/queue_R8.status; break; }; done
echo "$(date +%T) zanchor seen: $(grep -rls cloud_zalign_max $HOME/ros2_ws/src/masqiller_navigation $HOME/swerve_metrics/masqiller_tests/planning/demo | tr '\n' ' ')" >> runs/queue_R8.status
young() { for p in $(pgrep -x gz-sim-main); do [ "$(ps -o etimes= -p $p | tr -d ' ')" -lt 90 ] 2>/dev/null && return 0; done; return 1; }
sleep 15; while young; do sleep 10; done
sampler() { ( source /opt/ros/lyrical/setup.bash; source $HOME/ros2_ws/install/setup.bash
  export ROS_DOMAIN_ID=52 GZ_IP=127.0.0.1 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
  sleep 60; while [ ! -f runs/$1/summary.json ]; do echo "== $(date +%T)"; timeout 8 ros2 topic echo --once --full-length /elevation_map/stats 2>&1 | head -40; sleep 20; done ) > $SP_DIR/stats_$1.txt 2>&1; }
sampler R8_zanchor_lean & SP=$!
env DOM=52 MEM_MIN=3000 PROFILE=lean T_SIM=360 LEGS=4 T_WALL=3600 ./rs_run.sh R8_zanchor_lean reconf > runs/R8_zanchor_lean.out 2>&1
sleep 2; kill $SP 2>/dev/null; pkill -P $SP 2>/dev/null; cp $SP_DIR/stats_R8_zanchor_lean.txt runs/R8_zanchor_lean/stats_samples.txt
python3 rs_analyze.py runs/R8_zanchor_lean > runs/R8_zanchor_lean.analyze.txt 2>&1; python3 p_eval.py runs/R8_zanchor_lean > runs/R8_zanchor_lean.peval.txt 2>&1
echo "$(date +%T) R8 done" >> runs/queue_R8.status
if [ -f runs/USE_V7 ]; then T=Y2b_meadow_lean_v7; $HOME/swerve_metrics/masqiller_tests/grassfix/staged_v7/install.sh > runs/install_v7.txt 2>&1 || T=Y2b_meadow_lean_v6z
else T=Y2b_meadow_lean_v6z; fi
DOM=52 nohup setsid ./live_info.sh $T 52 yosemite_core_fast yosemite_reconf > /dev/null 2>&1 &
$HOME/swerve_metrics/masqiller_tests/grassfix/yos/rec_y2b.sh $T > runs/$T.out 2>&1
python3 rs_analyze.py runs/$T > runs/$T.analyze.txt 2>&1; echo "$(date +%T) $T done" >> runs/queue_R8.status
DOM=52 nohup setsid ./live_info.sh Y5_turn_lean 52 yosemite_core_fast yosemite_reconf > /dev/null 2>&1 &
env DOM=52 DEMO_TURN=1 PROFILE=lean SIM_GATE_PRIORITY=1 MEM_MIN=5500 T_SIM=420 LEGS=2 T_WALL=1500 ./rs_run.sh Y5_turn_lean yosemite_reconf > runs/Y5_turn_lean.out 2>&1
f=~/swerve_metrics/.yosemite_live; sed "s/^STATUS=.*//" $f > $f.tmp; { echo STATUS=ended; echo "ENDED=$(date "+%F %T")"; cat $f.tmp; } > $f.t2; rm -f $f.tmp; mv $f.t2 $f
python3 rs_analyze.py runs/Y5_turn_lean > runs/Y5_turn_lean.analyze.txt 2>&1; echo "$(date +%T) Y5 done" >> runs/queue_R8.status
