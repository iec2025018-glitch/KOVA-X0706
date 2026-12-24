#!/bin/bash
# queue_Z.sh <queue_R8 pid>: after Y5 -> zbase install (cmp-guarded, no gz younger than 90 s) -> Y6_zbase_lean (DOM 53, priority) and
# R9_zbase_lean (DOM 52) through sim_gate (cap 2, memory decides) -> Y2b_meadow_lean_v7z (DOM 53) only if runs/RUN_V7Z exists.
RS=$HOME/swerve_metrics/masqiller_tests/risk_suite; cd $RS; R=$HOME/swerve_metrics/masqiller_tests/results; SP_DIR=/tmp/claude-1000/s/866732605056/scratchpad
PF=$HOME/swerve_metrics/masqiller_tests/results/policyfix; S=$HOME/ros2_ws/src/masqiller_navigation/scripts/elevation_mapper.py
while kill -0 $1 2>/dev/null; do sleep 10; done
young() { for p in $(pgrep -x gz-sim-main); do [ "$(ps -o etimes= -p $p | tr -d ' ')" -lt 90 ] 2>/dev/null && return 0; done; return 1; }
while young; do sleep 10; done
if cmp -s $S $R/elevation_mapper.py.pre_zbase; then cp $R/elevation_mapper.py.zbase_staged $S.tmp && chmod --reference=$S $S.tmp && mv $S.tmp $S && python3 -m py_compile $S \
   && cp $R/test_cloud_zalign.py.staged $HOME/ros2_ws/src/masqiller_navigation/test/test_cloud_zalign.py && echo "$(date +%T) zbase installed $(md5sum < $S | cut -c1-12)"
   (cd $HOME/ros2_ws/src/masqiller_navigation/test && timeout 300 python3 -m pytest -q test_cloud_zalign.py 2>&1 | tail -n 2)
else echo "$(date +%T) CMP FAILED: zbase not installed"; exit 0; fi > runs/zbase_install.txt 2>&1
sampler() { ( source /opt/ros/lyrical/setup.bash; source $HOME/ros2_ws/install/setup.bash
  export ROS_DOMAIN_ID=$2 GZ_IP=127.0.0.1 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
  sleep 60; while [ ! -f runs/$1/summary.json ]; do echo "== $(date +%T)"; timeout 8 ros2 topic echo --once --full-length /elevation_map/stats 2>&1 | head -40; sleep 20; done ) > $SP_DIR/stats_$1.txt 2>&1; }
( DOM=53 nohup setsid ./live_info.sh Y6_zbase_lean 53 yosemite_core_fast yosemite_reconf > /dev/null 2>&1 &
  sampler Y6_zbase_lean 53 & SPY=$!
  env DOM=53 PROFILE=lean SIM_GATE_PRIORITY=1 MEM_MIN=5500 T_SIM=650 LEGS=2 T_WALL=3000 ./rs_run.sh Y6_zbase_lean yosemite_reconf > runs/Y6_zbase_lean.out 2>&1
  sleep 2; kill $SPY; pkill -P $SPY; cp $SP_DIR/stats_Y6_zbase_lean.txt runs/Y6_zbase_lean/stats_samples.txt
  python3 rs_analyze.py runs/Y6_zbase_lean > runs/Y6_zbase_lean.analyze.txt 2>&1
  { echo "== ana_rev reverse 8.5-10.5"; python3 $PF/ana_rev.py runs/Y6_zbase_lean/reconf_trace.csv 8.5 10.5; echo "== check_width_osc"; python3 $PF/check_width_osc.py runs/Y6_zbase_lean/reconf_trace.csv
    echo "== out of limits: $(grep -c 'out of limits' runs/Y6_zbase_lean/spawn.log)"; } > runs/Y6_zbase_lean.policy_ana.txt 2>&1
  f=~/swerve_metrics/.yosemite_live; sed "s/^STATUS=.*//" $f > $f.tmp; { echo STATUS=ended; echo "ENDED=$(date "+%F %T")"; cat $f.tmp; } > $f.t2; rm -f $f.tmp; mv $f.t2 $f
  if [ -f runs/RUN_V7Z ]; then DOM=53 nohup setsid ./live_info.sh Y2b_meadow_lean_v7z 53 yosemite_core_fast yosemite_reconf > /dev/null 2>&1 &
    sed 's/ROS_DOMAIN_ID=52/ROS_DOMAIN_ID=53/; s/DOM=52 /DOM=53 /; s/T_SIM=200 /T_SIM=320 T_WALL=1500 /' $HOME/swerve_metrics/masqiller_tests/grassfix/yos/rec_y2b.sh > $SP_DIR/rec_y2b_53.sh
    bash $SP_DIR/rec_y2b_53.sh Y2b_meadow_lean_v7z > runs/Y2b_meadow_lean_v7z.out 2>&1; python3 rs_analyze.py runs/Y2b_meadow_lean_v7z > runs/Y2b_meadow_lean_v7z.analyze.txt 2>&1
    f=~/swerve_metrics/.yosemite_live; sed "s/^STATUS=.*//" $f > $f.tmp; { echo STATUS=ended; echo "ENDED=$(date "+%F %T")"; cat $f.tmp; } > $f.t2; rm -f $f.tmp; mv $f.t2 $f; fi
  echo "$(date +%T) DOM53 lane done" >> runs/queue_Z.status ) &
sleep 20
sampler R9_zbase_lean 52 & SPR=$!
env DOM=52 MEM_MIN=3000 PROFILE=lean T_SIM=360 LEGS=4 T_WALL=3600 ./rs_run.sh R9_zbase_lean reconf > runs/R9_zbase_lean.out 2>&1
sleep 2; kill $SPR; pkill -P $SPR; cp $SP_DIR/stats_R9_zbase_lean.txt runs/R9_zbase_lean/stats_samples.txt
python3 rs_analyze.py runs/R9_zbase_lean > runs/R9_zbase_lean.analyze.txt 2>&1; python3 p_eval.py runs/R9_zbase_lean > runs/R9_zbase_lean.peval.txt 2>&1
echo "$(date +%T) R9 done" >> runs/queue_Z.status
wait
