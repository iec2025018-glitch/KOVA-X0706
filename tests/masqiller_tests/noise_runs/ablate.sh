#!/bin/bash
T=$HOME/swerve_metrics/masqiller_tests; RS=$T/risk_suite; Q=$T/noise_runs
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST SIM_GATE_RESERVE_MB=1000 SIM_GATE_LIGHT_MB=4000
echo 800 > /proc/self/oom_score_adj
cd $RS
for v in noiseonly:datasheet:truth estonly:off:estimated neither:off:truth; do IFS=: read -r n nz o <<< "$v"; name=R_reconf_$n
  env MASQ_SENSOR_NOISE=$nz MASQILLER_IMU_ORIENTATION=$o STACK_LAUNCH=$RS/stack_yield.launch.py RECONF_PARAMS='{"slope_cap_yield_m": 1.5}' PROFILE=lean LEGS=2 T_SIM=200 T_WALL=2400 \
    REMOTE_SLOT=yield ROS_DOMAIN_ID=51 GZ_PARTITION=rs_yield MEM_MIN=3000 ./rs_run.sh $name reconf > runs/$name.out 2>&1
  python3 rs_analyze.py runs/$name > runs/$name.analyze.txt 2>&1
  echo "$(date +%T) $name $(tail -n 1 runs/$name.analyze.txt)" >> $Q/ablate_done.txt
done
echo ABLATE_DONE >> $Q/ablate_done.txt
