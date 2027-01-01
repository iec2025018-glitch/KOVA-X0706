#!/bin/bash
# queue.sh <runs...>   phys65 runs, one sim at a time, ROS domain 87. Names: dc* = defaults (noise off), real* = noise+vibration
P=$HOME/swerve_metrics/masqiller_tests/phys65; RS=$HOME/swerve_metrics/masqiller_tests/risk_suite; H=$HOME/swerve_metrics/masqiller_tests/realistic_sensors
XA3=$(awk -v k="  reconf)" 'index($0,k)==1{f=1;next} f&&/XA="/{match($0,/XA="[^"]*"/); print substr($0,RSTART+4,RLENGTH-5); exit}' $RS/../planning/demo/start_demo.sh | sed 's/imu_a,imu_b,imu_c,//')
for n in "$@"; do
  [ -e $P/STOP ] && break
  echo "== $(date +%T) $n"
  case $n in
    real*) E=(MASQ_SENSOR_NOISE=datasheet VIB=medium SPAWN_EXTRA="imu_filter:=false attitude_source:=filtered" STACK_LAUNCH=$H/realistic_stack.launch.py XA_OVERRIDE="$XA3" MAPPER_PARAMS='{"height_median": 5}' RECONF_PARAMS='{"slope_cap_yield_m": 1.5, "v_side_lean": 0.14}' T_SIM=330) ;;
    *) E=(MASQ_SENSOR_NOISE=off STACK_LAUNCH=$RS/stack_yield.launch.py RECONF_PARAMS='{"slope_cap_yield_m": 1.5}' T_SIM=300) ;;
  esac
  env MASQ_PHYS_FIX=1 MASQ_LIFT_MOTOR=dc PROFILE=lean LEGS=2 T_WALL=1800 MEM_MIN=4000 MAXSIMS=2 WINDOWS=0 REMOTE_SLOT=1 ROS_DOMAIN_ID=87 GZ_PARTITION=phys87 "${E[@]}" \
    $P/phys_run.sh $n reconf > $P/runs/$n.out 2>&1
  [[ $n = real* ]] && ! grep -q 'mounting from TF' $P/runs/$n/stack.log && echo "INVALID: no IMU fusion"
  tail -n 1 $P/runs/$n/analysis.txt
done
echo QUEUE DONE
