#!/bin/bash
# queue.sh <job...>  retest of the current defaults (7abf6dd4), 1 Jan 2027. One sim at a time, ROS domain 91.
# Appends one line per run to done.txt; 'touch STOP' ends the queue after the current run.
T=$HOME/swerve_metrics/masqiller_tests; H=$T/retest91; RS=$T/risk_suite; RN=$T/realistic_sensors; cd $H
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
XA3=$(awk -v k="  reconf)" 'index($0,k)==1{f=1;next} f&&/XA="/{match($0,/XA="[^"]*"/); print substr($0,RSTART+4,RLENGTH-5); exit}' $T/planning/demo/start_demo.sh | sed 's/imu_a,imu_b,imu_c,//')
MOT="motor_model:=true motor_variant:=gm37_555pm_12v_250rpm_enc"
say() { echo "$(date +%T) $*" >> $H/done.txt; }
course() { n=$1; world=$2; shift 2
  env PROFILE=lean LEGS=2 T_WALL=2400 MEM_MIN=4000 MAXSIMS=2 WINDOWS=0 REMOTE_SLOT=1 ROS_DOMAIN_ID=91 GZ_PARTITION=rt91 "$@" ./rt_run.sh $n $world > runs/$n.out 2>&1
  say "$n $(grep -h '^VERDICT' runs/$n/analysis.txt | cut -d' ' -f3- )"; }
for j in "$@"; do
  [ -e $H/STOP ] && break
  say "start $j (load $(cut -d' ' -f1 /proc/loadavg), git $(git -C $HOME/KOVA-X0706 log -1 --format=%h))"
  case $j in
    kerb*) f=${j##*_fix}; h=${j%_fix*}; h=${h#kerb}; w=$H/kerb$h.sdf; [ -f $w ] || w=$T/mech/kerb$h.sdf
      $T/sim_gate.sh 3500 2 2>>gate.log || { say "$j GATE_REFUSED"; continue; }
      env MASQ_PHYS_FIX=$f DOM=91 PART=rt91_$j TAG=rt91_$j SENSORS=false LAUNCH_EXTRA="sensors:=false $MOT" timeout 900 $T/harness_yos.sh $w masqiller_test 0 0 0.12 0 $T/mech/kerb.py > logs/$j.log 2>&1
      say "$j $(grep -h '^REPORT' logs/$j.log || echo NO_REPORT)";;
    real*) course $j reconf MASQ_SENSOR_NOISE=datasheet VIB=medium SPAWN_EXTRA="imu_filter:=false attitude_source:=filtered" STACK_LAUNCH=$RN/realistic_stack.launch.py XA_OVERRIDE="$XA3" MAPPER_PARAMS='{"height_median": 5}' RECONF_PARAMS='{"slope_cap_yield_m": 1.5, "v_side_lean": 0.14}' T_SIM=330
      grep -q 'mounting from TF' runs/$j/stack.log || say "$j INVALID: no IMU fusion";;
    step*) course $j reconf MASQ_LIFT_MOTOR=stepper MASQ_SENSOR_NOISE=off STACK_LAUNCH=$RS/stack_yield.launch.py RECONF_PARAMS='{"slope_cap_yield_m": 1.5}' T_SIM=300;;
    yos*) course $j yosemite_reconf MASQ_SENSOR_NOISE=off STACK_LAUNCH=$RS/stack_yield.launch.py RECONF_PARAMS='{"slope_cap_yield_m": 1.5}' T_SIM=300 MEM_MIN=6000 T_WALL=3600;;
  esac
done
say "QUEUE_DONE $*"
