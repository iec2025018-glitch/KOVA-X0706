#!/bin/bash
# lite2 follow-up (queued after run_rough_set.sh): repeat of spot A (gz repeatability + wheel efforts / motor-model
# state, which the first A run did not log) and the original rough_traj spot with the maneuver set (R).
export GZ_IP=127.0.0.1 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
L=$HOME/swerve_metrics/fastsim/gz_logs
until grep -q SET_ALL_DONE $L/run_rough_set.txt 2>/dev/null; do sleep 20; done
cd ~/swerve_metrics/masqiller_tests || exit 1
SH=$HOME/ros2_ws/install/swerve_sim_env/share/swerve_sim_env
RUB=$SH/worlds/roboterrain/rt_rubicon.sdf
export DOM=23 PART=fastsim_set SENSORS=false LAUNCH_EXTRA="motor_model:=true"
one() {   # one <spot> <sdf> <world> <x> <y> <z> <yaw>
  local spot=$1; shift
  echo "$(date +%T) SET_START $spot" >> $L/run_rough_set.txt
  SIM_GATE_HEAVY=1 ~/swerve_metrics/masqiller_tests/sim_gate.sh 7500 || return 1
  TAG=fastsim_set_$spot SPOT=$spot OUT=$L/rough_set_$spot.jsonl timeout 900 ./harness_w.sh "$@" \
    $HOME/swerve_metrics/fastsim/gz/rough_set.py > $L/run_rough_set_$spot.txt 2>&1
  local rc=$?
  echo "$(date +%T) SET_DONE $spot rc=$rc" >> $L/run_rough_set.txt
}
one A2 $RUB challenge 6.0 -12.0 3.13 0.0
one R $RUB challenge -6.5 -2.5 4.1 1.5708
echo "$(date +%T) SET2_ALL_DONE" >> $L/run_rough_set.txt
