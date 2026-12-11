#!/bin/bash
# lite2 validation set: gz/rough_set.py (forward, spin +-, crab left/right, arc, reverse) on three Rubicon spots and
# on flat ground, motor model on, no sensors. Each run goes through the shared sim gate. ROS_DOMAIN_ID 23,
# GZ_PARTITION fastsim_set. harness_w.sh kills only its own process groups / processes with this ROS_DOMAIN_ID.
# Spots (lite heightmap scan, >= 2.5 m from every rock collider):
#   A  ( 6.0, -12.0)  slope 0.4 deg                       -> maneuvers where the motor is not the limit
#   B  (-7.0,   1.5)  slope 3.5 deg, yaw 166 = facing uphill -> forward climb at about the motor's limit
#   C  (-5.5,   1.0)  slope 6.1 deg, yaw 179 = facing uphill -> climb beyond the eta 0.297 motor (stall expected)
#   F  flat masqiller_test world (mu 1.0) -> the same schedule on flat ground
export GZ_IP=127.0.0.1 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
cd ~/swerve_metrics/masqiller_tests || exit 1
L=$HOME/swerve_metrics/fastsim/gz_logs; mkdir -p $L
SH=$HOME/ros2_ws/install/swerve_sim_env/share/swerve_sim_env
RUB=$SH/worlds/roboterrain/rt_rubicon.sdf
FLAT=$HOME/ros2_ws/install/masqiller_description/share/masqiller_description/worlds/masqiller_test.sdf
export DOM=23 PART=fastsim_set SENSORS=false LAUNCH_EXTRA="motor_model:=true"
one() {   # one <spot> <sdf> <world> <x> <y> <z> <yaw>
  local spot=$1; shift
  echo "$(date +%T) SET_START $spot" >> $L/run_rough_set.txt
  if [ "$spot" = F ]; then SIM_GATE_HEAVY=0 ~/swerve_metrics/masqiller_tests/sim_gate.sh 5000 || return 1
  else SIM_GATE_HEAVY=1 ~/swerve_metrics/masqiller_tests/sim_gate.sh 7500 || return 1; fi
  TAG=fastsim_set_$spot SPOT=$spot OUT=$L/rough_set_$spot.jsonl timeout 900 ./harness_w.sh "$@" \
    $HOME/swerve_metrics/fastsim/gz/rough_set.py > $L/run_rough_set_$spot.txt 2>&1
  local rc=$?
  echo "$(date +%T) SET_DONE $spot rc=$rc" >> $L/run_rough_set.txt
}
one A $RUB challenge 6.0 -12.0 3.13 0.0
one B $RUB challenge -7.0 1.5 4.06 2.897
one C $RUB challenge -5.5 1.0 3.95 3.124
one F $FLAT masqiller_test -0.5 3.5 0.12 0.0
echo "$(date +%T) SET_ALL_DONE" >> $L/run_rough_set.txt
