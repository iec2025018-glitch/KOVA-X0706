#!/bin/bash
# Steering-encoder evaluation, strictly one sim at a time on ROS domain 106 (harness.sh also holds a domain lock):
#   A_ideal  ideal steering (no stepper model)       [run first; its kerb scenario is re-run as A_kerb]
#   C_closed stepper model + AS5600 closed loop, auto-homing from random power-up angles 20,-35,60,-10 deg
#   B_open   stepper model + open loop (step counter, homed by a switch)
cd $HOME/swerve_metrics/research/steer_encoders/sim
run() { local tag=$1 sc=$2; shift 2; LAUNCH_EXTRA="$*" ./harness.sh $tag enc_test.py $sc > results/$tag.txt 2>&1; echo "$(date +%T) $tag: $(tail -1 results/$tag.txt)"; }
run C_closed "" stepper_model:=true steer_encoders:=true lift_encoders:=true initial_steer_deg:=20,-35,60,-10
run B_open "" stepper_model:=true
run A_kerb kerb
echo RUN_ALL_DONE
