#!/bin/bash
# 11 Dec re-run: (1) boot logger now records homing from power-up (initial 20,-35,60,-10 deg was never checked);
# (2) stepper plant now has the +-90 deg steer end stop (open-loop kerb ran to 258 deg before).
cd $HOME/swerve_metrics/research/steer_encoders/sim
export GZ_IP=127.0.0.1 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
run() { local tag=$1 sc=$2; shift 2; LAUNCH_EXTRA="$*" ./harness.sh $tag enc_test.py $sc > results/$tag.txt 2>&1; echo "$(date +%T) $tag: $(tail -1 results/$tag.txt)"; }
run C_closed2 "" stepper_model:=true steer_encoders:=true lift_encoders:=true initial_steer_deg:=20,-35,60,-10
run B_open2 "" stepper_model:=true
echo RUN_ALL2_DONE
