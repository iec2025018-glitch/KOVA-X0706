#!/bin/bash
# C_closed2 (10:19) was invalid: stepper_model.py had lost its exec bit (atomic edit 10:14, restored 10:42).
while kill -0 450937 2>/dev/null; do sleep 30; done
cd $HOME/swerve_metrics/research/steer_encoders/sim
export GZ_IP=127.0.0.1 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
LAUNCH_EXTRA="stepper_model:=true steer_encoders:=true lift_encoders:=true initial_steer_deg:=20,-35,60,-10" ./harness.sh C_closed3 enc_test.py "" > results/C_closed3.txt 2>&1; rc=$?; echo "$(date +%T) C_closed3 rc $rc"
echo RUN_ALL3_DONE
