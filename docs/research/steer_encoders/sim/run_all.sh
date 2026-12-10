#!/bin/bash
# Steering-encoder evaluation: A ideal steering (no stepper model), B stepper model + open loop (step counter),
# C stepper model + AS5600 closed loop (+ auto-homing from random power-up angles). Same scenarios in each.
cd $HOME/swerve_metrics/research/steer_encoders/sim
run() { local tag=$1; shift; LAUNCH_EXTRA="$*" ./harness.sh $tag enc_test.py > results/$tag.txt 2>&1; echo "$(date +%T) $tag: $(tail -1 results/$tag.txt)"; }
[ "${SKIP_B:-0}" = 1 ] || run B_open stepper_model:=true
[ "${SKIP_C:-0}" = 1 ] || run C_closed stepper_model:=true steer_encoders:=true lift_encoders:=true initial_steer_deg:=20,-35,60,-10
echo RUN_ALL_DONE
