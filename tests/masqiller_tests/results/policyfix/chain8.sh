#!/bin/bash
cd $HOME/swerve_metrics/masqiller_tests/results/policyfix
while kill -0 177348 2>/dev/null; do sleep 10; done
v=$(grep -m1 -E '^\s+variant:' $HOME/ros2_ws/src/swerve_sim_env/config/masqiller_models/motor_model.yaml | awk '{print $2}'); echo "$(date +%T) yaml variant before yos_555: $v" >> chain.variants
./pf_run.sh yosemite_reconf yos_555 $PWD/code_live2 $PWD/cfg_demo_noobst.yaml
./pf_run.sh yosemite_reconf yos_after $PWD/code_new $PWD/cfg_demo_noobst.yaml jgb37_520_12v_330rpm
