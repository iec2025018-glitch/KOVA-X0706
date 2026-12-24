#!/bin/bash
# policyfix final runs: wait for course_after, then yos 330 (A/B), then the 555 default (bank + passages)
cd $HOME/swerve_metrics/masqiller_tests/results/policyfix
while kill -0 120732 2>/dev/null; do sleep 10; done
F=$PWD/cfg_demo_noobst.yaml
./pf_run.sh yosemite_reconf yos_after $PWD/code_new $F jgb37_520_12v_330rpm
m555() { v=$(grep -m1 -E '^\s+variant:' $HOME/ros2_ws/src/swerve_sim_env/config/masqiller_models/motor_model.yaml | awk '{print $2}')
         echo "$(date +%T) yaml variant before $1: $v" >> chain5.variants; case $v in *555*) echo "";; *) echo ga37_555_12v_200rpm_enc;; esac; }
./pf_run.sh yosemite_reconf yos_555 $PWD/code_live $F $(m555 yos_555)
./pf_run.sh reconf course_555 $PWD/code_live $F $(m555 course_555)
./pf_run.sh flaws flaws_555 $PWD/code_live $F $(m555 flaws_555)
