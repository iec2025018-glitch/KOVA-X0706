#!/bin/bash
# lean-then-go + static climb caps validation (live code snapshot code_live3, default motor), live mapper, demo cfg
cd $HOME/swerve_metrics/masqiller_tests/results/policyfix
for t in yos_555b course_555b; do v=$(grep -m1 -E '^\s+variant:' $HOME/ros2_ws/src/swerve_sim_env/config/masqiller_models/motor_model.yaml | awk '{print $2}'); echo "$(date +%T) yaml variant before $t: $v" >> chain.variants
  case $t in yos*) W=yosemite_reconf;; *) W=reconf;; esac
  PF_MAPPER=live ./pf_run.sh $W $t $PWD/code_live3 $HOME/swerve_metrics/masqiller_tests/planning/demo/reconf_demo.yaml; done
