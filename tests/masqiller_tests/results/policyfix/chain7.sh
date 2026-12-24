#!/bin/bash
# after yos_555: reproduce the integration stall (live code + live mapper with vegetation, live demo cfg, obstacle guard on)
cd $HOME/swerve_metrics/masqiller_tests/results/policyfix
while kill -0 176047 2>/dev/null; do sleep 10; done
mkdir -p code_live2; cp -p $HOME/ros2_ws/src/masqiller_reconfig/scripts/*.py code_live2/
PF_MAPPER=live PF_WALL_S=1500 ./pf_run.sh reconf course_live $PWD/code_live2 $HOME/swerve_metrics/masqiller_tests/planning/demo/reconf_demo.yaml
./pf_run.sh yosemite_reconf yos_after $PWD/code_new $PWD/cfg_demo_noobst.yaml jgb37_520_12v_330rpm
