#!/bin/bash
W=$HOME/swerve_metrics/masqiller_tests/rtf_work; cd $W
until grep -q VBATCH_DONE logs/vbatch2.log; do sleep 15; done
./batch.sh list_abl.txt > logs/batch_abl.log 2>&1
CLOCK=200 FAST=1 ./phys_check.sh p_1ms $HOME/ros2_ws/install/swerve_sim_env/share/swerve_sim_env/worlds/validation/validation_courses.sdf
echo "$(date +%T) p_1ms done" >> logs/batch_abl.log
CLOCK=200 FAST=1 ./phys_check.sh p_2ms $W/worlds/validation_courses_2ms.sdf
echo "$(date +%T) p_2ms done; AFTER2_DONE" >> logs/batch_abl.log
