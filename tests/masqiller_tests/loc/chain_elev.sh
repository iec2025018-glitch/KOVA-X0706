#!/bin/bash
# after ramp1: elev_climb10-style check with the mapper on the estimated attitude (fused), then the gt baseline
# (same build of elevation_mapper, same spawn args; imu_filter on so /imu/data_filtered is logged in both).
cd ~/swerve_metrics/masqiller_tests/loc
until grep -q "done ramp1\|WORLD DIED" results/ramp1.txt 2>/dev/null; do sleep 20; done
V=$HOME/ros2_ws/install/swerve_sim_env/share/swerve_sim_env/worlds/validation/validation_courses.sdf
for A in fused gt; do
  LAUNCH_EXTRA="cascade:=stages odom_tf:=false imu_filter:=true" ELEV_ATT=$A DRIVE="0.2,0,13" EDGE_X=1.0 \
  TEST_TIMEOUT=900 ./harness.sh elev_$A $V validation_courses -1.0 5.0 0.12 0 elev_att.py > results/elev_$A.txt 2>&1
done
