#!/bin/bash
# 11 Dec: D2 = rigid-ground strip escape (20 s at 0.15 m/s could not clear the strip in D);
#         C2 = loose-bed rest at 1 ms on the regenerated soil_test_1ms.sdf (C used a stale 29.48 mm world).
cd ~/swerve_metrics/research/terramechanics
export GZ_IP=127.0.0.1 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
TAG=D2 TESTS=strip STRIP_S=30 ./soil_harness.sh $PWD/soil_test.sdf soil_test -5 -6 0.12 0 soil_tests.py > logs_run_D2.out 2>&1; echo "D2 rc $?"
TAG=C2 TESTS=rest LAUNCH_EXTRA="soil_model:=true soil_zones:=$PWD/soil_zones.yaml" ./soil_harness.sh $PWD/soil_test_1ms.sdf soil_test -5 -6 0.12 0 soil_tests.py > logs_run_C2.out 2>&1; echo "C2 rc $?"
echo SOIL_RERUN2_DONE
