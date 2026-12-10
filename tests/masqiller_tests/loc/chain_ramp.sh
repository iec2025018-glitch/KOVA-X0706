#!/bin/bash
cd ~/swerve_metrics/masqiller_tests/loc
until grep -q "done dev1\|WORLD DIED" results/dev1.txt 2>/dev/null; do sleep 20; done
LAUNCH_EXTRA="cascade:=stages odom_tf:=false sensor_noise:=datasheet sensor_delay:=false motor_model:=true drop_sensors:=tof,camera_rear surface:=sand" \
SCEN="ramp:2" SPEED=0.3 FRAMES=1 BAG=1 TEST_TIMEOUT=1800 ./harness.sh ramp1 $PWD/worlds/loc_arena_asphalt.sdf loc_arena -10.5 -6.0 0.12 0.0 loc_run.py > results/ramp1.txt 2>&1
