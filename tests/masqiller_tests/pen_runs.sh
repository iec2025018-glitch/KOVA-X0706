#!/bin/bash
P=$HOME/swerve_metrics/masqiller_tests; cd $P
SH=$HOME/ros2_ws/install/swerve_sim_env/share/swerve_sim_env
waitmem() { until [ $(free -m | awk '/Mem:/{print $7}') -ge 4000 ]; do sleep 30; done; }
run() { local tag=$1; shift; waitmem; TAG=$tag timeout 1200 "$@" > results/$tag.txt 2>&1; echo "$tag: $(grep -o 'REPORT.*' results/$tag.txt || tail -2 results/$tag.txt)"; }
export DOM=85 PART=pen SENSORS=false
CASE=cyl_ode LAUNCH_EXTRA="cascade:=stages" run pen_cyl_ode ./harness_w.sh $SH/worlds/roboterrain/rt_rubicon.sdf challenge -6.5 -2.5 4.1 1.5708 pen_test.py
CASE=cyl_bullet LAUNCH_EXTRA="cascade:=stages" run pen_cyl_bullet ./harness_w.sh $P/rubicon_bullet.sdf challenge -6.5 -2.5 4.1 1.5708 pen_test.py
CASE=sphere_ode LAUNCH_EXTRA="cascade:=stages wheel_collision:=sphere" run pen_sph_ode ./harness_w.sh $SH/worlds/roboterrain/rt_rubicon.sdf challenge -6.5 -2.5 4.1 1.5708 pen_test.py
echo PEN_DONE
