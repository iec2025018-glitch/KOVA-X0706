#!/bin/bash
# levelling re-test with working lifts (lift_actuator fix), sequential, waits for free memory
P=$HOME/swerve_metrics/masqiller_tests; cd $P
SH=$HOME/ros2_ws/install/swerve_sim_env/share/swerve_sim_env
RUB="$SH/worlds/roboterrain/rt_rubicon.sdf challenge -6.5 -2.5 4.1 1.5708"
waitmem() { until [ $(free -m | awk '/Mem:/{print $7}') -ge 4000 ]; do sleep 30; done; }
run() { local tag=$1; shift; waitmem; TAG=$tag timeout 1500 "$@" > results/$tag.txt 2>&1; echo "$tag: $(grep -o 'REPORT.*' results/$tag.txt | cut -c1-600 || true)"; }
export DOM=81 PART=l1; LAUNCH_EXTRA="drop_sensors:=tof,d435i,lidar_l2" run lev3_off ./harness_w.sh $RUB lev_rest.py
export DOM=82 PART=l2; LAUNCH_EXTRA="drop_sensors:=tof,d435i,lidar_l2 leveler:=true level_body:=false" run lev3_twist ./harness_w.sh $RUB lev_rest.py
export DOM=83 PART=l3; LAUNCH_EXTRA="drop_sensors:=tof,d435i,lidar_l2 leveler:=true level_body:=true" run lev3_full ./harness_w.sh $RUB lev_rest.py
echo LEV3_DONE
