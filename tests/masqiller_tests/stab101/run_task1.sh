#!/bin/bash
# Task 1 sims (11 Dec electronics update): D1 flip replay + normal driving with the guard, electronics on;
# then the tilt-table check with electronics. One sim at a time, all through sim_gate (harness.sh).
H=$HOME/swerve_metrics/masqiller_tests; cd $H; S=$H/stab101
SH=$HOME/ros2_ws/install/swerve_sim_env/share/swerve_sim_env
RUB="$SH/worlds/roboterrain/rt_rubicon.sdf challenge -6.5 -2.5 4.1 1.5708"
DROP="drop_sensors:=tof,d435i,lidar,camera_rear,imu_"
export ROBOT_ENV="MASQILLER_ELECTRONICS=true"
if [ -z "$ONLY" ] || [ "$ONLY" = d1 ]; then
OUT=$S/d1_guard_monitor.json SIDECAR=$S/guard_monitor.py TAG=d1full CASE=full LAUNCH_EXTRA="$DROP stability_guard:=true" \
  HARNESS_TIMEOUT=2400 $S/harness.sh $RUB $S/tip_repro.py > $S/d1_full.txt 2>&1
echo "d1: $(grep REPORT $S/d1_full.txt)"
fi
if [ -z "$ONLY" ] || [ "$ONLY" = phys ]; then
OUT=$S/phys_guard_monitor.json SIDECAR=$S/guard_monitor.py TAG=d1phys LAUNCH_EXTRA="$DROP stability_guard:=true" \
  HARNESS_TIMEOUT=1800 $S/harness.sh $RUB physics_check.py > $S/d1_phys.txt 2>&1
echo "phys: $(grep -c REPORT $S/d1_phys.txt)"
fi
echo TASK1_SIMS_DONE
