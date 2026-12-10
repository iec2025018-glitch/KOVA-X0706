#!/bin/bash
P=$HOME/swerve_metrics/masqiller_tests; cd $P
FLAT=$HOME/ros2_ws/install/masqiller_description/share/masqiller_description/worlds/masqiller_test.sdf
SH=$HOME/ros2_ws/install/swerve_sim_env/share/swerve_sim_env
run() { local tag=$1; shift; TAG=$tag timeout 1500 "$@" > results/$tag.txt 2>&1; echo "$tag: $(grep -o 'REPORT.*' results/$tag.txt | cut -c1-150 || true) [$(grep -m1 -E 'controllers active|WORLD DIED' results/$tag.txt)]"; }
a() { export DOM=77 PART=pre1 SENSORS=false
  LAUNCH_EXTRA="spring_preload_shift:=-0.008" run flat_pre8 ./harness_w.sh $FLAT masqiller_test -8 -6 0.12 0 physics_check.py
  LAUNCH_EXTRA="spring_preload_shift:=-0.008 payload_kg:=6" run pay6_pre8 ./harness_w.sh $FLAT masqiller_test -8 -6 0.12 0 physics_check.py; }
b() { export DOM=78 PART=pre2 SENSORS=false
  LAUNCH_EXTRA="spring_preload_shift:=-0.008" run rub_pre8 ./harness_w.sh $SH/worlds/roboterrain/rt_rubicon.sdf challenge -6.5 -2.5 4.1 1.5708 physics_check.py; }
a & sleep 15; b & wait; echo FIXES2_DONE
# speed attribution, one at a time (the Yosemite window stays open, so compare these with each other)
export DOM=73 PART=rtf
CASE=all_sensors run rtf_all ./harness_w.sh $FLAT masqiller_test -8 -6 0.12 0 rtf.py
CASE=no_sensors SENSORS=false run rtf_none ./harness_w.sh $FLAT masqiller_test -8 -6 0.12 0 rtf.py
CASE=no_tof LAUNCH_EXTRA="drop_sensors:=tof" run rtf_notof ./harness_w.sh $FLAT masqiller_test -8 -6 0.12 0 rtf.py
CASE=no_camera LAUNCH_EXTRA="drop_sensors:=d435i" run rtf_nocam ./harness_w.sh $FLAT masqiller_test -8 -6 0.12 0 rtf.py
CASE=no_lidar LAUNCH_EXTRA="drop_sensors:=lidar_l2" run rtf_nolidar ./harness_w.sh $FLAT masqiller_test -8 -6 0.12 0 rtf.py
CASE=no_cascade SENSORS=false LAUNCH_EXTRA="cascade:=false" run rtf_nocascade ./harness_w.sh $FLAT masqiller_test -8 -6 0.12 0 rtf.py
echo RTF_DONE
