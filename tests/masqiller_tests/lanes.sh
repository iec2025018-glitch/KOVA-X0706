#!/bin/bash
# all remaining tests in three parallel lanes (own ROS domain + gz partition each), then the RTF set back-to-back
P=$HOME/swerve_metrics/masqiller_tests; cd $P; mkdir -p results
FLAT=$HOME/ros2_ws/install/masqiller_description/share/masqiller_description/worlds/masqiller_test.sdf
SH=$HOME/ros2_ws/install/swerve_sim_env/share/swerve_sim_env
run() { local tag=$1; shift; TAG=$tag timeout 1500 "$@" > results/$tag.txt 2>&1; echo "$tag: $(grep -o 'REPORT.*' results/$tag.txt | cut -c1-150 || true) [$(grep -m1 -E 'controllers active|WORLD DIED' results/$tag.txt)]"; }
laneA() { export DOM=70 PART=laneA
  run y_phys ./harness_w.sh $P/yosemite_masq.sdf yosemite_real 9.5 -6.5 4.40 0.0 physics_check.py
  run y_tele ./harness_w.sh $P/yosemite_masq.sdf yosemite_real 9.5 -6.5 4.40 0.0 tele.py
  SENSORS=false LAUNCH_EXTRA="payload_kg:=6" run y_pay6 ./harness_w.sh $P/yosemite_masq.sdf yosemite_real 9.5 -6.5 4.40 0.0 physics_check.py
  SENSORS=false run y_wind ./harness_w.sh $P/yosemite_masq_wind.sdf yosemite_real 9.5 -6.5 4.40 0.0 wind.py; echo LANE_A_DONE; }
laneB() { export DOM=71 PART=laneB SENSORS=false
  run flat_1ms ./harness_w.sh $FLAT masqiller_test -8 -6 0.12 0 physics_check.py
  run flat_halfms ./harness_w.sh $P/flat_halfstep.sdf masqiller_test -8 -6 0.12 0 physics_check.py
  LAUNCH_EXTRA="payload_kg:=3" run payload3 ./harness_w.sh $FLAT masqiller_test -8 -6 0.12 0 physics_check.py; echo LANE_B_DONE; }
laneC() { export DOM=72 PART=laneC
  SENSORS=false LAUNCH_EXTRA="payload_kg:=6" run payload6 ./harness_w.sh $FLAT masqiller_test -8 -6 0.12 0 physics_check.py
  SENSORS=false run wind ./harness_w.sh $P/flat_wind.sdf masqiller_test -8 -6 0.12 0 wind.py
  run tele_flat ./harness_w.sh $P/tele_world.sdf masqiller_test -1.2 0 0.12 0 tele.py
  run rubicon3 ./harness_w.sh $SH/worlds/roboterrain/rt_rubicon.sdf challenge -6.5 -2.5 4.1 1.5708 physics_check.py; echo LANE_C_DONE; }
laneA & sleep 30; laneB & sleep 30; laneC & wait
echo PARALLEL_DONE
# RTF attribution: one at a time so they don't slow each other
export DOM=73 PART=rtf
CASE=all_sensors run rtf_all ./harness_w.sh $FLAT masqiller_test -8 -6 0.12 0 rtf.py
CASE=no_sensors SENSORS=false run rtf_none ./harness_w.sh $FLAT masqiller_test -8 -6 0.12 0 rtf.py
CASE=no_tof LAUNCH_EXTRA="drop_sensors:=tof" run rtf_notof ./harness_w.sh $FLAT masqiller_test -8 -6 0.12 0 rtf.py
CASE=no_camera LAUNCH_EXTRA="drop_sensors:=d435i" run rtf_nocam ./harness_w.sh $FLAT masqiller_test -8 -6 0.12 0 rtf.py
CASE=no_lidar LAUNCH_EXTRA="drop_sensors:=lidar_l2" run rtf_nolidar ./harness_w.sh $FLAT masqiller_test -8 -6 0.12 0 rtf.py
echo ALL_DONE
