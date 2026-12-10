#!/bin/bash
# User-ordered priority (11 Dec, after the 04:27 reboot): SLAM + Nav2 first. Domain 88 / plan1, strictly sequential.
cd $HOME/swerve_metrics/masqiller_tests/planning
# resumable (05:15): skip a run whose result already has a REPORT from a clean run
done_() { grep -q "^REPORT" results/$1.txt 2>/dev/null && echo "$(date +%T) skip $1 (done)"; }
G='10.7,-2.2;11.8,2.2;13.0,6.5;14.2,10.9;15.3,15.2;16.5,19.6;17.7,23.9;18.8,28.3;20.0,32.6;21.1,37.0'
R='-8.5,1.5;-6.5,2.0;-6.5,0.0;-9.5,0.0;-10.5,2.0;-11.5,0.5;-11.0,-1.5;-9.0,-2.0;-7.5,-1.0;-8.5,-1.0'
Y='212.7,-17.9;208.9,-15.3;205.1,-12.7;201.3,-10.1;197.5,-7.5;193.7,-4.9;189.9,-2.3;186.1,0.3;182.3,2.9;178.5,5.5'
GL="cascade:=stages odom_tf:=false stability_guard:=true"
done_ nav_terrain1 || { echo "$(date +%T) nav_terrain1";  PART=plan1 FOOTPRINT_TEST=1 ./run.sh nav_terrain1 nav_test.py flat; }
done_ nav_base1 || { echo "$(date +%T) nav_base1";     PART=plan1 NAV_ARGS="terrain:=false footprint:=false" ./run.sh nav_base1 nav_test.py flat; }
done_ slam_a1m8_flat || { echo "$(date +%T) slam_flat";     PART=plan1 MAPNAME=flat_slam_a1m8 ./run.sh slam_a1m8_flat slam_test.py flat; }
done_ slam_a1m8_walled || { echo "$(date +%T) slam_walled";   PART=plan1 WALLED=1 MAPNAME=flat_walled_slam_a1m8 ./run.sh slam_a1m8_walled slam_test.py walled; }
export GOAL_TIMEOUT=200
done_ gate_rubicon1 || { echo "$(date +%T) gate_rubicon1"; LAUNCH_EXTRA="$GL" PART=plan1 MODE=rubicon GOALS=$R ./run.sh gate_rubicon1 nav_test.py rubicon -8.5 -1.0 4.3 1.5708; }
done_ gate_yosemite_gentle || { echo "$(date +%T) gate_yos_gentle"; LAUNCH_EXTRA="$GL" PART=plan1 MODE=yosemite GOALS=$G ./run.sh gate_yosemite_gentle nav_test.py yosemite 9.5 -6.5 4.23 1.309; }
done_ gate_yosemite_gentle_motor || { echo "$(date +%T) gate_yos_gentle_motor"; LAUNCH_EXTRA="$GL motor_model:=true" PART=plan1 MODE=yosemite GOALS=$G ./run.sh gate_yosemite_gentle_motor nav_test.py yosemite 9.5 -6.5 4.23 1.309; }
done_ gate_rubicon1_motor || { echo "$(date +%T) gate_rubicon1_motor"; LAUNCH_EXTRA="$GL motor_model:=true" PART=plan1 MODE=rubicon GOALS=$R ./run.sh gate_rubicon1_motor nav_test.py rubicon -8.5 -1.0 4.3 1.5708; }
done_ gate_yosemite1 || { echo "$(date +%T) gate_yosemite1"; LAUNCH_EXTRA="$GL" PART=plan1 MODE=yosemite GOALS=$Y ./run.sh gate_yosemite1 nav_test.py yosemite 216.5 -20.5 11.15 2.54; }
echo "$(date +%T) PRIO_PLAN_DONE"
