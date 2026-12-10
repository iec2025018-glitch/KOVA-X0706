#!/bin/bash
# A4 speed benchmark, one run at a time, after the other headless sims have finished
P=$HOME/swerve_metrics/masqiller_tests; cd $P
FLAT=$HOME/ros2_ws/install/masqiller_description/share/masqiller_description/worlds/masqiller_test.sdf
busy() { for p in $(pgrep -x gz-sim-main 2>/dev/null; pgrep -f '^/opt/ros/lyrical/opt/gz_sim_vendor/libexec/gz/sim10/gz-sim-main' 2>/dev/null); do
  tr '\0' '\n' < /proc/$p/environ 2>/dev/null | grep -q '^GZ_PARTITION=.' && tr '\0' '\n' < /proc/$p/environ | grep -qv '^GZ_PARTITION=rtfb$' && echo 1; done | grep -c 1; }
until [ "$(busy)" -eq 0 ]; do sleep 60; done
echo "machine quiet at $(date +%T); load $(cut -d' ' -f1 /proc/loadavg)"
export DOM=84 PART=rtfb
run() { local tag=$1; shift; TAG=$tag timeout 900 "$@" > results/$tag.txt 2>&1; echo "$tag: $(grep -o 'REPORT.*' results/$tag.txt) load $(cut -d' ' -f1 /proc/loadavg)"; }
CASE=all_cascade run rtf2_all ./harness_w.sh $FLAT masqiller_test -8 -6 0.12 0 rtf.py
CASE=all_stages LAUNCH_EXTRA="cascade:=stages" run rtf2_stages ./harness_w.sh $FLAT masqiller_test -8 -6 0.12 0 rtf.py
CASE=all_nocascade LAUNCH_EXTRA="cascade:=false" run rtf2_nocasc ./harness_w.sh $FLAT masqiller_test -8 -6 0.12 0 rtf.py
CASE=nosensors_cascade SENSORS=false run rtf2_nosens ./harness_w.sh $FLAT masqiller_test -8 -6 0.12 0 rtf.py
CASE=notof_stages LAUNCH_EXTRA="cascade:=stages drop_sensors:=tof" run rtf2_notof_stages ./harness_w.sh $FLAT masqiller_test -8 -6 0.12 0 rtf.py
CASE=step2ms_cascade run rtf2_2ms ./harness_w.sh $P/flat_2ms.sdf masqiller_test -8 -6 0.12 0 rtf.py
CASE=step2ms_stages LAUNCH_EXTRA="cascade:=stages" run rtf2_2ms_stages ./harness_w.sh $P/flat_2ms.sdf masqiller_test -8 -6 0.12 0 rtf.py
echo RTF2_DONE
