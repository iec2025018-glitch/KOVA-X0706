#!/bin/bash
# queue_v7g.sh <zbase_off 0|1>: gap-in-vegetation guard install (cmp-guarded, no gz younger than 90 s) -> Y2b_meadow_lean_v7g via a
# rec_y2b.sh copy (DOM 52, T_SIM 320, T_WALL 1500); zbase_off=1 -> harness launch copy with cloud_zalign_base_gain 0 for this run only.
RS=$HOME/swerve_metrics/masqiller_tests/risk_suite; cd $RS; R=$HOME/swerve_metrics/masqiller_tests/results; D=$HOME/ros2_ws/src/masqiller_reconfig; SP=/tmp/claude-1000/s/866732605056/scratchpad
young() { for p in $(pgrep -x gz-sim-main); do [ "$(ps -o etimes= -p $p | tr -d ' ')" -lt 90 ] 2>/dev/null && return 0; done; return 1; }
while young; do sleep 10; done
L=$D/scripts/reconfig_core.py
if cmp -s $L $R/reconfig_core.py.pre_gapveg; then cp $R/reconfig_core.py.gapveg_staged $L.tmp && chmod --reference=$L $L.tmp && mv $L.tmp $L && python3 -m py_compile $L \
   && cp $R/test_passage_exit.py.gapveg_staged $D/test/test_passage_exit.py && echo "$(date +%T) gapveg installed $(md5sum < $L | cut -c1-12)"
   ( source /opt/ros/lyrical/setup.bash; cd $D/test && timeout 200 python3 -m pytest -q test_passage_exit.py 2>&1 | tail -n 1 )
else echo "$(date +%T) CMP FAILED: gapveg not installed"; fi > runs/gapveg_install.txt 2>&1
X=""; [ "$1" = 1 ] && X="STACK_LAUNCH=$RS/stack_mapperparam.launch.py MAPPER_PARAMS='{\"cloud_zalign_base_gain\": 0.0}' "
sed "s|^DOM=52 PROFILE=lean SIM_GATE_PRIORITY=1 MEM_MIN=5500 T_SIM=200 |${X}DOM=52 PROFILE=lean SIM_GATE_PRIORITY=1 MEM_MIN=5500 T_SIM=320 T_WALL=1500 |" $HOME/swerve_metrics/masqiller_tests/grassfix/yos/rec_y2b.sh > $SP/rec_y2b_v7g.sh
grep -q "T_SIM=320" $SP/rec_y2b_v7g.sh || { echo "rec_y2b patch failed" >> runs/gapveg_install.txt; exit 3; }
DOM=52 nohup setsid ./live_info.sh Y2b_meadow_lean_v7g 52 yosemite_core_fast yosemite_reconf > /dev/null 2>&1 &
( source /opt/ros/lyrical/setup.bash; export ROS_DOMAIN_ID=52 GZ_IP=127.0.0.1 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
  until grep -q "stack started" runs/Y2b_meadow_lean_v7g/run.txt 2>/dev/null; do sleep 5; done; sleep 20
  timeout 20 ros2 param get /elevation_mapper cloud_zalign_base_gain ) > runs/v7g_param_check.txt 2>&1 &
bash $SP/rec_y2b_v7g.sh Y2b_meadow_lean_v7g > runs/Y2b_meadow_lean_v7g.out 2>&1
python3 rs_analyze.py runs/Y2b_meadow_lean_v7g > runs/Y2b_meadow_lean_v7g.analyze.txt 2>&1
f=~/swerve_metrics/.yosemite_live; sed "s/^STATUS=.*//" $f > $f.tmp; { echo STATUS=ended; echo "ENDED=$(date "+%F %T")"; cat $f.tmp; } > $f.t2; rm -f $f.tmp; mv $f.t2 $f
