#!/bin/bash
# 25 Dec copy for the v9 live run: T_SIM 320 (200 was too short for the reverse leg, Y2b_v7), REC=1 video, tap PID renamed (the old REC=$! clobbered the REC=1 video switch)
# rec_y2b.sh <tag>: Y2b meadow run (rs_run.sh, DOM 52) + passive recorders (camera frames 1 Hz, L2 clouds 2.5 Hz, cells
# 0.5 Hz) into grassfix/yos/<tag>_rec/{cam,lidar} so a failure can be replayed with full history. Read-only taps, niced.
TAG=${1:-Y2b_meadow_lean_v5}; Y=$HOME/swerve_metrics/masqiller_tests/grassfix/yos; O=$Y/${TAG}_rec; rm -rf $O; mkdir -p $O
cd $HOME/swerve_metrics/masqiller_tests/risk_suite
( sleep 55; source /opt/ros/lyrical/setup.bash; source $HOME/ros2_ws/install/setup.bash
  export ROS_DOMAIN_ID=52 GZ_IP=127.0.0.1 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
  cd $Y; nice -n 15 timeout 1500 python3 tap.py $O/cam 1450 1.0 > $O/tap.log 2>&1 &
  nice -n 15 timeout 1500 python3 ltap.py $O/lidar 1450 0.4 > $O/ltap.log 2>&1 & wait ) &
TAPPID=$!
REC=1 DOM=52 PROFILE=lean SIM_GATE_PRIORITY=1 MEM_MIN=5500 T_SIM=320 LEGS=2 ./rs_run.sh $TAG yosemite_meadow
rc=$?
pkill -INT -P $TAPPID 2>/dev/null; for p in $(pgrep -f "^python3 (tap|ltap).py $O/" 2>/dev/null); do kill -INT $p; done
wait $TAPPID 2>/dev/null; echo "recorded: $(ls $O/cam/frames 2>/dev/null | wc -l) cam frames, $(ls $O/lidar/clouds 2>/dev/null | wc -l) clouds"
exit $rc
