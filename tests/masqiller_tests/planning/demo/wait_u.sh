#!/bin/bash
# wait_u.sh <leg> <u> <name>: wait until the robot passes u on that leg (or 9.5 min), then save both windows
cd $HOME/swerve_metrics/masqiller_tests/planning/demo
for i in $(seq 115); do sleep 5; IFS=, read -r t l x r < <(tail -1 logs/reconf_trace.csv); awk "BEGIN{exit !($l>$1 || ($l==$1 && ($l%2==0 ? $x>$2 : $x<$2)))}" 2>/dev/null && break; done
python3 win.py shot logs/s_$3.png "Gazebo Sim"; python3 win.py shot logs/s_$3p.png "Masqiller: vision"
awk -F, 'NR==1||NR%15==0' logs/reconf_trace.csv | cut -d, -f1,2,3,4,7- | tail -22; grep mission_bt logs/stack.log | tail -5 | cut -c1-230; free -m | sed -n 2p; date +%T
