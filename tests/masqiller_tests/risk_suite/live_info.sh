#!/bin/bash
# live_info.sh <run tag> <DOM> <WORLD_NAME> <DEMO_WORLD>: write ~/swerve_metrics/.yosemite_live (GUI attach details) once the
# run's gz server is up (waits up to 15 min). Started by queue_local.sh next to each Yosemite run.
TAG=$1; DOM=$2; WN=$3; DW=$4; PART=test${DOM}_$TAG; RS=$HOME/swerve_metrics/masqiller_tests/risk_suite
for i in $(seq 180); do
  grep -q "robot up" $RS/runs/$TAG/run.txt 2>/dev/null && break; sleep 5; done
P=$(for p in $(pgrep -x gz-sim-main); do tr '\0' '\n' < /proc/$p/environ 2>/dev/null | grep -qx GZ_PARTITION=$PART && echo $p; done | head -1)
printf 'GZ_PARTITION=%s\nROS_DOMAIN_ID=%s\nGZ_IP=127.0.0.1\nROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST\nWORLD_NAME=%s\nDEMO_WORLD=%s\nMODEL=masqiller\nRUN_DIR=%s\nSERVER_PID=%s\nGUI_CONFIG=%s\nSTARTED=%s\n' \
  $PART $DOM $WN $DW $RS/runs/$TAG "$P" $HOME/swerve_metrics/masqiller_tests/planning/demo/gui_yosemite.config "$(date '+%F %T')" > $HOME/swerve_metrics/.yosemite_live.tmp
mv $HOME/swerve_metrics/.yosemite_live.tmp $HOME/swerve_metrics/.yosemite_live
