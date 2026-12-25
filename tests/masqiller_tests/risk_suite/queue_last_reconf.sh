#!/bin/bash
# queue_last_reconf.sh (25 Dec 20:00): reconf slot, last hour: change 40 repeats on the reconf course (R_reconf_yield_r2/_r3).
RS=$HOME/swerve_metrics/masqiller_tests/risk_suite; cd $RS
END=$(date -d "21:05" +%s); ST=runs/last_reconf_done.txt; log() { echo "$(date +%T) $*" >> $ST; }
for k in r2 r3; do left=$((END - $(date +%s)))
  [ $left -lt 600 ] && { log "R_reconf_yield_$k SKIPPED (left ${left}s)"; continue; }
  log "R_reconf_yield_$k start"
  env REMOTE_SLOT=yield ROS_DOMAIN_ID=51 GZ_PARTITION=rs_yield MEM_MIN=3000 PROFILE=lean T_SIM=200 T_WALL=$((left - 120)) \
    STACK_LAUNCH=$RS/stack_yield.launch.py RECONF_PARAMS='{"slope_cap_yield_m": 1.5}' ./rs_run.sh R_reconf_yield_$k reconf > runs/R_reconf_yield_$k.out 2>&1
  python3 rs_analyze.py runs/R_reconf_yield_$k > runs/R_reconf_yield_$k.analyze.txt 2>&1
  log "R_reconf_yield_$k $(tail -n 1 runs/R_reconf_yield_$k.analyze.txt)"
done
log "queue end"
