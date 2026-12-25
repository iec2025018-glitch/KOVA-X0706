#!/bin/bash
# queue_after_fix.sh: after final_staged/fixes is installed (live md5 == STAGED.md5), rerun F2 (sensor freeze), G3 (BMS
# cut, 3 % SoC) and one plain reconf lap (regression), sequentially via sim_gate, DOM 47, all done by 08:15.
# Main's rule (06:47): start a sim only while `free -m` available >= 8000 MB (also enforced inside sim_gate: MEM_MIN 5500 + reserve 2500).
RS=$HOME/swerve_metrics/masqiller_tests/risk_suite; cd $RS
FX=$HOME/swerve_metrics/masqiller_tests/results/final_staged/fixes
END=$(date -d "08:15" +%s); ST=runs/after_fix_done.txt
log() { echo "$(date +%T) $*" >> $ST; }
installed() { ( cd $HOME/ros2_ws/src && md5sum -c --quiet $FX/STAGED.md5 > /dev/null 2>&1 ); }
log "waiting for the install"
until installed; do [ $(date +%s) -ge $((END - 900)) ] && { log "fixes never installed: nothing run"; exit 1; }; sleep 15; done
log "install detected"
r() { local tag=$1 t=$2 need=$3; shift 3
  while [ $(free -m | awk '/^Mem:/{print $7}') -lt 8000 ]; do
    [ $(( END - $(date +%s) )) -lt $need ] && { log "$tag SKIPPED (available < 8000 MB until too late)"; return 1; }; sleep 15; done
  local left=$((END - $(date +%s))); [ $left -lt $need ] && { log "$tag SKIPPED (left ${left}s < ${need}s)"; return 1; }
  local tw=$((left - 300)); [ $tw -gt 1500 ] && tw=1500
  log "$tag start T_SIM=$t T_WALL=$tw $*"
  env REMOTE_SLOT=final ROS_DOMAIN_ID=47 GZ_PARTITION=rs_final MEM_MIN=5500 PROFILE=lean T_SIM=$t T_WALL=$tw "$@" \
    ./rs_run.sh $tag reconf > runs/$tag.out 2>&1
  python3 rs_analyze.py runs/$tag > runs/$tag.analyze.txt 2>&1; python3 p_eval.py runs/$tag > runs/$tag.peval.txt 2>&1
  log "$tag $(tail -n 1 runs/$tag.analyze.txt)"; }
r F2b_cam_freeze_fix 200 700 "SPAWN_EXTRA=timing:=realistic" "INJECT=50:sigstop=timing_relay;80:sigcont=timing_relay"
r G3b_bms_cut03_fix 240 750 LEGS=4 "SPAWN_EXTRA=motor_config:=$RS/cfg/motor_soc03_final.yaml"
r R13_lap_fix 200 650 LEGS=2
log "queue end"
