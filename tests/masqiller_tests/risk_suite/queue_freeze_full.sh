#!/bin/bash
# queue_freeze_full.sh: F2c full sensor freeze (change_reasons/37). After fix6h/freeze_grass is installed (live
# spawn_masqiller.launch.py md5 == STAGED.md5 and risk_suite/freeze_eval.py present), run on the reconf lap:
#   camera (timing_relay, timing:=realistic) AND Unitree L2 (own bridge, split_l2_bridge:=true, node bridge_l2)
#   SIGSTOP at t 50 s, SIGCONT at t 80 s.  /clock is on neither (rs_run.sh clock_throttle), so ROS time runs on.
# Optional RUN_IMU=1: F2d also freezes imu_cov_fill.py (the IMU is not separately bridged; under timing:=realistic it
# reaches /imu/data via bridge -> imu_cov_fill.py -> teensy_emulator.py, so stopping imu_cov_fill freezes only the IMU).
# Pass: freeze_eval.py prints FREEZE PASS (stale stop <= 1.5 s after t 50, still to t 80, drives on after t 80).
# Sequential, one sim, via rs_run.sh -> sim_gate (MEM_MIN). Env: DOM (50-55, default 54), END_AT (date -d, default +3 hours).
RS=$HOME/swerve_metrics/masqiller_tests/risk_suite; cd $RS
FG=$HOME/swerve_metrics/masqiller_tests/results/fix6h/freeze_grass
END=$(date -d "${END_AT:-+3 hours}" +%s); ST=runs/freeze_full_done.txt; DOM=${DOM:-54}
log() { echo "$(date +%T) $*" >> $ST; }
installed() { ( cd $HOME/ros2_ws/src && md5sum -c --quiet $FG/STAGED.md5 > /dev/null 2>&1 ) && [ -f $RS/freeze_eval.py ]; }
log "waiting for the install"
until installed; do [ $(date +%s) -ge $((END - 900)) ] && { log "freeze_grass never installed: nothing run"; exit 1; }; sleep 15; done
log "install detected"
r() { local tag=$1 t=$2 need=$3; shift 3
  while [ $(free -m | awk '/^Mem:/{print $7}') -lt ${AVAIL_MIN:-8000} ]; do
    [ $(( END - $(date +%s) )) -lt $need ] && { log "$tag SKIPPED (available < ${AVAIL_MIN:-8000} MB until too late)"; return 1; }; sleep 15; done
  local left=$((END - $(date +%s))); [ $left -lt $need ] && { log "$tag SKIPPED (left ${left}s < ${need}s)"; return 1; }
  local tw=$((left - 300)); [ $tw -gt 1500 ] && tw=1500
  log "$tag start DOM=$DOM T_SIM=$t T_WALL=$tw $*"
  env DOM=$DOM MEM_MIN=5500 PROFILE=lean T_SIM=$t T_WALL=$tw "$@" ./rs_run.sh $tag reconf > runs/$tag.out 2>&1
  python3 rs_analyze.py runs/$tag > runs/$tag.analyze.txt 2>&1
  python3 freeze_eval.py runs/$tag 50 80 > runs/$tag.freeze.txt 2>&1
  # the L2 bridge must have been a separate process, and the freeze must have hit exactly it
  grep -q 'split_l2_bridge: /lidar/points via node bridge_l2' runs/$tag/spawn.log || echo "WARN: no split_l2_bridge note in spawn.log" >> runs/$tag.freeze.txt
  log "$tag $(tail -n 1 runs/$tag.analyze.txt) | $(tail -n 1 runs/$tag.freeze.txt)"; }
FZ="50:sigstop=timing_relay;50:sigstop=__node:=bridge_l2;80:sigcont=timing_relay;80:sigcont=__node:=bridge_l2"
r F2c_full_freeze 200 700 "SPAWN_EXTRA=timing:=realistic split_l2_bridge:=true" "INJECT=$FZ"
if [ "${RUN_IMU:-0}" = 1 ]; then
  r F2d_full_freeze_imu 200 700 "SPAWN_EXTRA=timing:=realistic split_l2_bridge:=true" \
    "INJECT=$FZ;50:sigstop=imu_cov_fill;80:sigcont=imu_cov_fill"
fi
log "queue end"
