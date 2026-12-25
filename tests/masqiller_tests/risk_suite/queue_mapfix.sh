#!/bin/bash
# queue_mapfix.sh (25 Dec 18:35): sim checks of fix6h/mapfix (changes 35, 36) + handover (34) on the reconf course.
# F3 noise x2 (before: path_blocked at x 2.72 for 173 s) and F2b camera freeze t 50-80 (expect camera_blind cap 0.08,
# no map_stale stall). Same settings as queue_final.sh, own DOM 48 / partition rs_mapfix. One sim at a time here.
RS=$HOME/swerve_metrics/masqiller_tests/risk_suite; cd $RS
ST=runs/mapfix_done.txt
log() { echo "$(date +%T) $*" >> $ST; }
r() { local tag=$1 t=$2; shift 2
  log "$tag start T_SIM=$t $*"
  env REMOTE_SLOT=mapfix ROS_DOMAIN_ID=48 GZ_PARTITION=rs_mapfix MEM_MIN=3000 PROFILE=lean T_SIM=$t T_WALL=1500 "$@" \
    ./rs_run.sh $tag reconf > runs/$tag.out 2>&1
  python3 rs_analyze.py runs/$tag > runs/$tag.analyze.txt 2>&1
  python3 p_eval.py runs/$tag > runs/$tag.peval.txt 2>&1
  log "$tag $(tail -n 1 runs/$tag.analyze.txt)"; }
r F3_noise_x2_mapfix 200 "SPAWN_EXTRA=sensor_noise:=x2 depth_noise:=false sensor_delay:=false"
r F2b_cam_freeze_mapfix 200 "SPAWN_EXTRA=timing:=realistic" "INJECT=50:sigstop=timing_relay;80:sigcont=timing_relay"
log "queue end"
