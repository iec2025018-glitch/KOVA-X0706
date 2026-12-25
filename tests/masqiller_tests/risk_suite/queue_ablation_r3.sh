#!/bin/bash
# queue_ablation_r2.sh (25 Dec 19:20, repeat 3 of queue_ablation.sh, DOM 50): reconfiguration ablation on the reconf course, all fixes live (34-36):
# anticipatory (the default) vs reactive (short reach) vs fixed (home width/height, no terrain-driven reconfiguration).
# Same harness settings as queue_mapfix.sh (DOM 48). Starts after queue_mapfix.sh has logged "queue end".
RS=$HOME/swerve_metrics/masqiller_tests/risk_suite; cd $RS
until grep -q "queue end" runs/mapfix_done.txt 2>/dev/null; do sleep 20; done
ST=runs/ablation_r3_done.txt
log() { echo "$(date +%T) $*" >> $ST; }
r() { local tag=$1 mode=$2
  log "$tag start mode=$mode"
  env REMOTE_SLOT=ablation ROS_DOMAIN_ID=50 GZ_PARTITION=rs_abl3 MEM_MIN=3000 PROFILE=lean T_SIM=200 T_WALL=1500 \
    STACK_LAUNCH=$RS/stack_mode.launch.py RECONF_MODE=$mode ./rs_run.sh $tag reconf > runs/$tag.out 2>&1
  python3 rs_analyze.py runs/$tag > runs/$tag.analyze.txt 2>&1
  python3 p_eval.py runs/$tag > runs/$tag.peval.txt 2>&1
  log "$tag $(tail -n 1 runs/$tag.analyze.txt)"; }
r ABL_anticipatory_r3 anticipatory
r ABL_reactive_r3 reactive
r ABL_fixed_r3 fixed
log "queue end"
