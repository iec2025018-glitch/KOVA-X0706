#!/bin/bash
# queue3.sh: queue2.sh again after the 07:08 reboot, current defaults (rear LiDAR post, side drop guard on), git hash per run.
T=$HOME/swerve_metrics/masqiller_tests; H=$T/retest91; export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
say() { echo "$(date +%T) $*" >> $H/done.txt; }
stop() { [ -e $H/STOP ]; }
h() { git -C $HOME/KOVA-X0706 rev-parse --short HEAD; }
plan() { tag=$1; kind=$2; shift 2; stop && return; say "start $tag (git $(h), load $(cut -d" " -f1 /proc/loadavg))"; cd $T/planning_arena; env "$@" $H/run91.sh $tag $kind
  say "$tag $(grep -h '^GOAL' $H/planning/$tag.txt | grep -oE '"(result|reason|status)": "[^"]*"|"(end_err|sim_s|path_m)": [0-9.]+' | tr '\n' ' ')"; }
export POST=rear
plan maze maze NARROW=1 GOALS="-2.5,4.5;-7.5,7.5;-8.5,2.0;-1.0,0.0"
plan gap40_close arena NARROW=1 GAPHALF=0.2 SPAWN="14.2 0 0.25 0" GOALS="18.0,0.0" MASQ_GAP_DEPTH=true
plan gap40_far arena NARROW=1 GAPHALF=0.2 SPAWN="12.5 0 0.25 0" GOALS="18.0,0.0" MASQ_GAP_DEPTH=true
stop || { say "start yos1"; $H/queue.sh yos1; }
rl() { tag=$1; npz=$2; sec=$3; base=$4; stop && return; say "start $tag (git $(h), load $(cut -d" " -f1 /proc/loadavg))"; cd $T/rlbridge
  env DOM=91 BASELINE=$base timeout 3600 ./rl_yosemite_trial.sh $npz $sec rt91_$tag > $H/$tag.log 2>&1
  say "$tag $(grep -hE '^(PASS|rl_skill:|mission_failed)' runs/rt91_$tag/result.txt | tr '\n' ' ')"; }
S3=$HOME/swerve_metrics/rl_plate/masq_partner_kit/rl_runs/mt_plate_s3/best_policy.npz; MT=$HOME/swerve_metrics/rl_runs/mt/best_policy.npz
rl steps_scripted none steps 1
rl steps_rl_s3 $S3 steps 0
rl steps_rl_mt $MT steps 0
rl rocks_rl_s3 $S3 rocks 0
EXTRA="motor_model:=true drop_sensors:=camera_rear,tof,d435i lidar_post:=rear"
for job in ditch:gpu:D80 ditch:gpu:D150 ditch:mt:D150 stuck:gpu:-; do
  stop && break; IFS=: read -r k p L <<< "$job"; if [ $k = ditch ]; then W=ditch_cross; else W=stuck_wheel; fi
  if [ $p = gpu ]; then NPZ=$HOME/rl_runs/gpu/best_policy.npz; else NPZ=$MT; fi
  tag=${k}_${p}; [ $L != - ] && tag=${tag}_$L; say "start $tag (git $(h), load $(cut -d" " -f1 /proc/loadavg))"; cd $H/ditch
  $T/sim_gate.sh 3000 2 2>>$H/gate.log || continue
  env MASQ_DRIVER_MODULE_PASSTHROUGH=/rl_skill/module_cmd MAP=1 LANES=$L DOM=91 PART=rt91_$tag WORLD=$W TAG=rt91_$tag NPZ=$NPZ LAUNCH_EXTRA="$EXTRA" SENSORS=true \
    timeout 2400 $T/harness_yos.sh $T/rlscan_rerun/worlds/$W.sdf $W -0.05 0 0.17 0 $T/rlscan_rerun/rl_${k}_map.py > $tag.log 2>&1
  say "$tag $(grep -h '^SCAN' $tag.log) $(grep -h '^REPORT' $tag.log | cut -c1-600)"
done
say QUEUE3_DONE
