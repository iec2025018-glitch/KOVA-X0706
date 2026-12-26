#!/bin/bash
# run_regress.sh [offline|quick|full] [--accept [--new-only] [--note "text"]]
#   masqiller regression suite: runs the tier (cumulative: quick = offline + quick sims, full = quick + full sims),
#   judges every check against regress/baselines.yaml, writes regress/reports/<timestamp>.md + .json, prints one
#   line per check (FAIL in red) and exits 1 if anything failed.
#   --accept            after the run, rewrite baselines.yaml from it (pinned / limit checks are never rewritten)
#   --accept alone      (no tier) accept the latest report without running anything
#   --new-only          with --accept: only add baselines for checks that have none
#   --note "text"       dated note stored with the accepted baselines
# Sims: one at a time through the shared gate (sim_gate.sh 7500), ROS_DOMAIN_ID=100, GZ_PARTITION=regress_<stage>_<ts>,
#   each via ../harness_yos.sh. Leftovers are killed by PID only, after checking /proc/<pid>/environ for both.
# Env: REGRESS_UNCAPPED=1  run the sim worlds with real_time_factor 0 (as fast as possible); default: the world's cap
#      REGRESS_ONLY="vc yos"  restrict the sim stages (debugging)
R=$HOME/swerve_metrics/masqiller_tests/regress; T=$HOME/swerve_metrics/masqiller_tests
# 26 Dec: baselines were recorded with noise-free sensors and gz-truth IMU attitude; keep the suite on those
export MASQ_SENSOR_NOISE=${MASQ_SENSOR_NOISE:-off} MASQILLER_IMU_ORIENTATION=${MASQILLER_IMU_ORIENTATION:-truth}
TIER=""; ACCEPT=0; NEWONLY=""; NOTE=""
while [ $# -gt 0 ]; do
  case $1 in
    offline|quick|full) TIER=$1 ;;
    --accept) ACCEPT=1 ;;
    --new-only) NEWONLY=--new-only ;;
    --note) NOTE=$2; shift ;;
    -h|--help) sed -n 2,16p "$0"; exit 0 ;;
    *) echo "unknown argument $1"; sed -n 2,16p "$0"; exit 2 ;;
  esac; shift
done
source /opt/ros/lyrical/setup.bash; source $HOME/ros2_ws/install/setup.bash
if [ -z "$TIER" ]; then
  [ $ACCEPT = 1 ] || TIER=quick
  if [ $ACCEPT = 1 ]; then python3 $R/compare.py --accept $NEWONLY ${NOTE:+--note "$NOTE"}; exit $?; fi
fi
TS=$(date +%Y%m%d_%H%M%S); RUN=$R/work/$TS; mkdir -p $RUN $R/reports
export REGRESS_RUN_DIR=$RUN REGRESS_COLOR=1
echo "masqiller regression, tier $TIER, run $TS (logs $RUN)"
STAGES=$RUN/stages.tsv; : > $STAGES
CUR_PART=""

cleanup_part() {   # kill leftovers of one partition: PID-by-PID, both ROS_DOMAIN_ID=100 and GZ_PARTITION=$1 required
  local part=$1 L="" d p
  [ -z "$part" ] && return
  for d in /proc/[0-9]*; do p=${d#/proc/}; [ "$p" = "$$" ] && continue
    grep -qz "^ROS_DOMAIN_ID=100\$" $d/environ 2>/dev/null && grep -qz "^GZ_PARTITION=$part\$" $d/environ 2>/dev/null && L="$L $p"
  done
  [ -z "$L" ] && return
  echo "cleanup $part:$L"
  for p in $L; do kill -INT $p 2>/dev/null; done; sleep 5
  for p in $L; do [ -d /proc/$p ] && grep -qz "^GZ_PARTITION=$part\$" /proc/$p/environ 2>/dev/null && kill -9 $p 2>/dev/null; done
}
trap 'echo "interrupted"; cleanup_part "$CUR_PART"; exit 130' INT TERM

stage_done() { printf '%s\t%s\t%s\t%s\n' "$1" "$2" "$3" "$4" >> $STAGES; }

world_copy() {   # <sdf>: path to use (a copy with real_time_factor 0 if REGRESS_UNCAPPED=1)
  if [ "${REGRESS_UNCAPPED:-0}" = 1 ]; then
    local out=$RUN/uncapped_$(basename $1)
    sed 's|<real_time_factor>[^<]*</real_time_factor>|<real_time_factor>0</real_time_factor>|' $1 > $out; echo $out
  else echo $1; fi
}

# run_sim <stage> <world.sdf> <world_name> <x> <y> <z> <yaw> <script> [VAR=value ...]
run_sim() {
  local name=$1 sdf=$2 wn=$3 x=$4 y=$5 z=$6 yaw=$7 py=$8; shift 8
  case " ${REGRESS_ONLY:-$name} " in *" $name "*) ;; *) return ;; esac
  local part=regress_${name}_$TS t0=$SECONDS rc note=""
  echo "$(date +%T) stage $name: waiting for the sim gate"
  if ! $T/sim_gate.sh 7500 2>> $RUN/$name.log; then stage_done $name 0 1 "sim gate failed"; return; fi
  echo "$(date +%T) stage $name: start ($wn)"
  CUR_PART=$part
  env DOM=100 PART=$part TAG=$part "$@" $T/harness_yos.sh "$(world_copy $sdf)" $wn $x $y $z $yaw $R/$py >> $RUN/$name.log 2>&1
  rc=$?
  cleanup_part $part; CUR_PART=""
  grep -q "WORLD DIED" $RUN/$name.log && note="world died"
  [ -n "$note" ] && echo "REGRESS {\"id\": \"$name.stage_error\", \"value\": \"$note\"}" >> $RUN/$name.log
  echo "$(date +%T) stage $name: rc $rc, $((SECONDS - t0)) s $(grep -o 'world up after [0-9]*s' $RUN/$name.log | head -1)"
  stage_done $name $((SECONDS - t0)) $rc "$(grep -o 'world up after [0-9]*s\|controllers active: [0-9/]*' $RUN/$name.log | tr '\n' ' ')$note"
}

SH=$HOME/ros2_ws/install/swerve_sim_env/share/swerve_sim_env
# ---------------------------------------------------------------------------------------------- offline
t0=$SECONDS
python3 $R/offline.py > $RUN/offline.log 2>&1; rc=$?
stage_done offline $((SECONDS - t0)) $rc ""
echo "$(date +%T) offline: rc $rc, $((SECONDS - t0)) s"

if [ $TIER != offline ]; then
  # ------------------------------------------------------------------------------------------ quick
  SL=5,10; [ $TIER = full ] && SL=5,10,15,20
  run_sim vc $SH/worlds/validation/validation_courses.sdf validation_courses 0.0 0.0 0.12 0 sim_vc.py \
    SENSORS=true SLOPES=$SL LAUNCH_EXTRA="motor_model:=true odom_tf:=false"
  # yosemite_core with its TerrainZones soil physics pointed at masqiller (same patch as sim.launch.py terrain_robot:=masqiller)
  sed -e 's|<model_name>swerve_rig</model_name>|<model_name>masqiller</model_name>|' \
      -e 's|<wheel_radius>0\.075</wheel_radius>|<wheel_radius>0.040</wheel_radius>|' \
      -e 's|<wheel_width>0\.05</wheel_width>|<wheel_width>0.030</wheel_width>|' \
      $SH/worlds/yosemite_real/yosemite_core.sdf > $RUN/yosemite_core_masq.sdf
  run_sim yos $RUN/yosemite_core_masq.sdf yosemite_core 9.5 -6.5 4.40 0.0 sim_load.py \
    SENSORS=false REGRESS_PREFIX=yos SITE=meadow
fi
if [ $TIER = full ]; then
  # ------------------------------------------------------------------------------------------ full
  run_sim tip $T/a7/world_nw.sdf a7tilt 0 0 0.01 0 sim_tip.py SENSORS=false LAUNCH_EXTRA="cascade:=true rigid_suspension:=false"
  run_sim slip $SH/worlds/validation/validation_courses.sdf validation_courses 0 0 0.12 0 sim_slip.py \
    SENSORS=true LAUNCH_EXTRA="odom_tf:=false drop_sensors:=d435i,lidar_l2 motor_model:=true motor_variant:=jgb37_520_12v_330rpm"
  run_sim rubicon $SH/worlds/roboterrain/rt_rubicon.sdf challenge -6.5 -2.5 4.1 1.5708 sim_load.py \
    SENSORS=false REGRESS_PREFIX=rubicon
fi

python3 - $STAGES $RUN/stages.json <<'PY'
import json, sys
st = {}
for l in open(sys.argv[1]):
    k, w, rc, note = (l.rstrip('\n').split('\t') + ['', '', '', ''])[:4]
    st[k] = dict(wall_s=int(w or 0), rc=int(rc or 0), note=note)
json.dump(st, open(sys.argv[2], 'w'), indent=1)
PY
python3 $R/compare.py $RUN $TIER; rc=$?
if [ $ACCEPT = 1 ]; then python3 $R/compare.py --accept $NEWONLY ${NOTE:+--note "$NOTE"} $R/reports/$TS.json; fi
exit $rc
