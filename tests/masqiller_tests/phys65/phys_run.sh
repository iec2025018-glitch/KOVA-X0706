#!/bin/bash
# rs_run.sh <tag> <reconf|yosemite_reconf> : one risk-suite run = headless mirror of planning/demo/start_demo.sh
# (reconf branches: same world, pose, spawn args, stack launch, lap driver, panel + explain windows Qt-offscreen;
# no gz GUI / RViz), plus rs_mon.py (observer + scheduled fault injection) and rs_analyze.py.
# Isolation: ROS_DOMAIN_ID=$DOM (50-55), GZ_PARTITION=test${DOM}_<tag>; cleanup kills only processes with BOTH in
# their environment. The lap driver demo_reconf.py writes logs/ next to itself, so a fresh copy runs from the run dir
# (the user's demo trace is never touched).
# Env: DOM=50..55  PROFILE=lean (start_demo.sh opt-in: clock_throttle 200 Hz + fastpy)  FROZEN=<dir> (snapshot stack)
#      SPAWN_EXTRA="arg:=v ..."  MOTOR=<variant>  T_SIM=300  T_WALL=3600  LEGS=0  INJECT="t:action;..." (rs_mon.py)
#      WINDOWS=1|0  MAXSIMS=4 (sim_gate)  SDF=<world copy>
#      REC=1  headless video (25 Dec, rec/sim_rec.py): follow + lane cameras added to a COPY of the world in runs/<tag>,
#             gz-transport -> runs/<tag>/video.mp4 (sim-time paced 10 fps, overlay). Default off = unchanged behaviour.
RS=$HOME/swerve_metrics/masqiller_tests/risk_suite; D=$HOME/swerve_metrics/masqiller_tests/planning/demo
TAG=$1; WORLD=${2:-reconf}; DOM=${DOM:-50}; PART=test${DOM}_$TAG; L=/home/asus_kash/swerve_metrics/masqiller_tests/phys65/runs/$TAG
[ -e $L ] && { echo "tag exists"; exit 9; }
if [ -n "${REMOTE_SLOT:-}" ]; then DOM=$ROS_DOMAIN_ID; PART=${GZ_PARTITION}_$TAG   # laptop 2 (run_remote.sh): its slot's domain
else case $DOM in 5[0-5]) ;; *) echo "DOM must be 50-55"; exit 2;; esac; fi
mkdir -p $L/drv/logs
export ROS_DOMAIN_ID=$DOM GZ_PARTITION=$PART GZ_IP=127.0.0.1 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST DEMO_WORLD=$WORLD
[ $WORLD = yosemite_meadow ] && export DEMO_WORLD=yosemite_reconf   # meadow lane: same world + lap driver, other lane
anc=" "; p=$$; while [ "$p" -gt 1 ] 2>/dev/null; do anc="$anc$p "; p=$(ps -o ppid= -p $p | tr -d ' '); done
ours() { for p in $(ps -u $USER -o pid=); do case "$anc" in *" $p "*) continue;; esac
  e=$( (tr '\0' '\n' < /proc/$p/environ) 2>/dev/null) || continue
  grep -qx ROS_DOMAIN_ID=$DOM <<< "$e" && grep -qx GZ_PARTITION=$PART <<< "$e" && echo $p; done; }
cleanup() { local K; K=$(ours); [ -n "$K" ] && kill -CONT $K 2>/dev/null; [ -n "$K" ] && kill -INT $K 2>/dev/null
  for i in $(seq 15); do sleep 1; [ -z "$(ours)" ] && break; done; K=$(ours); [ -n "$K" ] && kill -9 $K 2>/dev/null; }
trap 'cleanup; exit 130' INT TERM
cleanup
say() { echo "$(date +%T) [$TAG] $*" | tee -a $L/run.txt; }
[[ $WORLD = yosemite* ]] && export SIM_GATE_HEAVY=1
$HOME/swerve_metrics/masqiller_tests/sim_gate.sh ${MEM_MIN:-5000} ${MAXSIMS:-4} 2> $L/gate.txt || exit 1; tail -1 $L/gate.txt >> $L/run.txt
source /opt/ros/lyrical/setup.bash; source ~/ros2_ws/install/setup.bash
[ -n "${OVERLAY:-}" ] && export AMENT_PREFIX_PATH=$OVERLAY:$AMENT_PREFIX_PATH
LEAN=0; [ "${PROFILE:-}" = lean ] && LEAN=1
[ $LEAN = 1 ] && source $(ros2 pkg prefix masqiller_sim_perf)/share/masqiller_sim_perf/fastpy/fast_env.sh
SH=$HOME/ros2_ws/install/swerve_sim_env/share/swerve_sim_env
# spawn args: read from the CURRENT start_demo.sh branch at run time (follows its fixes; meadow uses yosemite_reconf's)
SDW=$([[ $WORLD = yosemite* ]] && echo yosemite_reconf || echo reconf)
XA_DEMO=$(awk -v k="  $SDW)" 'index($0,k)==1{f=1;next} f&&/XA="/{match($0,/XA="[^"]*"/); print substr($0,RSTART+4,RLENGTH-5); exit}' $D/start_demo.sh)
[ -n "$XA_DEMO" ] || { echo "could not read XA for $SDW from start_demo.sh" >> $L/run.txt; exit 3; }
XA=${XA_OVERRIDE:-$XA_DEMO}
case $WORLD in
  reconf) SDF=${SDF:-$D/reconf_demo.sdf}; POSE="x:=0.0 y:=0.0 z:=0.37 yaw:=0.0"; ENDS=0,24.5;;
  yosemite_reconf)   # make_yosemite_reconf.py rewrites yosemite_reconf.sdf next to itself: run a copy in the run dir
    mkdir -p $L/yw; cp -p $D/make_yosemite_reconf.py $L/yw/; ln -sf $D/yosemite_demo.sdf $L/yw/yosemite_demo.sdf
    YZ=$(python3 $L/yw/make_yosemite_reconf.py | awk '{print $3}'); SDF=${SDF:-$L/yw/yosemite_reconf.sdf}
    cmp -s $L/yw/yosemite_reconf.sdf $D/yosemite_reconf.sdf || echo "NOTE: generated yosemite_reconf.sdf differs from planning/demo copy" >> $L/run.txt
    POSE="x:=35.0 y:=-29.0 z:=$YZ yaw:=4.2324"; ENDS=0,24.6;;
  yosemite_meadow)   # 15 m straight lane over dry meadow grass (veg_density 6-70 within +-0.6 m, grade < 1.5 deg), found by
    # meadow_lane search (risk_suite): start (28, -28) heading 60 deg, DEM z 4.474; no demo obstacles on it
    mkdir -p $L/yw; cp -p $D/make_yosemite_reconf.py $L/yw/; ln -sf $D/yosemite_demo.sdf $L/yw/yosemite_demo.sdf
    python3 $L/yw/make_yosemite_reconf.py > /dev/null; SDF=${SDF:-$L/yw/yosemite_reconf.sdf}
    POSE="x:=28.0 y:=-28.0 z:=4.67 yaw:=1.0472"; ENDS=0,15.0; MEADOW=1;;
  *) echo "world?"; exit 2;;
esac
WN=$(grep -o '<world name="[^"]*' $SDF | head -1 | cut -d'"' -f2)
RECD=$HOME/swerve_metrics/masqiller_tests/rec
if [ "${REC:-0}" = 1 ]; then   # REC=1: cameras only (no visual/collision) in a copy of the world next to the run
  mkdir -p $L/rec; RSDF=$(dirname $SDF)/$(basename $SDF .sdf)_rec_$TAG.sdf; [[ $SDF = $L/* ]] || RSDF=$L/rec/world_rec.sdf
  case $WORLD in reconf) RL="--lane 0,0,0 --z0 0 --seg 0,24.5";; yosemite_meadow) RL="--dem --lane 28,-28,60 --seg 0,15";;
    *) RL="--dem --lane 35,-29,242.5 --seg 0,24.6";; esac
  python3 $RECD/rec_world.py $SDF --out $RSDF $RL --start 0,0 --main ${REC_SIZE:-960x540} > $L/rec/cams.json \
    && SDF=$RSDF || { echo "REC: camera injection failed" >> $L/run.txt; exit 3; }
fi
export GZ_SIM_RESOURCE_PATH=$SH/models/yosemite_real:$SH/models/roboterrain:$HOME/ros2_ws/install/masqiller_description/share
export GZ_SIM_SYSTEM_PLUGIN_PATH=$HOME/ros2_ws/install/swerve_sim_env/lib:${GZ_SIM_SYSTEM_PLUGIN_PATH:-}
export __NV_PRIME_RENDER_OFFLOAD=1 __GLX_VENDOR_LIBRARY_NAME=nvidia
export FASTDDS_DEFAULT_PROFILES_FILE=$SH/config/dds/fastdds_large_data.xml
[ -f "$FASTDDS_DEFAULT_PROFILES_FILE" ] || unset FASTDDS_DEFAULT_PROFILES_FILE
bg() { n=$1; shift; setsid "$@" > $L/$n.log 2>&1 < /dev/null & }
MV=${MOTOR:-gm37_555pm_12v_250rpm_enc}; export MOTOR=$MV
cp -p $D/demo_reconf.py $D/demo_panel.py $D/explain_window.py $L/drv/ 2>/dev/null
if [ "${MEADOW:-0}" = 1 ]; then   # lap driver copy: the yosemite_reconf lane tuple -> the meadow lane (zone texts stay the road's)
  sed -i "s|(35.0, -29.0, math.radians(242.5)), (24.6, 0.0)|(28.0, -28.0, math.radians(60.0)), (15.0, 0.0)|" $L/drv/demo_reconf.py
  grep -q 'math.radians(60.0)), (15.0, 0.0)' $L/drv/demo_reconf.py || { echo "meadow lane patch failed" >> $L/run.txt; exit 3; }
fi
{ echo "date $(date '+%F %T') world $WORLD sdf $SDF motor $MV profile ${PROFILE:-default} frozen ${FROZEN:-live}"
  echo "spawn_args $XA"; [ "${DEMO_TURN:-0}" = 1 ] && echo "env DEMO_TURN=1"; [ -n "${STACK_LAUNCH:-}" ] && echo "stack_launch $STACK_LAUNCH mapper_params ${MAPPER_PARAMS:-}"; echo "spawn_extra ${SPAWN_EXTRA:-} inject ${INJECT:-} load $(cut -d' ' -f1-3 /proc/loadavg) mem_avail_mb $(free -m | awk '/^Mem:/{print $7}')"
  cd $HOME/ros2_ws/src && md5sum masqiller_navigation/scripts/elevation_mapper.py masqiller_navigation/scripts/vegetation_layer.py \
    masqiller_reconfig/scripts/{mission_bt,reconfig_core,reconfig_policy,lift_arbiter,stuck_escape,bt_lite}.py \
    masqiller_recovery/scripts/terrain_proprioception.py masqiller_description/scripts/corner_leveler.py \
    swerve_sim_env/config/masqiller_models/motor_model.yaml swerve_sim_env/launch/spawn_masqiller.launch.py \
    masqiller_description/urdf/masqiller.urdf.xacro $D/reconf_demo.yaml $D/demo_reconf.py 2>&1; } > $L/provenance.txt
MOTOR=$MV CLOCK_RATE=$([ $LEAN = 1 ] && echo 200) $HOME/swerve_metrics/masqiller_tests/version_stamp.sh > $L/version.json
say "world $WN, motor $MV, profile ${PROFILE:-default}, frozen ${FROZEN:-live}, extra '${SPAWN_EXTRA:-}', inject '${INJECT:-}'"
T0=$SECONDS
GZ_MEM=${GZ_MEM:-$([[ $WORLD = yosemite* ]] && echo 6500M || echo 4500M)}
__EGL_VENDOR_LIBRARY_FILENAMES=/usr/share/glvnd/egl_vendor.d/10_nvidia.json bg world systemd-run --user --scope --quiet -p MemoryMax=$GZ_MEM gz sim -r -s --headless-rendering $SDF
if [ $LEAN = 1 ]; then bg clock ros2 run masqiller_sim_perf clock_throttle --ros-args -p rate:=200.0
else bg clock ros2 run ros_gz_bridge parameter_bridge /clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock; fi
UP=0; for i in $(seq 200); do timeout 10 gz service -l 2>/dev/null | grep -q "^/world/$WN/create$" && { UP=1; break; }; sleep 3; done
say "world up=$UP after $((SECONDS-T0)) s"
bg spawn ros2 launch swerve_sim_env spawn_masqiller.launch.py world_name:=$WN $POSE \
  sensors:=true cascade:=stages odom_tf:=false stability_guard:=true motor_model:=true motor_variant:=$MV $XA ${SPAWN_EXTRA:-}
for i in $(seq 150); do [ $(grep -c "Configured and activated" $L/spawn.log) -ge 6 ] && break; sleep 2; done
NC=$(grep -c 'Configured and activated' $L/spawn.log); say "robot up: $NC/6 controllers after $((SECONDS-T0)) s"
if [ "${REC:-0}" = 1 ]; then   # inherits our domain + partition: cleanup() stops it too if the run is interrupted
  echo "$WORLD | inject ${INJECT:-none}" > $L/rec/status.txt
  setsid /usr/bin/python3 $RECD/sim_rec.py --world $WN --out $L/video.mp4 --tag "$TAG" --trace $L/drv/logs/reconf_trace.csv \
    --status $L/rec/status.txt > $L/rec/rec.log 2>&1 < /dev/null &
  RECPID=$!
fi
if [ -n "${FROZEN:-}" ]; then FROZEN=$FROZEN bg stack ros2 launch $RS/stack.launch.py
else bg stack ros2 launch ${STACK_LAUNCH:-$D/reconf_demo.launch.py}; fi   # STACK_LAUNCH: harness copy (e.g. stack_mapperparam.launch.py + MAPPER_PARAMS)
bg laps python3 $L/drv/demo_reconf.py --ros-args -p use_sim_time:=true
if [ "${WINDOWS:-1}" = 1 ]; then
  QT_QPA_PLATFORM=offscreen bg panel python3 $L/drv/demo_panel.py --ros-args -p use_sim_time:=true
  REC_FPS=10 EXPLAIN_KIND=feature QT_QPA_PLATFORM=offscreen bg explain python3 $L/drv/explain_window.py --ros-args -p use_sim_time:=true
fi
say "stack started after $((SECONDS-T0)) s"
OUT=$L T_SIM=${T_SIM:-300} T_WALL=${T_WALL:-3600} LEGS=${LEGS:-0} ENDS=$ENDS INJECT="${INJECT:-}" \
  python3 $RS/rs_mon.py --ros-args -p use_sim_time:=true > $L/mon.log 2>&1
say "monitor: $(tail -1 $L/mon.log) after $((SECONDS-T0)) s"
if [ "${REC:-0}" = 1 ]; then
  echo "monitor: $(tail -1 $L/mon.log | cut -c1-80)" >> $L/rec/status.txt
  kill -INT $RECPID 2>/dev/null; for i in $(seq 180); do kill -0 $RECPID 2>/dev/null || break; sleep 1; done
  say "video: $(grep 'sim_rec:' $L/rec/rec.log | tail -1 | cut -c1-300)"
fi
cp -p $L/drv/logs/reconf_trace.csv $L/ 2>/dev/null
ps -o pid=,stat=,comm= $(ours) 2>/dev/null > $L/procs_at_end.txt
cleanup
sleep 3; LO=$(ours); say "leftover processes after cleanup: $(echo $LO | wc -w) ${LO:+($(ps -o pid=,stat=,comm= $LO | tr '\n' ' '))}"
grep -lE 'Segmentation fault|exit code -11|exit code -6|core dumped' $L/*.log 2>/dev/null | xargs -r -n1 basename > $L/segv_logs.txt
python3 $RS/rs_analyze.py $L > $L/analysis.txt 2>&1; tail -25 $L/analysis.txt | tee -a $L/run.txt
say "done"
