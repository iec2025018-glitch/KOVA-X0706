#!/bin/bash
# rl_yosemite_trial.sh <policy.npz> [rocks|steps] [tag]          (24 Dec 2026 RL bridge; written, NOT run yet)
# One command: Yosemite (yosemite_reconf world, the CURRENT planning/demo/start_demo.sh, L2 lidar kept) with the learned
# skills in the loop:
#   * the swerve driver's module passthrough on  (MASQ_DRIVER_MODULE_PASSTHROUGH=/rl_skill/module_cmd, 0.2 s watchdog)
#   * rl_skill_runner with <policy.npz> as stuck_escape / ditch_cross / steps_cross   (mt_modules, contract v1 87 or v2 160)
#   * mission_bt with rl_skills:=true: RLSkill FIRST in the extraction fallback, HeadingGuard escape if it fails
# Sections (lane u = metres along the yosemite_reconf lane; the demo lap driver sends the goals to u 24.6):
#   rocks  start u START_U (6.5), granite rocks u 8.6..10.0 in the belly band; pass = u >= 11.0, no mission_failed
#   steps  the opt-in kerb section (make_yosemite_reconf.py YR_STEPS=1 -> yosemite_reconf_steps.sdf; default world
#          unchanged): kerbs rising 40 / 60 / 80 mm at u 25.6 / 27.8 / 30.0, 1.0 m tops, after the bank. Start u 24.6,
#          lap goal u 32.6, every stuck class -> steps_cross; pass = u >= 31.8 (all three kerbs), no mission_failed
# Isolation = risk_suite/rs_startdemo.sh recipe, done as checked string replacements on a copy of start_demo.sh:
#   ROS_DOMAIN_ID $DOM (56) / GZ_PARTITION rlbridge_<tag>, logs + copies of demo_reconf / launch / yaml / world
#   generator in runs/<tag>, stop_demo.sh NOT called (the user's demo is untouched), sim_gate.sh decides when to start.
# Env: DOM=56  T_MAX=900 (wall s after the robot is up)  START_U=6.5|24.6  PASS_U=11.0|31.8  MEM_MIN=5000
#      CLASS_MAP=bt_default  steps: keep mission_bt's stuck-class -> skill map (axle_in_ditch -> ditch_cross,
#                  stuck_corner/no_progress -> stuck_escape, blocked_front -> steps_cross); default all_steps = every class
#                  -> steps_cross as before. The steps policy is trained only from rest before a kerb (change 39).
#      BASELINE=1  same drive with the scripted controller only (rl_skills false, no runner, no passthrough) = the
#                  number the policy has to beat
#      SHOW=1      Gazebo window + RViz + panels on the user's screen (default headless: GUI=0, no RViz/panels)
#      DRY=1       prepare runs/<tag> and check the transforms only, no sim
#      KEEP=1      leave the sim running at the end (inspection)
#      RL_SLOPE=1  also allow slope_climb (lite npz from ~/rl_runs/slope) on pitch / climb_limited (default off: only
#                  the given npz runs)
#      REC=1       headless video (25 Dec, rec/sim_rec.py): two camera sensors added to the run's world COPY (follow cam
#                  + section cam), gz-transport -> runs/<tag>/video.mp4 (sim-time paced, 10 fps, overlay, end card).
#                  Default off: without REC the script does exactly what it did before. REC_SIZE=960x540
# Output: runs/<tag>/result.txt (+ summary.json): pass, max u, time to pass, RL starts/ok/fail, mission_failed, logs.
source /opt/ros/lyrical/setup.bash; source ~/ros2_ws/install/setup.bash
set -u                                                   # after the ROS setup (it reads unset vars)
RB=$HOME/swerve_metrics/masqiller_tests/rlbridge; D=$HOME/swerve_metrics/masqiller_tests/planning/demo
[ $# -ge 1 ] || { sed -n 2,24p "$0"; exit 2; }
BASELINE=${BASELINE:-0}
NPZ=$(realpath -e "$1" 2>/dev/null) || { [ "$BASELINE" = 1 ] && NPZ=none || { echo "no such npz: $1"; exit 2; }; }
SEC=${2:-rocks}; TAG=${3:-${SEC}$([ "$BASELINE" = 1 ] && echo _base)_$(date +%m%d_%H%M)}
case $SEC in rocks|steps) ;; *) echo "section must be rocks or steps"; exit 2;; esac
DOM=${DOM:-56}; PART=rlbridge_$TAG; H=$RB/runs/$TAG
if [ $SEC = steps ]; then START_U=${START_U:-24.6}; PASS_U=${PASS_U:-31.8}; END_U=32.6; WF=yosemite_reconf_steps.sdf
else START_U=${START_U:-6.5}; PASS_U=${PASS_U:-11.0}; END_U=24.6; WF=yosemite_reconf.sdf; fi
T_MAX=${T_MAX:-900}

# ---- the policy must load and be an mt_modules actor (14 actions, 87/160 obs) before a sim is started
if [ "$BASELINE" != 1 ]; then
  python3 - "$NPZ" <<'PY' || exit 2
import sys
sys.path.insert(0, __import__('os').path.expanduser('~/ros2_ws/src/masqiller_reconfig/scripts'))
import rl_skill_core as C
p = C.Policy(sys.argv[1]); na = p.out_dim; od = (p.in_dim - na) // 2
ok = na == 14 and od in (87, 160)
print(f'policy {sys.argv[1]}: in {p.in_dim} out {na} -> obs {od}, contract v{C.mt_version(p)}, layout {p.layout!r}')
sys.exit(0 if ok else print('not an mt_modules policy (need 14 actions, obs 87 or 160)') or 1)
PY
fi

rm -rf $H; mkdir -p $H/drv/logs $H/logs $H/yw
cp -p $D/demo_reconf.py $D/demo_panel.py $D/explain_window.py $D/reconf_demo.launch.py $H/drv/
cp -p $D/make_yosemite_reconf.py $H/yw/; ln -sf $D/yosemite_demo.sdf $H/yw/yosemite_demo.sdf
# lap driver copy: lane end (and zone text) for the kerb section; checked replacement
python3 - $H/drv/demo_reconf.py $END_U $START_U <<'PY' || exit 2
import sys
p, e, s = sys.argv[1:]; t = open(p).read()
a = 'math.radians(242.5)), (24.6, 0.0), ('; b = "(12.6, 24.1, 'earth bank, tilts 15 deg')))"
assert t.count(a) == 1 and t.count(b) == 1, 'demo_reconf.py: the yosemite_reconf lane entry changed'
if float(e) != 24.6:
    t = t.replace(a, f'math.radians(242.5)), ({e}, {s}), (').replace(b, b[:-2] + ", (25.6, 31.0, 'kerbs 40 / 60 / 80 mm')))")
open(p, 'w').write(t)
PY
[ $SEC = steps ] && export YR_STEPS=1
# spawn pose on the lane at START_U (the generator writes $H/yw/$WF as a side effect)
POSE=$(cd $H/yw && python3 - $START_U <<'PY'
import runpy, sys, io, contextlib, math
with contextlib.redirect_stdout(io.StringIO()):
    g = runpy.run_path('make_yosemite_reconf.py')
u = float(sys.argv[1]); x, y = g['w'](u, 0.0)
print(f'x:={x:.3f} y:={y:.3f} z:={g["gz"](u, 0.0) + 0.2:.2f} yaw:=4.2324')
PY
) || { echo "pose failed"; exit 2; }
RECD=$HOME/swerve_metrics/masqiller_tests/rec
if [ "${REC:-0}" = 1 ]; then mkdir -p $H/rec   # REC=1: cameras only (no visual/collision) in the run's own world copy
  python3 $RECD/rec_world.py $H/yw/$WF --dem --lane 35,-29,242.5 --seg $START_U,$([ $SEC = steps ] && echo 32.6 || echo 11.5) \
    --start $START_U,0 --main ${REC_SIZE:-960x540} > $H/rec/cams.json || { echo "REC: camera injection failed"; exit 3; }
fi

# ---- mission_bt / runner parameters
python3 - $D/reconf_demo.yaml $H/drv/reconf_demo.yaml $H/drv/rl_runner.yaml "$NPZ" $SEC $BASELINE ${RL_SLOPE:-0} <<'PY' || exit 2
import os, sys, json, yaml
src, dst, run, npz, sec, base, slope = sys.argv[1:]
p = yaml.safe_load(open(src)); b = p['mission_bt']['ros__parameters']
if base != '1':
    b['rl_skills'] = True
    b['rl_terrain_slope'] = slope == '1'
    if slope != '1':
        b['rl_slope_deg'] = 90.0                    # pitch on the rocks must not pick the lite slope_climb skill
    if sec == 'steps' and os.environ.get('CLASS_MAP', 'all_steps') != 'bt_default':   # CLASS_MAP=bt_default (25 Dec 18:47, change 39): mission_bt's own map
        b['rl_skill_for_class'] = json.dumps({k: 'steps_cross' for k in
            ('corner_in_hole', 'stuck_corner', 'no_progress', 'axle_in_ditch', 'blocked_front', 'default')})
yaml.safe_dump(p, open(dst, 'w'), sort_keys=False)
sk = {k: {'npz': npz} for k in ('stuck_escape', 'ditch_cross', 'steps_cross')}
yaml.safe_dump({'rl_skill_runner': {'ros__parameters': {
    'use_sim_time': True, 'skills_json': json.dumps(sk),
    'filtered_odom_topic': '/odom_gt',             # the lane-frame pose the elevation map is built in (demo_reconf)
    'cmd_topic': '/cmd_vel'}}}, open(run, 'w'), sort_keys=False)
print('mission_bt rl_skills', b.get('rl_skills', False), '| section', sec)
PY

# ---- start_demo.sh copy: every replacement must apply, then no reference to the user's demo may remain
python3 - $D/start_demo.sh $H/start_demo_test.sh "$H" "$DOM" "$PART" "$POSE" $BASELINE ${SHOW:-0} $WF <<'PY' || { echo "transform failed" | tee $H/result.txt; exit 3; }
import sys
src, dst, H, DOM, PART, POSE, base, show, WF = sys.argv[1:]
t = open(src).read()
def rep(a, b, need=True):
    global t
    if need and a not in t:
        sys.exit(f'transform: {a!r} not found in start_demo.sh')
    t = t.replace(a, b)
rep('L=$D/logs;', f'L={H}/logs;')
rep('ROS_DOMAIN_ID=39 GZ_PARTITION=plandemo', f'ROS_DOMAIN_ID={DOM} GZ_PARTITION={PART}')
rep('\n$D/stop_demo.sh\n', '\n: stop_demo skipped\n')
rep('''POSE="x:=35.0 y:=-29.0 z:=$(python3 $D/make_yosemite_reconf.py | awk '{print $3}') yaw:=4.2324"''', f'POSE="{POSE}"')
rep('SDF=$D/yosemite_reconf.sdf', f'SDF={H}/yw/{WF}')
rep('$D/reconf_demo.launch.py', f'{H}/drv/reconf_demo.launch.py')
for f in ('demo_reconf.py', 'demo_panel.py', 'explain_window.py'):
    rep(f'$D/{f}', f'{H}/drv/{f}', f == 'demo_reconf.py')
rep('python3 $D/win.py place', ': win.py skipped', False)
if show != '1':                                         # headless: no RViz / panel / explain window
    rep('QT_QPA_PLATFORM=xcb bg rviz', ': rviz skipped; true bg rviz')
    rep('QT_QPA_PLATFORM=xcb bg panel', ': panel skipped; true bg panel')
    rep('QT_QPA_PLATFORM=xcb bg explain', ': explain skipped; true bg explain')
laps = f'  bg laps python3 {H}/drv/demo_reconf.py --ros-args -p use_sim_time:=true\n'
rep(laps, laps + (f'  bg bt_status ros2 topic echo --full-length /bt/status std_msgs/msg/String\n' + (
    '' if base == '1' else
    f'  bg rlrunner ros2 run masqiller_reconfig rl_skill_runner.py --ros-args --params-file {H}/drv/rl_runner.yaml\n'
    f'  bg rl_status ros2 topic echo --full-length /rl_skill/status std_msgs/msg/String\n')))
for bad in ('ROS_DOMAIN_ID=39', 'plandemo', '\n$D/stop_demo.sh', 'L=$D/logs', '$D/demo_reconf.py', '$D/reconf_demo.launch.py',
            '$D/yosemite_reconf.sdf'):
    if bad in t:
        sys.exit(f'transform incomplete: {bad!r} still in the copy')
open(dst, 'w').write(t)
PY
chmod +x $H/start_demo_test.sh
[ "${DRY:-0}" = 1 ] && { echo "DRY=1: prepared $H (start_demo_test.sh, yaml, runner params); no sim started"; exit 0; }

# ---- our processes = environ has our domain AND partition (never pkill -f; ancestors excluded)
anc=" "; p=$$; while [ "$p" -gt 1 ] 2>/dev/null; do anc="$anc$p "; p=$(ps -o ppid= -p $p | tr -d ' '); done
ours() { for p in $(ps -u $USER -o pid=); do case "$anc" in *" $p "*) continue;; esac
  e=$( (tr '\0' '\n' < /proc/$p/environ) 2>/dev/null) || continue
  grep -qx ROS_DOMAIN_ID=$DOM <<< "$e" && grep -qx GZ_PARTITION=$PART <<< "$e" && echo $p; done; }
cleanup() { local K; K=$(ours); [ -n "$K" ] && kill -INT $K 2>/dev/null
  for i in $(seq 15); do sleep 1; [ -z "$(ours)" ] && break; done; K=$(ours); [ -n "$K" ] && kill -9 $K 2>/dev/null; }
trap 'cleanup; exit 130' INT TERM

export SIM_GATE_HEAVY=1 DEMO_REVERSE_BT=1
[ "$BASELINE" = 1 ] || export MASQ_DRIVER_MODULE_PASSTHROUGH=/rl_skill/module_cmd
T0=$(date +%s)
{ echo "rl_yosemite_trial $TAG: section $SEC, npz $NPZ, baseline $BASELINE, start u $START_U ($POSE), pass u >= $PASS_U"
  echo "start $(date +%T) load $(cut -d' ' -f1 /proc/loadavg) mem_avail $(free -m | awk '/^Mem:/{print $7}')"; } > $H/result.txt
GUI=$([ "${SHOW:-0}" = 1 ] && echo 1 || echo 0) MEM_MIN=${MEM_MIN:-5000} setsid bash $H/start_demo_test.sh yosemite_reconf \
  > $H/start_demo.out 2>&1 < /dev/null &
SP=$!
for i in $(seq 1440); do grep -q 'sim_gate: go\|sim_gate(priority): go' $H/start_demo.out 2>/dev/null && break
  kill -0 $SP 2>/dev/null || break; sleep 5; done
for i in $(seq 360); do grep -q 'robot up' $H/start_demo.out 2>/dev/null && break; kill -0 $SP 2>/dev/null || break; sleep 5; done
TU=$(date +%s); echo "robot up after $((TU-T0)) s: $(grep 'robot up' $H/start_demo.out)" >> $H/result.txt

TR=$H/drv/logs/reconf_trace.csv; ST=$H/logs/stack.log; UMAX=""; T_PASS=""
if [ "${REC:-0}" = 1 ]; then   # same domain + partition as the sim: cleanup() also stops it if the trial is interrupted
  echo "$SEC $([ "$BASELINE" = 1 ] && echo baseline || echo "RL $(basename $NPZ)") | pass at u >= $PASS_U" > $H/rec/status.txt
  ROS_DOMAIN_ID=$DOM GZ_PARTITION=$PART GZ_IP=127.0.0.1 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST setsid /usr/bin/python3 $RECD/sim_rec.py \
    --world $(grep -o '<world name="[^"]*' $H/yw/$WF | head -1 | cut -d'"' -f2) --out $H/video.mp4 --tag "$TAG" --trace $TR \
    --status $H/rec/status.txt > $H/rec/rec.log 2>&1 < /dev/null &
  RECPID=$!
fi
while [ $(( $(date +%s) - TU )) -lt $T_MAX ]; do
  sleep 10
  [ -s $TR ] && UMAX=$(awk -F, 'NR>1 && $3+0>m {m=$3+0} END{print m+0}' $TR)
  if [ -n "$UMAX" ] && python3 -c "import sys; sys.exit(0 if $UMAX >= $PASS_U else 1)"; then
    T_PASS=$(awk -F, -v p=$PASS_U 'NR==2{t0=$1} NR>1 && $3+0>=p {print $1-t0; exit}' $TR); break; fi
  grep -q 'mission_failed' $ST 2>/dev/null && break
done
sleep 3
cnt() { local c; c=$(grep -cE "$1" "$2" 2>/dev/null); echo ${c:-0}; }
RL_START=$(cnt 'rl_skill_start' $ST); RL_OK=$(cnt 'rl_skill_ok' $ST); RL_FAIL=$(cnt 'rl_skill_fail' $ST)
MF=$(grep -m1 -o 'mission_failed: .*' $ST 2>/dev/null | tr -d "'\"")
EXTRACT=$(cnt 'extract[a-z_]*: ' $ST); WD=$(cnt 'module passthrough: no command' $H/logs/spawn.log)
PASS=0; [ -n "$T_PASS" ] && [ -z "$MF" ] && PASS=1
if [ "${REC:-0}" = 1 ]; then
  echo "$([ $PASS = 1 ] && echo PASS || echo FAIL)  max u ${UMAX:-?} (pass at $PASS_U)  t_pass ${T_PASS:-never}${MF:+  $MF}" >> $H/rec/status.txt
  kill -INT $RECPID 2>/dev/null; for i in $(seq 180); do kill -0 $RECPID 2>/dev/null || break; sleep 1; done
fi
{ echo "PASS=$PASS  max u ${UMAX:-?} (pass at $PASS_U), sim s from start to pass: ${T_PASS:-never}"
  echo "rl_skill: start $RL_START ok $RL_OK fail $RL_FAIL | other extraction events $EXTRACT | driver watchdog fallbacks $WD"
  echo "mission_failed: ${MF:-none}"
  grep -h -o 'rl_skill_[a-z]*: .*' $ST 2>/dev/null | head -20
  for n in world spawn stack laps rlrunner; do f=$H/logs/$n.log; [ -f $f ] || continue
    echo "$n: lines $(wc -l < $f), tracebacks $(grep -c Traceback $f), died $(grep -cE 'process has died|exit code -' $f)"; done
} >> $H/result.txt
[ "${REC:-0}" = 1 ] && { echo "video: $(grep 'sim_rec:' $H/rec/rec.log | tail -1 | cut -c1-400)"; echo "rtf (lap lines): $(python3 $RECD/run_rtf.py $H 2>&1)"; } >> $H/result.txt
python3 - $H/summary.json <<PY
import json; json.dump(dict(tag='$TAG', section='$SEC', npz='$NPZ', baseline=$BASELINE, start_u=$START_U, pass_u=$PASS_U,
    passed=bool($PASS), u_max=float('${UMAX:-0}' or 0), t_pass=${T_PASS:-None}, rl_start=$RL_START, rl_ok=$RL_OK,
    rl_fail=$RL_FAIL, watchdog_fallbacks=$WD, mission_failed='${MF:-}' or None), open('$H/summary.json', 'w'), indent=1)
PY
[ "${KEEP:-0}" = 1 ] && { echo "KEEP=1: sim left running (domain $DOM, partition $PART)" >> $H/result.txt; cat $H/result.txt; exit 0; }
cleanup; sleep 2; echo "leftover after cleanup: $(ours | wc -w)" >> $H/result.txt
rm -rf $H/drv/__pycache__ $H/yw/yosemite_reconf*.sdf $H/drv/logs/*.png
echo "RESULT $TAG pass=$PASS" >> $H/result.txt; cat $H/result.txt
