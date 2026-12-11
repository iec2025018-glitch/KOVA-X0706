#!/bin/bash
# slope2 re-validation (written 11 Dec ~16:00, NOT started by its author): the two Rubicon motor gates with the
# direction-aware slope limits + fail-fast overlays (planning/slope_limits/README.md "slope2").
# Spawn keeps motor_variant:=$V (motor model eta); Nav2 gets motor_variant:=${V}_critic (MPPI MasqillerSlopeCritic)
# or ${V}_dir (param-only fallback). Same goals / start / harness as rerun4/queue_prio.sh.
#
# Step 0 (critic runs only): the plugin package must be built into ~/ros2_ws. Per the standing rule that happens
# only while NO Gazebo sim runs: this script waits for zero gz-sim-main, copies the package from ~/ros2_ws_bundle/src
# (new package; nothing else is rebuilt) and builds it alone. SKIP_BUILD=1 skips step 0 (critic runs then need the
# package already installed, else they are skipped). ONLY=dir|critic runs one family.
#
# Acceptance (per run, from results/<tag>.txt + logs/nav_<tag>.log):
#   A1 every ABORTED goal: time_s <= 60 (fail fast; old 107-160 sim-s). 206 "goal in lethal" stays ~0-1 s.
#   A2 no goal ends lower than its start on an uphill leg by > 5 cm without the goal being downhill (no roll-back);
#      final pitch <= 12 deg; min_stability_margin_deg >= 20.
#   A3 nav log: "MasqillerSlopeCritic: cells" (critic configured), no "Failed to load"/"Failed to create",
#      no "Running spin" (fail-fast BT active), count of "over a slope limit" lines (critic refusals).
#   A4 eta0.297 critic: goal 1 no longer 206 (offline: 9/10 legs admissible, goals 4 and 6 only by 2.7x / 3.5x
#      detours that the isotropic Smac 2D planner may not find -> those should fail fast, not wander);
#      eta0.297 dir: offline 6-10/10 legs admissible (window-dependent); eta0.6 (both): >= 3 successes as before,
#      goal 4 no roll-back and either success or ABORTED <= 60 s.
#   A5 any goal still running at GOAL_TIMEOUT (CANCELED, "timeout") = wander not caught by Nav2 -> report path_m
#      vs straight-line distance (goal-6 pattern, see README).
cd $HOME/swerve_metrics/masqiller_tests/planning
export GZ_IP=127.0.0.1 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
# 120 sim-s per goal (6x the slowest successful Rubicon goal, 20.5 s): Nav2 should abort well before; the cap only
# bounds a wander (A5). Old gates used 200.
export GOAL_TIMEOUT=${GOAL_TIMEOUT:-120}
R='-8.5,1.5;-6.5,2.0;-6.5,0.0;-9.5,0.0;-10.5,2.0;-11.5,0.5;-11.0,-1.5;-9.0,-2.0;-7.5,-1.0;-8.5,-1.0'
GL="cascade:=stages odom_tf:=false stability_guard:=true"
PKG=masqiller_slope_critic
have_critic() { [ -f $HOME/ros2_ws/install/$PKG/share/$PKG/critics.xml ]; }

if [ "${ONLY:-}" != dir ] && [ "${SKIP_BUILD:-0}" != 1 ] && ! have_critic; then
  echo "$(date +%T) step 0: waiting for no gz-sim-main before building $PKG into ~/ros2_ws"
  while [ "$(ps -eo comm= | grep -c '^gz-sim-main$')" != 0 ]; do sleep 60; done
  [ -d $HOME/ros2_ws/src/$PKG ] || cp -a $HOME/ros2_ws_bundle/src/$PKG $HOME/ros2_ws/src/$PKG
  ( source /opt/ros/lyrical/setup.bash && cd $HOME/ros2_ws && \
    colcon build --symlink-install --packages-select $PKG --cmake-args -DCMAKE_BUILD_TYPE=Release ) \
    > logs/build_$PKG.log 2>&1
  echo "$(date +%T) step 0: build rc $? (logs/build_$PKG.log)"
fi

FAMS="critic dir"; [ -n "${ONLY:-}" ] && FAMS=$ONLY
for F in $FAMS; do
  if [ $F = critic ] && ! have_critic; then echo "$(date +%T) $PKG not installed: skipping critic runs"; continue; fi
  for V in jgb37_520_12v_330rpm_eta06 jgb37_520_12v_330rpm; do
    T=gate_rubicon1_slope2${F}${V#jgb37_520_12v_330rpm}
    grep -q "^REPORT" results/$T.txt 2>/dev/null && { echo "$(date +%T) skip $T (done)"; continue; }
    echo "$(date +%T) $T (spawn $V, nav ${V}_$F)"
    NAV_ARGS="motor_variant:=${V}_$F" TEST_TIMEOUT=10800 LAUNCH_EXTRA="$GL motor_model:=true motor_variant:=$V" \
      PART=plan1 MODE=rubicon GOALS=$R ./run.sh $T nav_test.py rubicon -8.5 -1.0 4.3 1.5708
    rc=$?; echo "$(date +%T) $T rc $rc"
    # A1/A3 quick summary (full review by hand)
    python3 - "$T" <<'PY'
import json, sys
t = sys.argv[1]
g = [json.loads(l[5:]) for l in open(f'results/{t}.txt') if l.startswith('GOAL ')]
ok = sum(x.get('status') == 'SUCCEEDED' for x in g)
slow = [(i + 1, x['time_s']) for i, x in enumerate(g) if x.get('status') == 'ABORTED' and x.get('time_s', 0) > 60]
log = open(f'logs/nav_{t}.log', errors='replace').read()
print(f"SUMMARY {t}: {ok}/{len(g)} succeeded; aborted > 60 s: {slow or 'none'}; critic cfg "
      f"{log.count('MasqillerSlopeCritic: cells')}, refusals {log.count('over a slope limit')}, "
      f"spins {log.count('Running spin')}, load errors {log.count('Failed to load') + log.count('Failed to create')}")
PY
  done
done
echo "$(date +%T) RERUN5_DONE"
