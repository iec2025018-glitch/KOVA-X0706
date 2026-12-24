#!/bin/bash
# version_stamp.sh [--short]: one-line JSON code-version stamp for result rows / summaries (paper R5).
#   commit        GitHub mirror commit: git -C ~/KOVA-X0706 rev-parse --short HEAD (autosync pushes every 15 min)
#   commit_time   its commit time
#   src_sha       sha1 (12 hex) over "<sha1>  <path>" of every source-type file in ~/ros2_ws/src (py yaml xacro urdf sdf
#                 xml launch cpp hpp h c txt cmake sh json config), sorted; build/install/log, __pycache__,
#                 models/yosemite_real, data excluded. Same hash over ~/KOVA-X0706/ros2_ws/src -> src_eq_commit
#                 (true = the live sources are exactly the mirrored tree, i.e. the commit describes the code run)
#   demo_sha      the same over planning/demo (*.py *.sh *.yaml *.launch.py; the demo lives outside the packages)
#   changed_since_commit  live src files newer than the commit time (max 20 names; empty when src_eq_commit)
#   motor_variant $MOTOR, else the motor_model.yaml default      rtf  PROFILE / MASQ_FAST_EXECUTOR / CLOCK_RATE env
# --short: only "commit+src_sha[*]" (* = live src differs from the commit), for CSV columns.
# Read-only; ~1-2 s. Usage in a harness: echo "$(~/swerve_metrics/masqiller_tests/version_stamp.sh)" > run/version.json
M=$HOME/KOVA-X0706; SRC=$HOME/ros2_ws/src; DEMO=$HOME/swerve_metrics/masqiller_tests/planning/demo
tree_sha() {   # <dir>
  ( cd "$1" 2>/dev/null && find . \( -name build -o -name install -o -name log -o -name __pycache__ -o -name .git \
      -o -path ./swerve_sim_env/models/yosemite_real -o -path ./swerve_sim_env/data \) -prune -o -type f \
      \( -name '*.py' -o -name '*.yaml' -o -name '*.yml' -o -name '*.xacro' -o -name '*.urdf' -o -name '*.sdf' -o -name '*.xml' \
         -o -name '*.cpp' -o -name '*.hpp' -o -name '*.h' -o -name '*.c' -o -name '*.txt' -o -name '*.cmake' -o -name '*.sh' \
         -o -name '*.json' -o -name '*.cfg' -o -name '*.rviz' \) -print0 | LC_ALL=C sort -z | xargs -0 -r sha1sum | sha1sum | cut -c1-12 )
}
C=$(git -C $M rev-parse --short HEAD 2>/dev/null || echo none)
CT=$(git -C $M log -1 --format=%cd --date=format:'%Y-%m-%d %H:%M' 2>/dev/null)
S=$(tree_sha $SRC); MS=$(tree_sha $M/ros2_ws/src); EQ=false; [ "$S" = "$MS" ] && EQ=true
if [ "${1:-}" = --short ]; then echo "$C+$S$([ $EQ = true ] || echo '*')"; exit 0; fi
DS=$( cd $DEMO && find . -maxdepth 1 -type f \( -name '*.py' -o -name '*.sh' -o -name '*.yaml' \) -print0 | LC_ALL=C sort -z | xargs -0 sha1sum | sha1sum | cut -c1-12 )
CH=""
if [ $EQ = false ] && [ -n "$CT" ]; then
  CH=$(cd $SRC && find . \( -name build -o -name install -o -name __pycache__ -o -path ./swerve_sim_env/models/yosemite_real -o -path ./swerve_sim_env/data \) -prune \
       -o -type f -newermt "$CT" \( -name '*.py' -o -name '*.yaml' -o -name '*.xacro' -o -name '*.cpp' -o -name '*.txt' -o -name '*.xml' -o -name '*.sdf' \) -print 2>/dev/null \
       | sed 's|^\./||' | head -20 | paste -sd' ')
fi
MV=${MOTOR:-$(awk '/^motor_model:/{f=1} f && /^  variant:/{print $2; exit}' $SRC/swerve_sim_env/config/masqiller_models/motor_model.yaml 2>/dev/null)}
printf '{"commit":"%s","commit_time":"%s","src_sha":"%s","src_eq_commit":%s,"demo_sha":"%s","changed_since_commit":"%s","motor_variant":"%s","rtf":{"profile":"%s","fast_executor":"%s","clock_rate":"%s"},"host":"%s","stamped":"%s"}\n' \
  "$C" "$CT" "$S" "$EQ" "$DS" "$CH" "$MV" "${PROFILE:-default}" "${MASQ_FAST_EXECUTOR:-0}" "${CLOCK_RATE:-}" "$(hostname)" "$(date '+%F %T')"
