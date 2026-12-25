#!/bin/bash
# install.sh [--check | --rollback]  -- RL yaw bridge investigation (change_reasons/39), 25 Dec 2026
# NO code fix: the bridge has no yaw / sign mismatch. Installs only the new regression test
#   masqiller_reconfig/test/test_rl_bridge_path.py  (runner ROS callbacks + start/integrate vs tasks_env, 160 elements,
#   with two negative controls). Run it with ~/.venvs/masq_rl/bin/python (needs mujoco); the ROS python prints SKIP.
#   --check     verify the base files the test was validated against (md5) and that the target is free; change nothing
#   (none)      check, then: back up an existing target to <name>.pre_rlyaw here, write a tmp file next to the live one,
#               chmod --reference (or 0664 for a new file), mv over
#   --rollback  restore <name>.pre_rlyaw if one exists, else remove the installed new test
set -euo pipefail
HERE="$(cd "$(dirname "$(readlink -f "$0")")" && pwd)"
SRC="$HOME/ros2_ws/src"
TEST_REL="masqiller_reconfig/test/test_rl_bridge_path.py"
# base files the test exercises | md5 at validation time (18:45, 25 Dec)
BASE=(
  "$SRC/masqiller_reconfig/scripts/rl_skill_runner.py|0454ae922315f172d11e4658a5638728"
  "$SRC/masqiller_reconfig/scripts/rl_skill_core.py|2d1e2bfaa85310d373f9d98d1edb3d35"
  "$HOME/swerve_metrics/fastsim/mujoco/tasks_env.py|bbf5a6f6875b758b89abdc3bfc1cf7b5"
)
live="$SRC/$TEST_REL"; staged="$HERE/test_rl_bridge_path.py"; name="$(basename "$TEST_REL")"; bak="$HERE/${name}.pre_rlyaw"
MODE=install
case "${1:-}" in --check) MODE=check ;; --rollback) MODE=rollback ;; "") ;; *) echo "usage: $0 [--check|--rollback]"; exit 2 ;; esac

if [ "$MODE" = rollback ]; then
  if [ -f "$bak" ]; then
    tmp="$(dirname "$live")/.${name}.rlyaw_tmp.$$"; cp -p "$bak" "$tmp"; mv -f "$tmp" "$live"; echo "restored $live from $bak"
  elif [ -f "$live" ] && cmp -s "$live" "$staged"; then
    rm -f "$live"; echo "removed $live (new file)"
  else
    echo "nothing to roll back"
  fi
  exit 0
fi

bad=0
for e in "${BASE[@]}"; do
  f="${e%%|*}"; want="${e##*|}"; cur="$(md5sum "$f" | cut -d' ' -f1)"
  if [ "$cur" = "$want" ]; then echo "OK   $f md5 $cur"
  else echo "DIFF $f md5 $cur != $want (changed since validation: re-run the test from here before installing)"; bad=1; fi
done
if [ -e "$live" ]; then
  if cmp -s "$live" "$staged"; then echo "OK   $TEST_REL already installed"; else echo "NOTE $TEST_REL exists and differs: it will be backed up to $bak"; fi
else echo "OK   $TEST_REL (new file)"; fi
[ $bad -eq 0 ] || { echo "check FAILED: nothing changed"; exit 1; }
[ "$MODE" = check ] && { echo "check passed: nothing changed"; exit 0; }

cmp -s "$live" "$staged" 2>/dev/null && { echo "skip (identical)"; exit 0; }
tmp="$(dirname "$live")/.${name}.rlyaw_tmp.$$"
cp "$staged" "$tmp"
if [ -e "$live" ]; then cp -p "$live" "$bak"; chmod --reference="$live" "$tmp"; else chmod 0664 "$tmp"; fi
mv -f "$tmp" "$live"
echo "installed $live"
echo "verify: ~/.venvs/masq_rl/bin/python $live   (expect PASS)"
