#!/bin/bash
# install.sh [--check]  -- mission RL hand-over fix (change_reasons/34), 25 Dec 2026
#   --check   verify each live file's md5 equals the base the staged copy was edited from; change nothing
#   (none)    same check, then per file: back up to <name>.pre_handover in this folder, write a tmp file next to the
#             live one, chmod --reference (keeps the exec bit), mv over the live file. New files (the test) are created.
# Symlink install (install/.../lib/masqiller_reconfig/*.py -> src): no colcon build needed; restart mission_bt and
# rl_skill_runner (i.e. start the next trial) to load it.
# Rollback: for each file, cp -p <this folder>/<name>.pre_handover <live path>   (and rm the new test file)
set -euo pipefail
HERE="$(cd "$(dirname "$(readlink -f "$0")")" && pwd)"
SRC="$HOME/ros2_ws/src"
# live path relative to $SRC | base md5 (live file the staged copy was edited from; '-' = new file)
FILES=(
  "masqiller_reconfig/scripts/mission_bt.py|b37def34673e4d50ccc400c11daf3c19"
  "masqiller_reconfig/scripts/rl_skill_runner.py|92ddf76124ee1ed9a7b74d65ff62642d"
  "masqiller_reconfig/test/test_mission_rl_handover.py|-"
)
MODE=install; [ "${1:-}" = "--check" ] && MODE=check
bad=0
for e in "${FILES[@]}"; do
  rel="${e%%|*}"; base="${e##*|}"; live="$SRC/$rel"; staged="$HERE/staged/$rel"
  [ -f "$staged" ] || { echo "MISSING staged $staged"; bad=1; continue; }
  if [ "$base" = "-" ]; then
    if [ -e "$live" ]; then
      if cmp -s "$live" "$staged"; then echo "OK   $rel (new file, already installed)"; else echo "DIFF $rel exists and differs (expected new)"; bad=1; fi
    else echo "OK   $rel (new file)"; fi
    continue
  fi
  cur="$(md5sum "$live" | cut -d' ' -f1)"
  if [ "$cur" = "$base" ]; then echo "OK   $rel  md5 $cur = base"
  elif cmp -s "$live" "$staged"; then echo "OK   $rel  already installed"
  else echo "DIFF $rel  md5 $cur != base $base (live changed since staging: re-stage, do not install)"; bad=1; fi
done
[ $bad -eq 0 ] || { echo "check FAILED: nothing changed"; exit 1; }
[ "$MODE" = check ] && { echo "check passed: nothing changed"; exit 0; }
for e in "${FILES[@]}"; do
  rel="${e%%|*}"; live="$SRC/$rel"; staged="$HERE/staged/$rel"; name="$(basename "$rel")"
  cmp -s "$live" "$staged" 2>/dev/null && { echo "skip $rel (identical)"; continue; }
  tmp="$(dirname "$live")/.${name}.handover_tmp.$$"
  cp "$staged" "$tmp"
  if [ -e "$live" ]; then
    cp -p "$live" "$HERE/${name}.pre_handover"
    chmod --reference="$live" "$tmp"
  else
    chmod 0664 "$tmp"
  fi
  mv -f "$tmp" "$live"
  echo "installed $rel$([ -e "$HERE/${name}.pre_handover" ] && echo "  (backup $HERE/${name}.pre_handover)")"
done
echo "done. Verify: cd $SRC/masqiller_reconfig/test && python3 -m pytest -q ."
