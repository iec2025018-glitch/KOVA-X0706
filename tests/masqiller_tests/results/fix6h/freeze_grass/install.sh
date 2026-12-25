#!/bin/bash
# fix6h/freeze_grass install (change_reasons/37 split L2 bridge + F2c freeze test; 38 grass turn-round, if staged).
#   ./install.sh --check [bridge|grass|all]   verify: live md5 == base (or already == staged), staged files present,
#                                              unit tests pass. Changes NOTHING.
#   ./install.sh [bridge|grass|all]            same checks, then per file: backup <file>.pre_fg, temp file in the same
#                                              folder, chmod --reference, mv (atomic). Default component: bridge.
#   ./install.sh --rollback [bridge|grass|all] restore <file>.pre_fg (new files: removed).
# The install is symlinked (ros2_ws/install -> src), so no colcon build is needed. Stop no process: a running launch
# keeps the file it loaded; the change applies to the next launch.
set -u
FG=$(cd "$(dirname "$(readlink -f "$0")")" && pwd)
SRC=${FG_SRC:-$HOME/ros2_ws/src}; RS=${FG_RS:-$HOME/swerve_metrics/masqiller_tests/risk_suite}   # FG_*: dry-run on a copy
MODE=install; [ "${1:-}" = --check ] && { MODE=check; shift; }; [ "${1:-}" = --rollback ] && { MODE=rollback; shift; }
COMP=${1:-bridge}
# component | live path | base md5 (NEW = must not exist) | staged file | test (run from $FG, empty = none)
ROWS=(
"bridge|$SRC/swerve_sim_env/launch/spawn_masqiller.launch.py|353854860f665082fcaea495bedaf0ae|src/swerve_sim_env/launch/spawn_masqiller.launch.py|tests/test_split_l2_bridge.py"
"bridge|$RS/freeze_eval.py|NEW|risk_suite/freeze_eval.py|tests/test_freeze_eval.py"
"bridge|$RS/queue_freeze_full.sh|NEW|risk_suite/queue_freeze_full.sh|"
)
[ -f "$FG/grass_rows.sh" ] && source "$FG/grass_rows.sh"     # adds the grass rows (38) only when that fix is staged
sel=(); for r in "${ROWS[@]}"; do c=${r%%|*}; { [ "$COMP" = all ] || [ "$COMP" = "$c" ]; } && sel+=("$r"); done
[ ${#sel[@]} -gt 0 ] || { echo "no files for component '$COMP' (bridge | grass | all; grass needs grass_rows.sh)"; exit 2; }
md5() { [ -e "$1" ] && md5sum "$1" | cut -d' ' -f1 || echo NONE; }
bad=0; todo=()
for r in "${sel[@]}"; do IFS='|' read -r c live base st tst <<< "$r"
  [ -f "$FG/$st" ] || { echo "FAIL $c: staged file missing $FG/$st"; bad=1; continue; }
  want=$(md5 "$FG/$st"); have=$(md5 "$live")
  if [ $MODE = rollback ]; then todo+=("$r"); continue; fi
  if [ "$have" = "$want" ]; then echo "ok   $c: $live already installed ($want)"
  elif [ "$base" = NEW ] && [ "$have" = NONE ]; then echo "ok   $c: $live new file"; todo+=("$r")
  elif [ "$have" = "$base" ]; then echo "ok   $c: $live live md5 $have == base"; todo+=("$r")
  else echo "FAIL $c: $live live md5 $have, expected base $base (someone changed it: rebase the staged file)"; bad=1; fi
done
if [ $MODE != rollback ]; then
  set +u; source /opt/ros/lyrical/setup.bash 2>/dev/null; source $HOME/ros2_ws/install/setup.bash 2>/dev/null; set -u
  for r in "${sel[@]}"; do IFS='|' read -r c live base st tst <<< "$r"; [ -n "$tst" ] || continue
    out=$(cd "$FG" && timeout 300 python3 "$tst" 2>&1); rc=$?
    [ $rc = 0 ] && echo "ok   $c: $tst $(echo "$out" | tail -1)" || { echo "FAIL $c: $tst rc $rc"; echo "$out" | tail -15; bad=1; }
  done
fi
[ $bad = 0 ] || { echo "CHECK FAILED: nothing installed"; exit 1; }
[ $MODE = check ] && { echo "CHECK OK (${#todo[@]} file(s) to install for '$COMP'; nothing changed)"; exit 0; }
for r in "${todo[@]}"; do IFS='|' read -r c live base st tst <<< "$r"
  if [ $MODE = rollback ]; then
    if [ -f "$live.pre_fg" ]; then cp -p "$live.pre_fg" "$live.fg_tmp" && mv "$live.fg_tmp" "$live" && echo "restored $live"
    elif [ "$base" = NEW ] && [ -f "$live" ] && [ "$(md5 "$live")" = "$(md5 "$FG/$st")" ]; then rm -f "$live" && echo "removed new $live"
    else echo "skip $live (no .pre_fg backup)"; fi
    continue
  fi
  tmp="$live.fg_tmp"
  cp "$FG/$st" "$tmp" || { echo "FAIL copy $live"; exit 1; }
  if [ -e "$live" ]; then cp -p "$live" "$live.pre_fg" && chmod --reference="$live" "$tmp"
  else chmod --reference="$FG/$st" "$tmp"; fi
  mv "$tmp" "$live" && echo "installed $live ($(md5 "$live"), mode $(stat -c %a "$live"))"
done
[ $MODE = install ] && echo "INSTALL DONE ($COMP). Next: risk_suite/queue_freeze_full.sh (it waits for this install, then runs F2c)"
