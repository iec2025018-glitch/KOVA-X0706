#!/bin/bash
# final_staged/fixes/install.sh (25 Dec, test lead): stale-sensor detection (change_reasons/23), pack cut on every actuator
# (24), f1 missing-camera warning + elevation_mapper shutdown traceback (25). STAGED: run by hand.
#
#   ./install.sh             checks + install + tests
#   ./install.sh --check     checks only (live md5 == expected base, no young gz-sim-main), nothing written
#   ./install.sh --rollback  put the results/*.pre_stalecut backups back (atomic, same mode); new test files removed
#
# Order: install grassfix v8/v9 + codefix FIRST. elevation_mapper.py here is built on grassfix/staged_v9 (md5 49114cf4),
# so this script refuses unless the live mapper is exactly v9. motor_model.py is NOT changed (see change_reasons/24).
# Symlink install (install/ links to src/): no colcon build needed; running nodes pick the change up at their next start.
set -uo pipefail
HERE=$(cd "$(dirname "$0")" && pwd)
R=$HOME/swerve_metrics/masqiller_tests/results
SRC=$HOME/ros2_ws/src
# path (relative to ros2_ws/src) | expected live md5 before install ('new' = must not exist)
FILES=(
  "masqiller_navigation/scripts/elevation_mapper.py|49114cf4f50fd4e65f71f230843f4d4a"
  "masqiller_reconfig/scripts/reconfig_policy.py|d13419fa0d7f73b0e95c40eb61329fdf"
  "masqiller_reconfig/scripts/mission_bt.py|110f5e31269a90fcaf462aee23a2dc6a"
  "swerve_sim_env/scripts/roboterrain/lift_actuator.py|a8411c6536e7684fdd727983ff91f1a6"
  "masqiller_description/scripts/swerve_driver.py|6890dbb0d651d57b4651fa98d1eff5f3"
  "masqiller_navigation/test/test_map_freshness.py|new"
  "masqiller_reconfig/test/test_pack_cut.py|new"
)
MODE=${1:-install}
die() { echo "install.sh: $*" >&2; exit 1; }
md5() { md5sum "$1" 2>/dev/null | cut -d' ' -f1; }
bk() { echo "$R/$(basename "$1").pre_stalecut"; }

young=""
while read -r pid et; do [ -n "$pid" ] && [ "$et" -lt 90 ] && young="$young $pid(${et}s)"; done \
  < <(ps -C gz-sim-main -o pid=,etimes= 2>/dev/null)
[ -n "$young" ] && die "gz-sim-main younger than 90 s:$young; try again in a minute"

put() {   # atomic: tmp in the target dir, chmod --reference (keeps the exec bit), mv
  local src=$1 dst=$2 ref=$3 tmp
  tmp=$(mktemp "$(dirname "$dst")/.$(basename "$dst").stalecut.XXXXXX") || return 1
  cp "$src" "$tmp" && chmod --reference="$ref" "$tmp" && mv -f "$tmp" "$dst" || { rm -f "$tmp"; return 1; }
}

if [ "$MODE" = --rollback ]; then
  for e in "${FILES[@]}"; do f=${e%%|*}; base=${e##*|}; dst=$SRC/$f
    if [ "$base" = new ]; then rm -f "$dst" && echo "removed $f"
    else [ -f "$(bk "$f")" ] || die "no backup $(bk "$f")"; put "$(bk "$f")" "$dst" "$dst" && echo "restored $f ($(md5 "$dst"))"; fi
  done; exit 0
fi

bad=0
for e in "${FILES[@]}"; do f=${e%%|*}; base=${e##*|}; dst=$SRC/$f
  [ -f "$HERE/ros2_ws/src/$f" ] || { echo "MISSING staged $f"; bad=1; continue; }
  if [ "$base" = new ]; then [ -e "$dst" ] && { echo "EXISTS (expected new) $f"; bad=1; }
  else got=$(md5 "$dst"); [ "$got" = "$base" ] || { echo "MD5 MISMATCH $f: live $got, expected $base"; bad=1; }; fi
done
for e in "${FILES[@]}"; do f=${e%%|*}; python3 -m py_compile "$HERE/ros2_ws/src/$f" || bad=1; done
[ $bad = 0 ] || die "checks failed: nothing installed (install grassfix v9 / codefix first, or re-stage on the new base)"
echo "checks OK"
[ "$MODE" = --check ] && exit 0

for e in "${FILES[@]}"; do f=${e%%|*}; base=${e##*|}; dst=$SRC/$f; s=$HERE/ros2_ws/src/$f
  if [ "$base" = new ]; then cp "$s" "$dst" && chmod 644 "$dst"
  else cp -p "$dst" "$(bk "$f")" && put "$s" "$dst" "$dst"; fi || die "install of $f failed (earlier files are in; --rollback)"
  echo "installed $f ($(md5 "$dst"))"
done

source /opt/ros/lyrical/setup.bash; source $HOME/ros2_ws/install/setup.bash
export ROS_DOMAIN_ID=47 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
rc=0
( cd $SRC/masqiller_navigation/test && timeout 200 python3 -m pytest -q -p no:cacheprovider test_map_freshness.py test_cloud_zalign.py ) || rc=1
( cd $SRC/masqiller_reconfig/test && timeout 400 python3 -m pytest -q -p no:cacheprovider --ignore=test_reconfig_core.py . ) || rc=1
( cd $SRC/masqiller_reconfig/test && timeout 200 python3 test_reconfig_core.py > /dev/null ) || rc=1
( cd $SRC/masqiller_description/test && timeout 200 python3 -m pytest -q -p no:cacheprovider . ) || rc=1
[ $rc = 0 ] && echo "TESTS OK" || echo "TESTS FAILED (installed anyway; ./install.sh --rollback to undo)"
exit $rc
