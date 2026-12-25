#!/bin/bash
# fix6h/mapfix/install.sh (25 Dec): obstacle stop 2-of-3 map confirm + sigma-discounted stop test (change_reasons/35,
# with 17) and the camera-blind speed cap (36). STAGED: run by hand.
#
#   ./install.sh             checks + install + tests
#   ./install.sh --check     checks only (each live md5 == the staged base, staged files compile); nothing written
#   ./install.sh --rollback  put the <file>.pre_mapfix backups (this folder) back; the new test files are removed
#
# reconfig_core.py and reconfig_policy.py go together (the policy reads the new obstacle_confirm_* DEFAULTS).
# mission_bt.py is NOT touched. Symlink install (install/ links to src/): no colcon build needed; running nodes pick the
# change up at their next start.
set -uo pipefail
HERE=$(cd "$(dirname "$0")" && pwd)
SRC=$HOME/ros2_ws/src
# path (relative to ros2_ws/src) | expected live md5 before install ('new' = must not exist)
FILES=(
  "masqiller_reconfig/scripts/reconfig_core.py|97d961a966fa3832a38b5b3d1f8d4b97"
  "masqiller_reconfig/scripts/reconfig_policy.py|d23f6f72891ef372d7f31017b7de3c34"
  "masqiller_navigation/scripts/elevation_mapper.py|981a04911b2c5e10989ccf1862caa998"
  "masqiller_reconfig/test/test_mapfix.py|new"
  "masqiller_navigation/test/test_input_status.py|new"
)
MODE=${1:-install}
case "$MODE" in install|--check|--rollback) ;; *) echo "usage: $0 [--check|--rollback]" >&2; exit 2;; esac
die() { echo "install.sh: $*" >&2; exit 1; }
md5() { md5sum "$1" 2>/dev/null | cut -d' ' -f1; }
bk() { echo "$HERE/$(basename "$1").pre_mapfix"; }

put() {   # atomic: tmp in the target dir, chmod --reference (keeps the exec bit), mv
  local src=$1 dst=$2 ref=$3 tmp
  tmp=$(mktemp "$(dirname "$dst")/.$(basename "$dst").mapfix.XXXXXX") || return 1
  cp "$src" "$tmp" && chmod --reference="$ref" "$tmp" && mv -f "$tmp" "$dst" || { rm -f "$tmp"; return 1; }
}

if [ "$MODE" = --rollback ]; then
  for e in "${FILES[@]}"; do f=${e%%|*}; base=${e##*|}; dst=$SRC/$f
    if [ "$base" = new ]; then rm -f "$dst" && echo "removed $f"
    else [ -f "$(bk "$f")" ] || die "no backup $(bk "$f")"; put "$(bk "$f")" "$dst" "$(bk "$f")" && echo "restored $f ($(md5 "$dst"))"; fi
  done; exit 0
fi

young=""
while read -r pid et; do [ -n "$pid" ] && [ "$et" -lt 90 ] && young="$young $pid(${et}s)"; done \
  < <(ps -C gz-sim-main -o pid=,etimes= 2>/dev/null)
[ -n "$young" ] && [ "$MODE" != --check ] && die "gz-sim-main younger than 90 s:$young; try again in a minute"

bad=0
for e in "${FILES[@]}"; do f=${e%%|*}; base=${e##*|}; dst=$SRC/$f
  [ -f "$HERE/ros2_ws/src/$f" ] || { echo "MISSING staged $f"; bad=1; continue; }
  if [ "$base" = new ]; then [ -e "$dst" ] && { echo "EXISTS (expected new) $f"; bad=1; } || echo "ok (new)  $f"
  else got=$(md5 "$dst"); [ "$got" = "$base" ] && echo "ok md5    $f ($got)" || { echo "MD5 MISMATCH $f: live $got, expected $base"; bad=1; }; fi
  python3 -m py_compile "$HERE/ros2_ws/src/$f" 2>/dev/null || { echo "COMPILE FAIL staged $f"; bad=1; }
done
find "$HERE/ros2_ws" -name __pycache__ -type d -prune -exec rm -rf {} + 2>/dev/null
[ $bad = 0 ] || die "checks failed: nothing installed (re-stage on the new base)"
echo "checks OK"
[ "$MODE" = --check ] && exit 0

for e in "${FILES[@]}"; do f=${e%%|*}; base=${e##*|}; dst=$SRC/$f; s=$HERE/ros2_ws/src/$f
  if [ "$base" = new ]; then
    ref=$(ls "$(dirname "$dst")"/test_*.py 2>/dev/null | head -1)
    put "$s" "$dst" "${ref:-$s}"
  else cp -p "$dst" "$(bk "$f")" && put "$s" "$dst" "$dst"; fi || die "install of $f failed (earlier files are in; --rollback)"
  echo "installed $f ($(md5 "$dst"))"
done

set +u; source /opt/ros/lyrical/setup.bash; source $HOME/ros2_ws/install/setup.bash; set -u
export ROS_DOMAIN_ID=47 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
rc=0
( cd $SRC/masqiller_navigation/test && timeout 200 python3 -m pytest -q -p no:cacheprovider . ) || rc=1
( cd $SRC/masqiller_reconfig/test && timeout 500 python3 -m pytest -q -p no:cacheprovider --ignore=test_reconfig_core.py . ) || rc=1
( cd $SRC/masqiller_reconfig/test && timeout 200 python3 test_reconfig_core.py > /dev/null ) || rc=1
[ $rc = 0 ] && echo "TESTS OK" || echo "TESTS FAILED (installed anyway; ./install.sh --rollback to undo)"
exit $rc
