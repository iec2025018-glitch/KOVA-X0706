#!/bin/bash
# codefix_staged/install.sh: install the 25 Dec code-only fixes (risk suite m3, m4, f4, start_demo world write, m2).
# STAGED ONLY: nobody has run this yet. Run it by hand when the RL trial / exhibition allow a change.
#
#   ./install.sh            check + install + test
#   ./install.sh --check    only the checks (live == baseline, no young gz-sim-main), nothing written
#   ./install.sh --rollback put the .pre_codefix backups back (atomic, same mode)
#   FORCE=1 ./install.sh    install even if a live file differs from the baseline it was staged against
#
# Files (paths relative to $HOME; the staged copy is ./<path>):
#   ros2_ws/src/swerve_sim_env/launch/spawn_masqiller.launch.py      m3: electronics launch arg (default true: 16.307 kg)
#   ros2_ws/src/masqiller_localization/scripts/slip_odometry.py      m4: wheel_fz 36.7 -> 40.0 N
#   ros2_ws/src/swerve_sim_env/config/masqiller_models/grip_presets.yaml   m4: stale "~36.7 N" header comment
#   swerve_metrics/masqiller_tests/planning/demo/start_demo.sh       f4: FAULT_DETECTOR=1 (opt-in) -> fault_detector:=true
#   swerve_metrics/masqiller_tests/planning/demo/make_yosemite_reconf.py   world write: tmp + rename, skip if inputs unchanged
#   swerve_metrics/masqiller_tests/safety/test_board_mode_555.py     m2: NEW, the 555 variant of the board-mode suite
# Follow-up (25 Dec 04:30, the four m2 findings):
#   ros2_ws/src/swerve_sim_env/scripts/roboterrain/motor_model.py    passive(): Coulomb friction inside the implicit
#                                                                     step (rollback on); battery power <= V_pack |i|
#   ros2_ws/src/masqiller_safety/scripts/safety_core.py               MOTOR_PROFILES jgb37_520 / gm37_555 (assumed)
#   ros2_ws/src/masqiller_safety/scripts/teensy_sim.py                board profile by motor_variant ('' = motor_model.yaml)
#   ros2_ws/src/masqiller_safety/scripts/safety_supervisor.py         motor_variant param ('' = configured limits)
#   ros2_ws/src/masqiller_safety/test/test_motor_profiles.py          NEW: hold does not trip, stall does
#   (spawn_masqiller.launch.py also passes motor_variant to teensy_sim / safety_supervisor with safety:=true)
# The workspace is a symlink install (install/ links to src/): no colcon build is needed.
# Backups: ./backup/<path>.pre_codefix (outside src/ so colcon never installs them).
set -uo pipefail
HERE=$(cd "$(dirname "$0")" && pwd)
BK=$HERE/backup
FILES=(
  ros2_ws/src/swerve_sim_env/launch/spawn_masqiller.launch.py
  ros2_ws/src/masqiller_localization/scripts/slip_odometry.py
  ros2_ws/src/swerve_sim_env/config/masqiller_models/grip_presets.yaml
  swerve_metrics/masqiller_tests/planning/demo/start_demo.sh
  swerve_metrics/masqiller_tests/planning/demo/make_yosemite_reconf.py
  swerve_metrics/masqiller_tests/safety/test_board_mode_555.py
  ros2_ws/src/swerve_sim_env/scripts/roboterrain/motor_model.py
  ros2_ws/src/masqiller_safety/scripts/safety_core.py
  ros2_ws/src/masqiller_safety/scripts/teensy_sim.py
  ros2_ws/src/masqiller_safety/scripts/safety_supervisor.py
  ros2_ws/src/masqiller_safety/test/test_motor_profiles.py
)
MODE=${1:-install}
die() { echo "install.sh: $*" >&2; exit 1; }

# ---- refuse while a Gazebo sim is starting (it may be reading a launch / world file right now)
young=""
while read -r pid et; do
  [ -n "$pid" ] && [ "$et" -lt 90 ] && young="$young $pid(${et}s)"
done < <(ps -C gz-sim-main -o pid=,etimes= 2>/dev/null)
[ -n "$young" ] && die "gz-sim-main younger than 90 s:$young; try again in a minute"

base_sha() { awk -v f="$1" '$2 == f {print $1}' "$HERE/BASE.sha256"; }

install_one() {   # atomic: tmp in the target dir, chmod --reference, mv
  local src=$1 dst=$2 ref=$3 tmp
  tmp=$(mktemp "$(dirname "$dst")/.$(basename "$dst").codefix.XXXXXX") || return 1
  cp "$src" "$tmp" && chmod --reference="$ref" "$tmp" && mv -f "$tmp" "$dst" || { rm -f "$tmp"; return 1; }
}

if [ "$MODE" = --rollback ]; then
  for f in "${FILES[@]}"; do
    live=$HOME/$f; b=$BK/$f.pre_codefix
    if [ -f "$b" ]; then install_one "$b" "$live" "$b" && echo "restored $f"
    elif [ -f "$BK/$f.new" ]; then rm -f "$live" && rm -f "$BK/$f.new" && echo "removed new file $f"
    fi
  done
  exit 0
fi

# ---- checks: staged copy present, live file still the one the fix was staged against
for f in "${FILES[@]}"; do
  [ -f "$HERE/$f" ] || die "missing staged file $HERE/$f"
  live=$HOME/$f; want=$(base_sha "$f")
  if [ -n "$want" ]; then
    [ -f "$live" ] || die "live file missing: $live"
    have=$(sha256sum < "$live" | cut -d' ' -f1)
    if [ "$have" != "$want" ]; then
      if cmp -s "$live" "$HERE/$f"; then echo "already installed: $f"
      elif [ "${FORCE:-0}" = 1 ]; then echo "WARNING: $f changed since staging (FORCE=1: installing anyway)"
      else die "$f changed since it was staged (sha $have != baseline $want): re-stage, or FORCE=1"; fi
    fi
  elif [ -e "$live" ] && ! cmp -s "$live" "$HERE/$f"; then
    die "$f is new in the staging but a different file exists at $live"
  fi
done
[ "$MODE" = --check ] && { echo "checks OK (nothing written)"; exit 0; }

# ---- backup (cmp-verified) + atomic install
for f in "${FILES[@]}"; do
  live=$HOME/$f; stg=$HERE/$f; b=$BK/$f.pre_codefix
  mkdir -p "$(dirname "$b")"
  if [ -f "$live" ]; then
    cmp -s "$live" "$stg" && { echo "unchanged: $f"; continue; }
    [ -f "$b" ] || cp -p "$live" "$b" || die "backup failed: $f"
    cmp "$live" "$b" || die "backup of $f differs from the live file; not installing it"
    install_one "$stg" "$live" "$live" || die "install failed: $f (live file untouched or restored by mv semantics)"
  else
    install_one "$stg" "$live" "$stg" || die "install failed (new): $f"
    : > "$BK/$f.new"
  fi
  cmp -s "$live" "$stg" || die "post-install compare failed: $f"
  echo "installed: $f"
done

# ---- tests (light, niced; no sim)
source /opt/ros/lyrical/setup.bash >/dev/null 2>&1; source "$HOME/ros2_ws/install/setup.bash" >/dev/null 2>&1
fail=0; ok() { echo "  OK   $*"; }; bad() { echo "  FAIL $*"; fail=1; }
N="nice -n 15"
echo "tests:"
for f in "${FILES[@]}"; do
  case $f in
    *.py)   $N python3 -m py_compile "$HOME/$f" && ok "py_compile $f" || bad "py_compile $f";;
    *.sh)   bash -n "$HOME/$f" && ok "bash -n $f" || bad "bash -n $f";;
    *.yaml) $N python3 -c "import sys, yaml; yaml.safe_load(open(sys.argv[1]))" "$HOME/$f" && ok "yaml $f" || bad "yaml $f";;
  esac
done
# m3: the spawn launch still builds its description; the xacro mass with electronics true / false
$N python3 - <<'PY' && ok "spawn launch loads; electronics true 16.307 kg / false 15.677 kg" || bad "spawn launch / mass"
import importlib.util, os, xacro, xml.etree.ElementTree as ET
from ament_index_python.packages import get_package_share_directory as s
p = os.path.join(s('swerve_sim_env'), 'launch', 'spawn_masqiller.launch.py')
spec = importlib.util.spec_from_file_location('spawn', p); m = importlib.util.module_from_spec(spec); spec.loader.exec_module(m)
ld = m.generate_launch_description()
args = {a.name: a for a in ld.entities if a.__class__.__name__ == 'DeclareLaunchArgument'}
assert 'electronics' in args, 'no electronics arg'
x = os.path.join(s('masqiller_description'), 'urdf', 'masqiller.urdf.xacro')
for e, want in (('true', 16.307), ('false', 15.677)):
    d = xacro.process_file(x, mappings={'sim': 'true', 'rigid_suspension': 'false', 'electronics': e})
    mass = sum(float(i.get('value')) for i in ET.fromstring(d.toxml()).iter('mass'))
    assert abs(mass - want) < 0.005, (e, mass)
PY
# m4: slip_odometry self-test
(cd "$HOME/ros2_ws/src/masqiller_localization/scripts" && timeout 300 $N python3 slip_odometry.py --selftest 2>&1 | tail -1 | grep -q 'SELFTEST PASS') \
  && ok "slip_odometry --selftest" || bad "slip_odometry --selftest"
# world generator: run a COPY (it writes next to itself) and compare with the deployed world
T=$(mktemp -d); cp -p "$HOME/swerve_metrics/masqiller_tests/planning/demo/make_yosemite_reconf.py" "$T/"
ln -s "$HOME/swerve_metrics/masqiller_tests/planning/demo/yosemite_demo.sdf" "$T/yosemite_demo.sdf"
z1=$($N python3 "$T/make_yosemite_reconf.py" 2>/dev/null | awk '{print $3}'); z2=$($N python3 "$T/make_yosemite_reconf.py" 2>&1 >/dev/null)
if [ -n "$z1" ] && cmp -s "$T/yosemite_reconf.sdf" "$HOME/swerve_metrics/masqiller_tests/planning/demo/yosemite_reconf.sdf" && [[ $z2 = *"not rewritten"* ]]; then
  ok "make_yosemite_reconf: spawn z $z1, world byte-identical, 2nd run skipped"
else bad "make_yosemite_reconf (z '$z1', 2nd run '$z2')"; fi
rm -rf "$T"
# safety core + the 555 motor profiles (pytest, pure Python)
(cd "$HOME/ros2_ws/src/masqiller_safety/test" && timeout 300 $N python3 -m pytest -q -p no:cacheprovider test_safety_core.py test_motor_profiles.py > /tmp/codefix_safety_pytest.txt 2>&1) \
  && ok "pytest test_safety_core.py + test_motor_profiles.py: $(tail -1 /tmp/codefix_safety_pytest.txt)" || bad "safety pytest: /tmp/codefix_safety_pytest.txt"
# m2: both board-mode suites (520 pinned = the original, 555 variant)
SF=$HOME/swerve_metrics/masqiller_tests/safety
(cd "$SF" && timeout 600 $N python3 test_board_mode.py > /tmp/codefix_board520.txt 2>&1) && ok "test_board_mode.py (520)" || bad "test_board_mode.py (520): /tmp/codefix_board520.txt"
(cd "$SF" && timeout 600 $N python3 test_board_mode_555.py > /tmp/codefix_board555.txt 2>&1) && ok "test_board_mode_555.py: $(grep -E '^(OK|FAILED)' /tmp/codefix_board555.txt) (expect 48 tests OK, no expected failures)" || bad "test_board_mode_555.py: /tmp/codefix_board555.txt"
[ $fail = 0 ] && echo "ALL OK" || { echo "SOME TESTS FAILED: './install.sh --rollback' restores the backups"; exit 1; }
