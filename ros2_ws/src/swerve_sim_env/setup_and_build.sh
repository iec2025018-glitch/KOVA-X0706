#!/bin/bash
# Set up and build swerve_sim_env on Ubuntu 26.04 + ROS 2 Lyrical + Gazebo Sim 10 (Jetty).
#
#   ./setup_and_build.sh               # install deps (asks for sudo once), build, self-check
#   ./setup_and_build.sh --no-apt      # skip apt (deps already installed)
#   ./setup_and_build.sh --refetch     # also re-download USGS/NAIP/ERA5 data and regenerate Yosemite
#
# The workspace is the folder two levels above this script (…/ros2_ws).
set -euo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS="$(cd "$HERE/../.." && pwd)"
APT=1; REFETCH=0
for a in "$@"; do
  case "$a" in
    --no-apt) APT=0 ;;
    --refetch) REFETCH=1 ;;
    *) echo "unknown option $a"; exit 2 ;;
  esac
done

say() { printf '\n\033[1;34m== %s\033[0m\n' "$*"; }

[ -f /opt/ros/lyrical/setup.bash ] || { echo "ROS 2 Lyrical not found in /opt/ros/lyrical"; exit 1; }
set +u; source /opt/ros/lyrical/setup.bash; set -u

if [ "$APT" = 1 ]; then
  say "apt packages (sudo)"
  sudo apt-get update
  sudo apt-get install -y \
    ros-lyrical-ros-gz ros-lyrical-gz-ros2-control ros-lyrical-ros2-control ros-lyrical-ros2-controllers \
    ros-lyrical-xacro ros-lyrical-robot-state-publisher ros-lyrical-teleop-twist-keyboard \
    python3-numpy python3-pil python3-opencv python3-yaml python3-colcon-common-extensions
fi

say "Gazebo version"
gz sim --versions || true

if [ "$REFETCH" = 1 ]; then
  say "Re-fetching Yosemite data (USGS 3DEP + NAIP + ERA5) and regenerating Suite A"
  rm -f "$HERE"/data/yosemite_real/*.npy "$HERE"/data/yosemite_real/*.json
  python3 "$HERE/scripts/yosemite_real/fetch_yosemite_terrain.py"
elif [ ! -f "$HERE/worlds/yosemite_real/yosemite.sdf" ]; then
  say "Yosemite world missing: generating it (downloads ~70 MB, ~3 min)"
  python3 "$HERE/scripts/yosemite_real/fetch_yosemite_terrain.py"
fi

say "colcon build (symlink install: the 1.2 GB of meshes are not copied)"
cd "$WS"
colcon build --symlink-install --packages-up-to swerve_sim_env
set +u; source "$WS/install/setup.bash"; set -u

say "Self-check"
SHARE="$(ros2 pkg prefix swerve_sim_env)/share/swerve_sim_env"
for w in yosemite_real/yosemite roboterrain/rt_maze roboterrain/rt_inspection roboterrain/rt_rubicon roboterrain/rt_island; do
  if [ -f "$SHARE/worlds/$w.sdf" ]; then echo "  ok   worlds/$w.sdf"; else echo "  MISSING worlds/$w.sdf"; fi
done
for l in swerve-terrain-zones-system gz-sim-rt-actor-pose-publisher-system; do
  if [ -f "$WS/install/swerve_sim_env/lib/lib$l.so" ]; then echo "  ok   lib$l.so"; else echo "  MISSING lib$l.so"; fi
done
if grep -rqiE 'ignition|libign' "$SHARE/worlds" 2>/dev/null; then echo "  WARNING: ignition strings found"; else echo "  ok   no ignition-era plugins"; fi

cat <<EOF

Done. In every new terminal:  source $WS/install/setup.bash
  ros2 launch swerve_sim_env sim.launch.py world:=yosemite            # spawn:=meadow|marsh|sand|forest|trail|road|talus
  ros2 launch swerve_sim_env sim.launch.py world:=rt_rubicon          # rt_maze | rt_inspection | rt_rubicon | rt_island
  ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p stamped:=true
EOF
