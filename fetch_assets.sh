#!/bin/bash
# Restores the large assets that are not stored in git (GitHub refuses files over 100 MB).
#  1. Rubicon mesh (Gazebo Fuel "Rubicon" by OpenRobotics, CC-BY-4.0, 188 MB)
#  2. Yosemite 1:1 world assets (rebuilt from public USGS/USDA data, ~1.6 GB, takes a while), then the cropped
#     fast world yosemite_core (1.2 x 1.2 km box: meadows, forest, Merced river; tiled collision, cylinder trunks)
# Usage: ./fetch_assets.sh [rubicon|yosemite|all]   (default: rubicon)
set -e
HERE=$(cd "$(dirname "$0")" && pwd); PKG=$HERE/ros2_ws/src/swerve_sim_env
what=${1:-rubicon}
if [ "$what" = rubicon ] || [ "$what" = all ]; then
  gz fuel download -u https://fuel.gazebosim.org/1.0/OpenRobotics/models/Rubicon/2
  src=$(find ~/.gz/fuel -ipath "*openrobotics/models/rubicon/2/meshes/rubicon.dae" | head -1)
  mkdir -p $PKG/models/roboterrain/rubicon/meshes && cp "$src" $PKG/models/roboterrain/rubicon/meshes/
  echo "rubicon.dae restored"
fi
if [ "$what" = yosemite ] || [ "$what" = all ]; then
  python3 $PKG/scripts/yosemite_real/fetch_yosemite_terrain.py
  # yosemite_core is generated from the full world (no download); fetch rewrites worlds.yaml, so build it after
  python3 $PKG/scripts/yosemite_real/build_yosemite_core.py
  echo "yosemite + yosemite_core ready: ros2 launch swerve_sim_env sim.launch.py world:=yosemite_core"
fi
