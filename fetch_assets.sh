#!/bin/bash
# Restores the large assets that are not stored in git (GitHub refuses files over 100 MB).
#  1. Rubicon mesh (Gazebo Fuel "Rubicon" by OpenRobotics, CC-BY-4.0, 188 MB)
#  2. Yosemite 1:1 world assets (rebuilt from public USGS/USDA data, ~1.6 GB, takes a while)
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
fi
