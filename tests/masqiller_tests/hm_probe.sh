#!/bin/bash
# Headless Rubicon world (no robot) + plumb-bob probes, partition 'probe'
source /opt/ros/lyrical/setup.bash
SH=$HOME/ros2_ws/install/swerve_sim_env/share/swerve_sim_env
export GZ_PARTITION=probe GZ_SIM_RESOURCE_PATH=$SH/models/roboterrain
setsid gz sim -r -s $SH/worlds/roboterrain/rt_rubicon.sdf > logs/world_probe.log 2>&1 & W=$!
end=$((SECONDS+300)); until timeout 10 gz service -l 2>/dev/null | grep -q "^/world/challenge/create$" || [ $SECONDS -gt $end ]; do sleep 3; done
echo "world up ${SECONDS}s"
python3 hm_probe.py $SH/models/roboterrain/rubicon/materials/textures/Heightmap.png "$@"

kill -INT -$W; sleep 4; kill -9 -$W 2>/dev/null; echo PROBE_DONE
