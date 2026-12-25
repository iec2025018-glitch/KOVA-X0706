#!/bin/bash
# ./run.sh <kerb mm> <seed> [steps] [params.json] [slope] [climb|drive]     realistic climb: live camera, motor and battery model
D="$(cd "$(dirname "$0")" && pwd)"; E="$D/../../tools/mm/root/envs/gz"; export GZ_CONFIG_PATH="$E/share/gz" GZ_SIM_SYSTEM_PLUGIN_PATH="$E/lib/gz-sim-10/plugins:$E/lib/gz-sim/plugins" GZ_SIM_PHYSICS_ENGINE_PATH="$E/lib" GZ_PARTITION="c$$" OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 PATH="$E/bin:$PATH"
exec "$E/bin/python" "$D/climb_real.py" "$D/../../dev_kit" "${OUT:-$D/runs}" "$@"
