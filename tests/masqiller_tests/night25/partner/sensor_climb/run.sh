#!/bin/bash
# ./run.sh <kerb mm> <robots> <seed> [steps] [params.json] [tag]     sensor-only climb in MuJoCo (needs ../../dev_kit and ../../venv, see HOW_TO_RUN)
D="$(cd "$(dirname "$0")" && pwd)"; export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1; exec "$D/../../venv/bin/python" "$D/climb_mujoco.py" "$D/../../dev_kit" "$D/results" "$@"
