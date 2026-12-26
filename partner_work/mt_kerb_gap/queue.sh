#!/bin/bash
cd "$(dirname "$0")"; export HOME="$PWD/../../dev_kit" OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1; PY=$PWD/../../venv/bin/python
while pgrep -f "gap_test.py --kit" >/dev/null; do sleep 3; done
$PY gap_test.py --kit ../../dev_kit --arms Y,C --h 40,60 --n 100
$PY gap_test.py --kit ../../dev_kit --arms Y_B,Y_C,Y_F,Y_M --h 40 --n 100
$PY gap_test.py --kit ../../dev_kit --arms A,Y --h 40,60 --n 100 --seed 4242
echo MUJOCO DONE
./gz_batch.sh 1 20 "mt 40 servo slab_close" "mt_fixtip 40 servo slab_close" "mt 40 m555 wide" "mt 60 servo slab_close"
