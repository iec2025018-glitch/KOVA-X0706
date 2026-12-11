#!/bin/bash
# after run_all.sh: clean re-run of the A_ideal kerb scenario (the first one overlapped B_open on domain 106; now 27)
cd $HOME/swerve_metrics/research/steer_encoders/sim
until grep -q RUN_ALL_DONE results/run_all.log; do sleep 20; done
PRE_SETTLE=4.0 ./harness.sh A_kerb enc_test.py kerb > results/A_kerb.txt 2>&1; echo "$(date +%T) A_kerb: $(tail -1 results/A_kerb.txt)"
echo RUN2_DONE
