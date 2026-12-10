#!/bin/bash
# soil_campaign.sh: the gated sim runs of SOIL_MODEL.md, one after another (each waits at sim_gate.sh 7500).
#  A  soil model, ideal wheel motors, 2 ms: rest, dp, slope, strip
#  B  soil model + motor_model (JGB37-520 330 rpm + VNH5019): dp (compact, firm, rigid), strip
#  C  soil model, 1 ms world: rest, dp (compact, firm)  -> step-size stability
#  D  soil model OFF (geometry only, rigid contact): rest, strip  -> RQ2 baseline
# Usage: ./soil_campaign.sh [A B C D]
cd "$(dirname "$0")"
Z="soil_model:=true soil_zones:=$PWD/soil_zones.yaml"
for R in ${@:-A B C D}; do
  case $R in
    A) TAG=A TESTS=rest,dp,slope,strip LAUNCH_EXTRA="$Z" ./soil_harness.sh $PWD/soil_test.sdf soil_test -5 -6 0.12 0 soil_tests.py ;;
    B) TAG=B TESTS=dp,strip DP_BEDS=bed_compact,bed_firm,rigid LAUNCH_EXTRA="$Z motor_model:=true" \
         ./soil_harness.sh $PWD/soil_test.sdf soil_test -5 -6 0.12 0 soil_tests.py ;;
    C) TAG=C TESTS=rest,dp DP_BEDS=bed_compact,bed_firm LAUNCH_EXTRA="$Z" \
         ./soil_harness.sh $PWD/soil_test_1ms.sdf soil_test -5 -6 0.12 0 soil_tests.py ;;
    D) TAG=D TESTS=rest,strip ./soil_harness.sh $PWD/soil_test.sdf soil_test -5 -6 0.12 0 soil_tests.py ;;
  esac > logs_run_$R.out 2>&1
  echo "run $R rc=$? $(date +%T)"
done
