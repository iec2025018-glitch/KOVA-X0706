#!/bin/bash
# waits OUTSIDE the shared sim_gate lock (so it never blocks others), then takes the gate with a need that fits
B=$HOME/swerve_metrics/masqiller_tests/objects
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
end=$((SECONDS+3000)); calm=0
while [ $calm -lt 6 ]; do
  [ $SECONDS -gt $end ] && { echo "gave up waiting"; exit 2; }
  if [ $(pgrep -cx gz-sim-main) -lt 2 ] && [ $(free -m | awk '/^Mem:/{print $7}') -ge 5800 ]; then calm=$((calm+1)); else calm=0; fi
  sleep 15
done
SIM_GATE_RESERVE_MB=2000 $HOME/swerve_metrics/masqiller_tests/sim_gate.sh 3500 2 || exit 1
EXTRA_RES=$HOME/masqiller_models/fuel_test DOM=131 PART=objrec TAG=objrec SENSORS=true LAUNCH_EXTRA="object_safety:=true" timeout 900 $HOME/swerve_metrics/masqiller_tests/harness_yos.sh $B/objects.sdf masqiller_test 0 0 0.15 0 $B/drive.py > $B/run.log 2>&1
echo "exit $?"; tail -n 25 $B/run.log; grep -iE 'object_safety|Traceback|detector' $HOME/swerve_metrics/masqiller_tests/logs/spawn_objrec.log | head -n 12
