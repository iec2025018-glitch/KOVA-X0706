#!/bin/bash
# B4 elevation re-runs (group 2). Same domain 88 / plan1 as queue_prio.sh, so start only after it has exited.
cd $HOME/swerve_metrics/masqiller_tests/planning
while ps -eo args= | grep -qx '/bin/bash \./queue_prio\.sh'; do sleep 30; done
echo "$(date +%T) elev_ditch";  DRIVE="0.2,0,20" EDGE_X=-0.6 PART=plan1 ./run.sh elev_ditch elev_test.py valid -2.0 -13.75 0.12 0
echo "$(date +%T) elev_slopes"; DRIVE="0.2,0,20" EDGE_X=1.0 PART=plan1 ./run.sh elev_slopes elev_test.py valid -2.0 8.75 0.12 0
echo "$(date +%T) elev_climb10b"; DRIVE="0.2,0,13" EDGE_X=1.0 PART=plan1 ./run.sh elev_climb10b elev_test.py valid -1.0 5.0 0.12 0
echo "$(date +%T) elev_steps2"; DRIVE="0.2,0,20" EDGE_X=1.0 PART=plan1 ./run.sh elev_steps2 elev_test.py valid -2.0 -8.75 0.12 0
echo "$(date +%T) ELEV2_DONE"
