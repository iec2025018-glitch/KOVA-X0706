#!/bin/bash
# Planning re-run block 2 (11 Dec 09:50), group-0 priority by name (see rerun/queue_prio.sh). Starts after: 166035 
# - gate_rubicon1_motor: first try never got Nav2 up (bring-up race); nav_test now retries bring-up once.
# - gate_yos_road / _motor: NEW Yosemite geometry gate on the flat asphalt road (agent investigation 09:45): route G
#   crosses a tall-grass/cattail meadow (visual-only meshes the depth camera maps as lethal steps), so G stays as an
#   expected-fail vegetation-perception case and this road route tests navigation geometry. Spawn ground z 4.741
#   (DEM) + 0.35 drop; yaw = first leg -2.013. TEST_TIMEOUT 7200: stock yosemite_core runs at RTF ~0.06.
for p in 166035 ; do while kill -0 $p 2>/dev/null; do sleep 30; done; done
cd $HOME/swerve_metrics/masqiller_tests/planning
export GZ_IP=127.0.0.1 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST GOAL_TIMEOUT=200
R='-8.5,1.5;-6.5,2.0;-6.5,0.0;-9.5,0.0;-10.5,2.0;-11.5,0.5;-11.0,-1.5;-9.0,-2.0;-7.5,-1.0;-8.5,-1.0'
RD='34.4,-33.6;31.8,-37.2;29.0,-40.7;26.5,-44.4;24.5,-48.5;21.7,-51.7;18.9,-55.1'
GL="cascade:=stages odom_tf:=false stability_guard:=true"
done_() { grep -q "^REPORT" results/$1.txt 2>/dev/null && echo "$(date +%T) skip $1 (done)"; }
done_ gate_rubicon1_motor || { echo "$(date +%T) gate_rubicon1_motor (rerun)"; LAUNCH_EXTRA="$GL motor_model:=true" PART=plan1 MODE=rubicon GOALS=$R ./run.sh gate_rubicon1_motor nav_test.py rubicon -8.5 -1.0 4.3 1.5708; }
done_ gate_yos_road || { echo "$(date +%T) gate_yos_road"; TEST_TIMEOUT=7200 LAUNCH_EXTRA="$GL" PART=plan1 MODE=yosemite GOALS=$RD ./run.sh gate_yos_road nav_test.py yosemite 36.2 -29.8 5.09 -2.013; }
done_ gate_yos_road_motor || { echo "$(date +%T) gate_yos_road_motor"; TEST_TIMEOUT=7200 LAUNCH_EXTRA="$GL motor_model:=true" PART=plan1 MODE=yosemite GOALS=$RD ./run.sh gate_yos_road_motor nav_test.py yosemite 36.2 -29.8 5.09 -2.013; }
echo "$(date +%T) RERUN2_DONE"
