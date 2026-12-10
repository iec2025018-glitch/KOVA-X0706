#!/bin/bash
# prio_all.sh (11 Dec, after the 04:27 reboot killed every queue): relaunch all pre-RL sim work in the user's order.
#  group 1 SLAM + Nav2 | group 2 other studies | group 3 RQ2 / 3-wheel / penetration+RTF / slope ladders, then RL.
# sim_sched.sh gives the turn to the first group with a waiter (backfill: lower groups run alongside when memory allows).
T=$HOME/swerve_metrics/masqiller_tests; R=$HOME/swerve_metrics/research; L=$T/logs/prio; mkdir -p $L
# 05:15: a Wi-Fi drop at ~05:05 broke gz-transport + DDS multicast discovery mid-run (truth pose lost, runs invalid).
# Pin all sims to localhost so they never depend on the network.
export GZ_IP=127.0.0.1 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
go() { local name=$1; shift; (cd "$1" && shift && setsid nohup bash -c "$*" > $L/$name.log 2>&1 < /dev/null &); echo "$(date +%T) launched $name"; }
pgrep -f "^/bin/bash \./sim_sched\.sh" > /dev/null || (cd $T && setsid nohup ./sim_sched.sh >> $T/logs/sim_sched.log 2>&1 < /dev/null &)
sleep 3
# ---- group 1
go planning $T/planning "./queue_prio.sh"
sleep 20
# ---- group 2
go elev2     $T/planning "./queue_elev2.sh"
go timing    $R/timing_model "EVAL_TIMEOUT=3600 ./harness.sh off off > logs/harness_off.log 2>&1; EVAL_TIMEOUT=10800 ./harness.sh full passthrough > logs/harness_full.log 2>&1; echo TIMING_DONE"
go loc       $T/loc 'LAUNCH_EXTRA="cascade:=stages odom_tf:=false sensor_noise:=datasheet sensor_delay:=false motor_model:=true drop_sensors:=tof,camera_rear surface:=asphalt" SCEN="square:1,fig8:1" FRAMES=1 BAG=1 TEST_TIMEOUT=1500 ./harness.sh dev1 $PWD/worlds/loc_arena_asphalt.sdf loc_arena -1.0 0.5 0.12 0.0 loc_run.py > results/dev1.txt 2>&1; ./chain_ramp.sh; echo LOC_DONE'
go soil      $R/terramechanics "./soil_campaign.sh A B C D; echo SOIL_DONE"
go lb        $R/load_balancing/sim "./chain.sh; echo LB_DONE"
go calib     $HOME/ros2_ws/src/masqiller_calibration/test/sim "mkdir -p ~/swerve_metrics/calibration/sessions; bash run_robot.sh all truth_width.yaml ~/swerve_metrics/calibration/sessions/all > ~/swerve_metrics/calibration/logs/run_all.out 2>&1; echo CALIB_DONE rc=\$?"
go encoders  $R/steer_encoders/sim "./run_all.sh; echo ENC_DONE"
go reconfig  $R/reconfig_bt 'TAG=probe1 LAUNCH_EXTRA="motor_model:=true stability_guard:=true cascade:=stages drop_sensors:=camera_rear,lidar,d435i,tof,imu_" ./harness.sh $HOME/ros2_ws/install/swerve_sim_env/share/swerve_sim_env/worlds/validation/validation_courses.sdf validation_courses 0 0 0.12 0 $PWD/probe.py > results/probe1.txt 2>&1; TAG=mix1 TEST_TIMEOUT=6000 LAUNCH_EXTRA="motor_model:=true stability_guard:=true cascade:=stages odom_tf:=false drop_sensors:=camera_rear,lidar,imu_,d435i_color" ./harness2.sh $PWD/worlds/reconfig_mixed.sdf reconfig_mixed 0 0 0.37 0 $PWD/eval_mixed.py > results/mix1.txt 2>&1; echo RECONFIG_DONE'
# fastsim done cleanly 04:37 (FASTSIM_DONE), not re-run: go fastsim   $HOME/swerve_metrics/fastsim "./gz/run_rough.sh; cd lite && python3 rough_compare.py; echo FASTSIM_DONE"
go safety    $T/safety './safety_sim.sh tests -0.6 0.0 0.15 3.14159 "sensors:=false motor_model:=true safety:=true" safety_tests.py > results/run_tests.out 2>&1; ./safety_sim.sh dash -0.6 0 0.15 3.14159 "motor_model:=true safety:=true stability_guard:=true" dashboard_check.py > results/run_dash.out 2>&1; echo SAFETY_DONE'
go regress   $HOME "~/swerve_metrics/masqiller_tests/regress/run_regress.sh quick > ~/swerve_metrics/masqiller_tests/regress/first_quick.out 2>&1; echo REGRESS_DONE"
sleep 5
# ---- group 3
go rq2       $R/rq2_pilot "./run_matrix.sh ideal > logs/matrix_ideal2.txt 2>&1; ./run_matrix2.sh m330 eta06 > logs/matrix_motor.txt 2>&1; echo RQ2_DONE"
go stab101   $T/stab101 "./queue_all.sh > queue_all.log 2>&1; echo STAB101_DONE"
go yos       $T "./yos_queue2.sh > logs/yos_queue2.log 2>&1; echo YOS_DONE"
go slopes    $T "./spin_gate.sh > logs/spin_gate.log 2>&1; ./slope_keepalive.sh > logs/slope_keepalive.log 2>&1; ./slope_gff.sh > logs/slope_gff.log 2>&1; echo SLOPES_DONE"
go sysid     $HOME/swerve_metrics/sysid/sim "./run_all_gz.sh > logs_gz_all.out 2>&1; ./postprocess_gz.sh > postprocess.out 2>&1; echo SYSID_DONE"
go rtf       $T/rtf_opt "EXCL=0 TMO=500 ./prof_batch.sh listDbg.txt > logs/batch_dbg.log 2>&1; while ps -eo args= | grep -q '[y]os_queue2.sh'; do sleep 60; done; HOLD=5400 ./prof_batch.sh listX.txt > logs/batch_X.log 2>&1; echo RTF_DONE"
echo "$(date +%T) all launched"
