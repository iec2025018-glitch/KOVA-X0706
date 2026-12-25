#!/bin/bash
N=$HOME/swerve_metrics/masqiller_tests/night25; T=$HOME/swerve_metrics/masqiller_tests; cd $N
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
while [ -d /proc/$1 ]; do sleep 20; done
W=$HOME/ros2_ws/install/swerve_sim_env/share/swerve_sim_env/worlds/validation/validation_courses.sdf
for rep in 1 2 3; do for s in 0:0 5:2.5 10:5.0 15:7.5; do sl=${s%:*}; y=${s#*:}; tag=jam${sl}_$rep
  J=front_left; [ $rep = 2 ] && J=rear_right; [ $rep = 3 ] && J=front_right
  $T/sim_gate.sh 4000 2>>gate.log || continue
  env DOM=97 PART=n25_$tag TAG=n25_$tag SLOPE=$sl JAM=$J LAUNCH_EXTRA="sensors:=false motor_model:=true motor_variant:=gm37_555pm_12v_250rpm_enc fault_injection:=true" SENSORS=false timeout 600 $T/harness_yos.sh $W validation_courses 0 $y 0.12 0 $N/jam.py > $tag.log 2>&1
  echo "$(date +%T) $tag $(grep -h '^REPORT' $tag.log)"; done; done
echo QUEUE_DONE
