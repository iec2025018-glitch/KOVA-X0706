#!/bin/bash
# run_noise.sh <run_name> <clean|real> [T_SIM]   one reconf-course run, ROS domain 75, map snapshots in runs/<name>_maps.
# real  = datasheet sensor noise + 3-IMU fusion + vibration (VIB, default medium) + MAPPER_PARAMS / RECONF_PARAMS
# clean = both off (default drive stack of 25 Dec, for the regression)
H=$(cd "$(dirname "$0")" && pwd); RS=$HOME/swerve_metrics/masqiller_tests/risk_suite; N=$1
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export FASTDDS_DEFAULT_PROFILES_FILE=$HOME/ros2_ws/install/swerve_sim_env/share/swerve_sim_env/config/dds/fastdds_large_data.xml
# 31 Dec root cause: the demo's spawn args drop imu_a/b/c (speed), so the 3-IMU fusion never got data and every
# consumer ran with roll = pitch = 0. Real runs keep the three IMUs (same demo args otherwise).
XA_3IMU=$(awk -v k="  reconf)" 'index($0,k)==1{f=1;next} f&&/XA="/{match($0,/XA="[^"]*"/); print substr($0,RSTART+4,RLENGTH-5); exit}' $RS/../planning/demo/start_demo.sh | sed 's/imu_a,imu_b,imu_c,//')
# real profile: side slopes at 0.14 m/s (the policy default; the demo yaml raises it to 0.35) - with noisy attitude the
# leveller + 0.35 m/s on the twisted ramp slewed the rover (N2, N4). REAL_RECONF overrides.
REAL_RECONF=${REAL_RECONF:-'{"slope_cap_yield_m": 1.5, "v_side_lean": 0.14}'}; T_DEF=200
if [ $2 = real ]; then T_DEF=260; [ -n "$RECONF_PARAMS" ] || RECONF_PARAMS=$REAL_RECONF
  case "$XA_3IMU" in *imu_a*|"") echo "could not build spawn args with the 3 IMUs: '$XA_3IMU'"; exit 3;; esac
  MAPPER_PARAMS=${MAPPER_PARAMS:-'{"height_median": 5}'}; export MAPPER_PARAMS   # 5 x 5 median: noise makes no phantom obstacles
  E=(MASQ_SENSOR_NOISE=datasheet VIB=${VIB:-medium} SPAWN_EXTRA="imu_filter:=false attitude_source:=filtered" STACK_LAUNCH=$H/realistic_stack.launch.py
     XA_OVERRIDE="$XA_3IMU")
else
  E=(MASQ_SENSOR_NOISE=off STACK_LAUNCH=$RS/stack_yield.launch.py)
fi
source /opt/ros/lyrical/setup.bash; source ~/ros2_ws/install/setup.bash
rm -rf $RS/runs/${N}_maps
ROS_DOMAIN_ID=75 GZ_PARTITION=rs_noise_rec setsid python3 $H/maprec.py $RS/runs/${N}_maps ${MAPWIN:-13 18 1.0} > $RS/runs/${N}_maprec.log 2>&1 &
M=$!
cd $RS
env "${E[@]}" RECONF_PARAMS="${RECONF_PARAMS:-{\"slope_cap_yield_m\": 1.5\}}" PROFILE=lean LEGS=2 T_SIM=${3:-$T_DEF} T_WALL=2400 \
  MEM_MIN=${MEM_MIN:-4000} MAXSIMS=2 REMOTE_SLOT=1 ROS_DOMAIN_ID=75 GZ_PARTITION=rs_noise ./rs_run.sh $N reconf > runs/$N.out 2>&1
kill $M 2>/dev/null
[ $2 = real ] && { grep -q 'mounting from TF' runs/$N/stack.log || echo "INVALID RUN: imu_fusion never got the 3 IMUs"; }
tail -n 1 runs/$N/analysis.txt
