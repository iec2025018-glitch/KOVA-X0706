# A8 capture procedure: calibrating sensor_noise.yaml from the real masqiller sensors

The values in `~/ros2_ws/src/swerve_sim_env/config/masqiller_models/sensor_noise.yaml` are datasheet values
(`uncalibrated: datasheet`). Replace them with values from the captures below. Record everything with
`ros2 bag record` (mcap) on the robot's own drivers. Use the same rates, filters and modes as in operation.

## 0. Common rules
- Mount the sensors on the robot as they will be used, but do not move the robot. Put it on a rigid floor with the wheels chocked and the motors unpowered or disabled.
- Let the electronics warm up for 20 min before you record. Write down the ambient temperature at the start and at the end.
- Keep people and fans away from the robot. Do not walk past it. Vibration and air movement show up in the IMU and ToF data.
- Note the firmware and driver settings: IMU ODR / filter bandwidth / range, L2 mode, VL53L1X distance mode + timing budget + ROI, D435i preset and resolution.

## 1. IMU (2-3 h still)
1. Level the robot (within 1-2 deg) so that z is vertical.
2. Record:
   `ros2 bag record -s mcap -o imu_still_$(date +%F) /imu/data`
   Record for at least 2 h, and 3 h if you can. The bias-instability floor and the correlation time need a record about 10x longer than the floor time.
3. Fit:
   `python3 ~/swerve_metrics/masqiller_tests/a8/imu_allan.py imu_still_<date> --topic /imu/data --skip 60 --chip <chip> -o imu_cal.yaml --plot imu_allan.png`
   - Check the plot. The -1/2 slope white-noise region must be visible at short T. If the curve flattens at short T, quantisation or the on-chip filter dominates: raise the ODR or lower the filter.
   - `imu_cal.yaml` uses the same `imu:` format as sensor_noise.yaml. Copy `noise_density`, `bias_instability` and `bias_correlation_time` for gyro and accel into sensor_noise.yaml.
4. Turn-on bias:
   - One power-up gives one sample of the turn-on bias (`measured_turn_on_bias`). Do 5-10 power-cycles of 2 min each, still and level, and record each one.
   - Take the per-axis standard deviation of the means as `turn_on_bias_sigma`. Run `imu_allan.py` on each 2-min file: the means are in `measured_turn_on_bias`.
   - If the driver calibrates the gyro bias at start-up, use the residual after that calibration.
5. Also note:
   - the scale factor: turn the robot 360 deg on a turntable, or lay the IMU on its 6 faces for the accelerometer;
   - g-sensitivity and temperature drift.
   These are not modelled in gz. They are listed in the YAML `not_modelled` field.

## 2. LiDAR L2 and VL53L1X ToF: fixed flat target at 3 distances
- Target: a matte, flat board, at least 1 x 1 m for the L2 and at least 0.3 x 0.3 m for the ToF. Use white (~88 %) and grey (~17-54 %) if you can.
  - Mount it perpendicular to the beam, and measure the distance with a tape or laser meter to within 2 mm.
  - Measure from the sensor's reference plane: the L2 window centre and the VL53L1X cover-glass face.
- Distances:
  - L2: 1 m, 3 m and 8 m.
  - ToF obstacle (long mode): 0.3 m, 1.0 m and 2.5 m.
  - ToF cliff (short mode): 0.15 m, 0.3 m and 0.8 m. Point it at the floor material too: concrete, grass, the platform edge.
- Record 60 s per distance, indoors and outdoors (sunlight decides the VL53L1X range and noise):
  `ros2 bag record -s mcap -o tgt_<sensor>_<dist> /lidar/points /tof/fl_obstacle ...`
- Evaluate per distance d:
  - L2: crop the target points (box around the board). Fit a plane to the time-averaged cloud.
    - range sigma = the standard deviation over time of each ray's range, median over rays (as in `noise_probe.py`);
    - bias = mean range - d.
  - ToF: per frame, take the median of the zone (the real sensor returns one distance).
    - sigma = std over frames;
    - bias = mean - d.
    - Also log the share of frames with a non-zero range status.
- Write to the YAML:
  - `range_sigma`: if sigma changes with d by less than 30 %, use one constant value (gz applies one sigma). Otherwise use the value at the distance that matters most: obstacle 0.5-1.5 m, cliff ~0.2 m. Note the a + b*d fit in a comment.
  - `range_mean`: the bias, if it is the same at all distances (a per-unit offset is better fixed in the driver).
  - Keep the per-unit ToF offsets as a driver calibration (VL53L1X offset calibration), not as sim noise.

## 3. D435i depth (optional, same target)
- Target at 0.5, 1, 2 and 3 m. Record `/camera/depth/image_rect_raw` for 30 s per distance, with the operational preset.
- For each distance, use the central 80 % ROI on the target:
  - temporal sigma per pixel (median), and the RMS plane-fit error;
  - fit sigma(z) = k z^2. Put k in `d435i.depth_sigma_k`, and sigma(1.5 m) in `depth_sigma_native`.

## 4. Latency (optional)
- Measure the delay between a physical event and its message stamp/arrival. For example, drop a board in front of the ToF and log the IMU spike and the ToF step together.
- Use the result as the per-topic delay in `a8/sensor_delay.py`.

## 5. After calibration
- Set `uncalibrated: false` and add the date and bag names next to each value.
- Re-run the sim check with `sensor_noise:=datasheet`. It confirms that gz reproduces the new sigmas:
  `cd ~/swerve_metrics/masqiller_tests && DOM=130 PART=a130 TAG=a8_ds SENSORS=true LAUNCH_EXTRA="sensor_noise:=datasheet" ./harness_w.sh $PWD/a8/a8_wall.sdf masqiller_test -8 -6 0.12 0 a8/noise_probe.py`
  then run `python3 a8/imu_stats.py a8/results/imu_a8_ds.csv`.
