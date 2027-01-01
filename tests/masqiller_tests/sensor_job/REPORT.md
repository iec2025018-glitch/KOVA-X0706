# Sensor check, mounts and vibration, 31 Dec 2026

Tags: **[sim]** measured in Gazebo, **[model]** my offline / added vibration model (estimate), **[CAD]** from the meshes,
**[datasheet]**, **[est]** estimate. Nothing here is from real hardware.

## 1. Are the readings genuine? [sim] (`result_20261231.txt`, noise options off)
| Sensor | Checked against true geometry | Result |
|---|---|---|
| LiDAR | every ray | matched rays 0.2 mm mean error, 9.9 mm noise; 56.6 % hit the robot itself; about 5 % off (edges) |
| Depth image / cloud | pixels / points | 99.96-100 % / 100 % |
| Colour camera | object colour at the expected pixel | 99.9 % |
| Rear camera | same | 99.8 % |
| Obstacle ToF x4 | nearest point in cone | within 4 mm, except floor / ramp at a shallow angle: 32-43 mm short (renderer) |
| Cliff ToF x4 | flat, ramp, **new: over a 250 mm drop** | within 0.2 mm; over the drop front sensors read 0.475 m against 0.204 m on flat |
| IMU a/b/c | gravity, spin | follow the robot; declared offsets and noise |
| Encoders / odometry | against true motion | distance +0.4 %, heading within 0.2 deg; exact (no tick steps) |

LiDAR without a mount: removing `lidar_link` removes the sensor from the model (`result_lidar_mount.txt`).

LiDAR against the L2: range 0.05-30 m, 63,900 points/s, 96 deg vertical match the [datasheet] figures used in
`sensor_noise.yaml`; noise 10 mm is better than the "<= 2 cm" accuracy (`sensor_noise:=datasheet` uses 20 mm).
Not modelled: reflectivity, sunlight, glass, the non-repeating scan pattern, motion distortion.

## 2. Mounts (`result_mounts.txt`) [CAD]
The sim fixes every sensor rigidly, so nothing falls off, but these have **no bracket in the CAD**:

| Sensor | Gap | Proposed fix |
|---|---|---|
| L2 | 103 mm above the chassis | aluminium tube 20 x 1.5 mm, natural frequency about 280 Hz [est]; the same in printed PLA is about 58 Hz, on top of the motor's 57 Hz [est] |
| IMU plate | 32 mm | standoffs with soft grommets (section 4) |
| Camera yoke / cradle | 9 / 38 mm | stiff bracket |
| Rear camera | 30 mm | small bracket |
| Cliff ToF | 31-56 mm | bracket from the arm |

Obstacle ToFs sit on the lift guide blocks: fine. Camera sees no robot part. **Positions not changed.**
**Coverage hole:** the cliff sensors look only forward and back, so a drop is not seen while driving sideways.
Fix (not done): 4 more VL53L1X looking sideways, one per wheel.

## 3. Noise and vibration per sensor
| Sensor | Noise in the default sim | Vibration effect [model] |
|---|---|---|
| IMUs | a/b/c yes; `/imu/data` (used by navigation) none | **large** |
| LiDAR | 10 mm | about 1 cm at 10 m (medium, 0.75 m/s); 0.3 mm at 0.3 m/s |
| Colour / rear camera | none / slight | blur 1.1 px at 10 ms, 0.34 px at 3 ms (0.75 m/s) |
| Depth camera | none (datasheet option) | not shaken in the model (global shutter) |
| ToF | none (datasheet option) | about 1 mm at 1 m, negligible |
| Encoders | none | none |

Vibration is **opt-in** and leaves the normal topics alone:
`ros2 launch <swerve_sim_env>/launch/vibration.launch.py level:=low|medium|high mount_fn:=0 filter:=false`
Shaken copies are on `<topic>/vib`, filtered IMU on `<topic>/vib/filtered_vib`. Sources: drive motors (19:1
[datasheet] ratio, 10-tooth pinion [est]), moving steppers (200 steps/rev [datasheet]), road grain. **All amplitudes
are estimates**; the chip filter corners (145 / 47 Hz) are BMI088 values from memory, to be checked.
Navigation does not read the `/vib` topics, so drives are unchanged; driving with vibration is untested.

## 4. Fixes and how much they help [model] (IMU accel rms at 0.75 m/s, medium: 0.64 m/s2)
| Fix | Reduction |
|---|---|
| Soft mount 12 Hz, damping 0.15 (1.7 mm sag) | 66 % (77 % with low-pass) |
| Soft mount 8 Hz (3.9 mm sag) | 85 % (90 %) |
| Soft mount 20-40 Hz | **worse, +50 %**: resonates with ground shaking |
| Low-pass 20 Hz (in `vib_filter.py`, opt-in, about 11 ms delay) | 33 % |
| Motor notch, motor part alone | removes it; little gain on the total because road shaking dominates |
| Three IMUs | **0 %** for vibration: same plate, same shaking |

Recommend: 10-12 Hz grommet mount plus the low-pass; not below about 6 Hz (suspension bounces near 4 Hz [est]).
Cameras: 3 ms exposure. Motors: balanced, soft grommets, firm LiDAR and camera brackets.
Replay of recorded sim data at 0.3 m/s (`result_replay.txt`): gyro spread 0.053 -> 0.038 rad/s with the low-pass
(includes the robot's real motion).

## 5. Three IMUs
Frames in the model match the mounts (A straight, B turned 90 deg, C axes swapped) [sim].
**Bug fixed:** `imu_fusion.py` produced output only when IMU A sent a message. With A dead: 50 fused messages in 3 s
(the first moments) before, 1758 after (`result_imu_fail.txt`, fake IMU messages); its self-test passes.
  (1 Jan: the "50 before" count was not saved and depends on the message rate; an independent rerun gave 17 before, 4333 after. The fix holds; do not quote the counts.)
Still open: if any IMU is dead **at start-up** the fusion (using TF) never starts. B and C samples may be 30 ms old.
Navigation reads the separate ideal `/imu/data`; the fused `/imu/data_fused` is used only in the realistic profile.
Two sources of different quality with similar names: pick one before the real robot.
