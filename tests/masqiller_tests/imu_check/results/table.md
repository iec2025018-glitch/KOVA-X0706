| Metric | Criterion | diagnose |
|---|---|---|
| /imu/data rate (Hz) | 97.0–103.0 | 100.0 ✓ |
| At-rest accel std, flat (m/s², worst axis) | ≤ 0.05 | 0.0000 ✓ |
| At-rest accel std, 10° board (m/s²) | ≤ 0.05 | 0.0017 ✓ |
| At-rest abs(f) error vs g, flat (%) | ≤ 1.0 | 0.00 ✓ |
| Gravity tilt error vs GT, flat (°) | ≤ 0.3 | 0.000 ✓ |
| Gravity tilt error vs GT, 10° board (°) | ≤ 0.3 | 0.000 ✓ |
| Flat stop: mean decel IMU / GT | 0.85–1.15 | 0.39 **FAIL** |
| Flat stop: GT mean decel (m/s²) |  | -0.658 |
| Flat stop: IMU mean decel (m/s²) |  | -0.257 |
| Flat start: mean accel IMU / GT |  | 0.36 |
| 5 Hz accel error RMS, flat drive+stop (m/s²) | ≤ 0.15 | 0.161 **FAIL** |
| 5 Hz accel error RMS, climb incl. board edge (m/s²) | ≤ 0.15 | 0.139 ✓ |
| 5 Hz accel error RMS, descent incl. edge (m/s²) | ≤ 0.15 | 0.152 **FAIL** |
| 5 Hz accel error max, climb (m/s²) |  | 0.507 |
| Cruise raw 100 Hz std x / z (m/s², info) |  | [0.001, 0.000] |
| Gyro bias at rest (rad/s, worst axis) | ≤ 0.002 | 0.00000 ✓ |
| Gyro 5 Hz error RMS, all motion (rad/s) | ≤ 0.03 | 0.0013 ✓ |
| Spin yaw-rate scale error (%) | ≤ 1.0 | 0.00 ✓ |
| Gyro z lag vs GT (ms) | ≤ 20.0 | 0.2 ✓ |
| /imu/data orientation vs GT, max (°) | ≤ 0.1 | 0.001 ✓ |
| /imu/data_filtered roll/pitch err at rest (°) | ≤ 0.5 | 0.008 ✓ |
| /imu/data_filtered roll/pitch err RMS moving (°) | ≤ 1.0 | 0.076 ✓ |
| /imu/data_filtered roll/pitch err max moving (°) | ≤ 2.5 | 0.34 ✓ |
| /imu/data_filtered yaw drift over run (°, info) |  | 0.04 |
| **Criteria failed** | | 3 |
