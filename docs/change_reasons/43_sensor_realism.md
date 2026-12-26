# 43. Sensors no longer better than the real ones (26 Dec)

Why: follow-up to the sensor audit (42); the user asked to fix what was wrong.

| Change | Reason |
|---|---|
| `spawn_masqiller.launch.py`: new `imu_orientation` (default `estimated`); gz message goes to `/imu/data_raw`, `imu_complementary.py` publishes `/imu/data` and `/imu/data_filtered` | gz orientation is the true attitude; a real board only estimates it. Fixed at the source so every reader gets it |
| `imu_complementary.py`: `also_topic` parameter | one filter serves both topic names |
| `sensor_noise` default `datasheet` (env `MASQ_SENSOR_NOISE`) | noise-free sensors gave optimistic results |
| LiDAR 10 -> 5.55 Hz | the L2 scans at 5.55 Hz and gives 64 000 points/s |
| IMU A/B/C: `enable_orientation false` | BMI088 has no orientation output |
| `run_regress.sh`: exports noise off and truth attitude | keep old baselines comparable |

Backups: `tests/masqiller_tests/sensor_audit/*.pre2`. Results recorded before 26 Dec 22:50 used the old settings.

**27 Dec 00:55: defaults put back** to `sensor_noise:=off`, `imu_orientation:=truth` (both remain as options). With them on, no long drive finished out and back; the user objected to the change.
