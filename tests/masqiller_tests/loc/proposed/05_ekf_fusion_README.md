# Patch 05: fused EKF heading (`05_ekf_fusion.patch`, prepared 11 Dec, NOT applied)

Apply after the current test group, in `~/ros2_ws/src`: `patch -p1 < ~/swerve_metrics/masqiller_tests/loc/proposed/05_ekf_fusion.patch`, then
`colcon build --packages-select masqiller_localization`.
- It applies alone, and on top of imu_check patches 01→02→03→04. Both were checked on a scratch copy; exec bits are kept.
- **Apply 03 with it.** 05 fixes every variant that has lidar. The variants without lidar (`e_slip`, `e_slip_vis`, and production with `fused_sources` without lidar) are fixed only by 03.

## Cause (offline, loc dev1–3 and ramp2/3)

1. **The gyro sets the heading.** The 200 Hz `/imu/data_fused` yaw rate has variance 3e-6. That gives it about 99 % of the vyaw information:
   - gyro: 200/3e-6;
   - LO: 5.5/9e-6;
   - VO: 10/1e-4;
   - slip: 100/2.5e-3.

   The 15-state EKF has no gyro-bias state, and imu_fusion never learns the bias (imu_check SWITCH_PLAN §7). So the heading is the integral of the bias:
   - +0.00402 rad/s × 106 s = 24.4°. Every gyro-fed variant ends at 24.2–24.7° in dev1, dev2 and dev3.
   - ramp3: 68° after 290 s, mostly blocked.
   - Default EKF: `/imu/data` takes a new turn-on bias at every spawn. dev2 drew −0.0035 rad/s (−21°), dev3 drew +0.0164 rad/s (+99°). This is the "regression"; the code did not change.
2. **Re-weighting LO/VO twists cannot fix this.** A velocity from differenced poses, at a jittery 5–10 Hz, loses the telescoping that makes the integrated LO/VO pose good.
   - LO alone, fed to the EKF as twist with the gyro off: 2.68°/10 m. Its own integrated pose: 0.04°/10 m.
   - VO's "14× under-weighted yaw" (NEES) describes its *integrated* yaw. Its per-message rate is not 14× better. Up-weighting the VO yaw rate made the fused EKF worse: 0.043 → 0.049.
3. **The IMU orientation is not involved.** Neither EKF reads `/imu/data_filtered`, and two_d_mode pins roll and pitch, so the −8° pitch has no path into either EKF. Fusing the `/imu/data_filtered` yaw (relative) made the patched EKF worse: dev3 0.011 → 0.019.
4. **The twist Mahalanobis gates cascade.** A slip-only EKF with the gyro off gives 0.231 with its 6σ gate and 0.040 without it. With the gyro in, the gates are harmless; they are left unchanged.

## Fix

- **`ekf_fused.yaml`:** odom1 `/lidar_odom` now fuses **pose x, y, yaw** (absolute, pose gate 5σ) plus vx, vy. It no longer fuses LO vyaw.
  - The gyro only bridges the 180 ms between scans.
  - Slip, VO (twist) and IMU (vyaw) are unchanged, as are Q and all covariances.
- **`localization_sources.yaml`:** `lidar_odom_frame: odom`, so robot_localization needs no transform for the LO pose. Nothing else uses that frame, and LO broadcasts no TF.
- **`lidar_odometry.py`:** new `init_pose_topic` / `init_pose_timeout`. The first keyframe starts from the EKF pose. The default `''` keeps the old behaviour, starting at 0.
- **`fused_localization.py`:** sets `init_pose_topic: /odometry/filtered` in production.

Why the seeding is needed: if LO restarts mid-run at 0, the pose gate holds for only about 20 scans, because P grows while it rejects. The EKF then jumps (replay: 2.1 m/10 m, 86°). With seeding the same case gives 0.011.

**Not changed, and why:**
- **VO pose:** it freezes during tracking losses. In dev2, a VO-yaw anchor gave 13 m/10 m.
- **VO and slip covariances:** no setting helped both dev2 and dev3.

## Offline validation (`ekf05/`)

`ekf_offline.py` is a line-by-line robot_localization 2D EKF, run on the bag inputs. It reproduces the live EKFs to within 0.003 m/10 m and 0.04° (`--validate`; dev1 is synthetic, within 0.007). "+03" means patch 03 emulated: the boot-rest gyro mean, +0.0037 rad/s, is removed.

drift10 m/10 m (yaw_end °), window SEG:main / ALL:

| run | best single source | fused now | +03 | +05 | +03+05 |
|---|---|---|---|---|---|
| dev3 | LO 0.011 (−0.01) | 0.322 (24.2) | 0.041 (2.1) | 0.011 (0.01) | **0.011** (0.00) |
| dev2 | LO 0.006 (0.02) | 0.342 (24.5) | 0.026 (1.7) | 0.007 (0.04) | **0.007** (0.05) |
| dev1 (synthetic gyro; slip+LO) | LO 0.013 (0.05) | 0.343 (24.4) | 0.015 (0.4) | 0.013 (0.04) | **0.014** (0.04) |
| ramp3 (3.2 m, blocked) | VO 0.033 / LO 0.091 | 1.259 (67.5) | 0.122 (4.6) | 0.090 (0.03) | **0.090** (0.02) |
| ramp2 | LO 0.106 | 0.596 (60.0) | 0.124 (3.4) | 0.102 (0.00) | **0.102** (−0.01) |

Robustness (`robustness.py`; dev3/dev2, +03+05):

| case | drift10 m/10 m |
|---|---|
| 2 × 10 s LO outages + 30 % scan loss | 0.015 / 0.007 |
| seeded LO restart | 0.011 / 0.009 |
| persistent 3° LO mis-registration (followed; never seen in any run) | 0.087 / 0.088 |

Without lidar, the result depends on 03: dev3 `e_slip_vis` goes 0.323 → 0.042. The default EKF with 03 goes 1.34 → 0.009 (dev3).

Reproduce: `source /opt/ros/lyrical/setup.bash; cd ekf05; python3 -B extract_bag.py <tag>; python3 -B ekf_offline.py <tag> --validate --compare; python3 -B robustness.py <tag>`.

## Sim re-runs that validate it (after the bundle is applied)

1. **`dev4`:** the `dev3` line of `chain_rerun3.sh` unchanged (asphalt, square:1 + fig8:1, datasheet noise, Fast DDS profile, BAG=1). Pass if:
   - `FUSED` and `slip+LO` drift10 ≤ LO alone + 0.003;
   - |yaw_end| < 0.5°;
   - `e_slip` / `slip+VO` < 0.06 (03).
2. **`ramp4`:** the `ramp3` line unchanged (sand ramp:2). Pass if `FUSED` yaw_end < 1° and drift10 < 0.15.
3. **One production-mode launch** (`localization.launch.py localization_mode:=fused`). The eval stack does not exercise the seeding path. Check:
   - the log line `lidar_odometry: start pose from /odometry/filtered`;
   - `/odometry/filtered` stays within 2 cm of the `/lidar_odom` pose.
4. Then `ekf_offline.py dev4 --validate` must still match live. `regress` `vc.ekf.*` (default EKF) is not affected by 05.
