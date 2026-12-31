# 48: opt-in vibration model, sensor mount check, IMU failover fix (31 Dec 2026)

| | |
|---|---|
| Changed | `masqiller_description/scripts/imu_fusion.py` (lead unit = first one still sending) |
| Added | `swerve_sim_env/scripts/roboterrain/{vibration_model,vib_filter}.py`, `launch/vibration.launch.py`, `tests/masqiller_tests/sensor_job/` |
| Defaults | unchanged: vibration and filter run only when launched |

**Why:** the sim had no motor vibration; the fused IMU stopped if unit A died.
**Evidence:** `tests/masqiller_tests/sensor_job/REPORT.md`. Vibration amplitudes are estimates, nothing on hardware.
**Roll back:** do not launch the vibration file; for the fusion restore `if i != 0: return`.
