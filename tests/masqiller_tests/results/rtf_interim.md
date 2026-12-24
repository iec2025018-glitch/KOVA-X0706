# RTF work — interim notes (24 Dec 2026, started 20:34)

Work dir: `~/swerve_metrics/masqiller_tests/rtf_work/` (harness `demo_bench.sh`, meter `bench.py`, batches
`batch.sh` / `vbatch.sh`, validation `val_run.sh` + `compare.py`, physics `phys_check.sh`).
New package (opt-in only): `~/ros2_ws/src/masqiller_sim_perf` (clock_throttle, fastpy EventsExecutor, merged_nodes).
Nothing existing was edited.

## Profile (reconf demo world, headless: panel + explain windows offscreen, no RViz / gz GUI)
CPU-seconds per SIM-second, baseline b1_base (machine fully loaded by other agents): 24.2 total
- gz server 4.5 (main thread = physics + systems 2.5; rendering spread over other threads ~1)
- Python 18.7: demo_panel 1.7, reconfig_policy 1.4, terrain_proprioception 1.25, mission_bt 1.1, demo_reconf 1.1,
  elevation_mapper 1.1, explain_window 1.05, motor_model 1.0, guard 0.95, driver 0.95, corner_leveler 0.9,
  lift_actuator 0.8, odometry 0.75, lift_arbiter 0.73, imu_cov_fill 0.72, mimic_follower 0.71; bridges 0.38 + 0.36
- Root cause: gz publishes /clock every physics step (1000 msgs / sim s). Every rclpy node handles each one in the
  pure-Python executor: ~0.6 CPU-s per sim-s per node even for a node with one 20 Hz timer (micro bench: 24 % of a
  core at a 425 Hz clock).

## Changes so far (all opt-in)
1. `clock_throttle` (C++, masqiller_sim_perf): gz /clock -> ROS /clock every 5 ms sim (rate:=200, whole steps).
2. fastpy (`source <share>/masqiller_sim_perf/fastpy/fast_env.sh`): all rclpy node scripts spin on the C++
   EventsExecutor. Shutdown segfault of EventsExecutor at interpreter exit fixed in the hook (drop reference).

| run (reconf, same loaded machine) | RTF  | CPU-s/sim-s | gz  | Python |
|-----------------------------------|------|-------------|-----|--------|
| b1_base                           | 0.147| 24.2        | 4.5 | 18.7   |
| b1_fast (EventsExecutor)          | 0.240| 13.1        | 4.3 | 7.8    |
| b1_both (+ clock 200 Hz)          | 0.292| 8.7         | 3.7 | 4.3    |

## Caveats found
- The live stack (other agents' 21:08-21:10 edits of elevation_mapper / mission_bt / reconfig_core / reconfig_policy)
  stalls in front of passage 1 of the reconf demo (width target stays 450 mm, reasons gap|rough|vegetation).
  Validation therefore runs on a frozen snapshot of the agents' `*.pre_grass` backups (`rtf_work/frozen_pre`).
  That snapshot stalls at passage 2 (x 20.57, path_blocked), so validation compares the first 150 sim s.
- elevation_mapper throttles depth fusion by WALL time (time.monotonic, 6 Hz): above RTF ~0.6 it would fuse fewer
  frames per sim second (map behaviour would depend on sim speed).
- ~/.ros/masqiller_sim/{controllers,bridge}.yaml + masqiller_sim.urdf are shared by every agent's spawn (race).

## Next
validation base vs lean (frozen), 2 ms physics check (lift / step / slope), gz ablations, Yosemite, GUI.
