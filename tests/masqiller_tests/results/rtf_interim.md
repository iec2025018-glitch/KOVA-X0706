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

## Update 22:57
- Validation v2 (frozen pre-edit stack, first 150 sim s; base vs clock 200 + fastpy): milestone times x=2/5/10/15/20 m
  2.4/8.1/16.9/44.9/62.5 vs 2.4/8.0/16.9/44.7/62.0 s; passage-1 width 350 both; rock lift 62 vs 60 mm; slope width 692 /
  roll 15.6 deg both; min margin 29.0 vs 30.3 deg; both stall at passage 2 (x 20.57 / 20.58). CPU-s/sim-s 22.1 -> 8.5.
  RTF 0.295 vs 0.268: the machine was saturated by other agents (11.3/12 cores busy, load 30-49). Linux autogroup
  gives each setsid session an equal share, so the gz main thread (2.1 CPU-s/sim-s) gets ~0.6 core whatever we save.
- 5-rep equivalence (coordinator R4) queued: vlist_reps.txt (ABBA base/lean), analysis reps.py (pose RMSE time-aligned
  and y(x), event timings, final pose, 95 % t / Welch CIs).
- fastpy hook: also clean SIGINT exit (spin* swallow ExternalShutdownException once the context is down, shutdown()
  idempotent): node scripts exit 0 without traceback (imu_cov_fill / stability_guard exited 130 even without fastpy).
- 2 ms step, robot idle on the demo world: gz main thread 1.65 -> 0.63 CPU-s/sim-s (load differed; re-pair queued);
  KinematicImu no measurable cost; cascade:=false main 1.03 (vs 1.65, but load differed).
- start_demo.sh: PROFILE=lean (clock_throttle + fastpy) and GUI=0, opt-in; backup results/start_demo.sh.pre_rtf.
- Yosemite (user priority): GUI far clip 3000 m -> gui_yosemite_fast.config (100 m, GUI only). Terrain collision is
  2.06 M triangles in 235 meshes; 26 meshes (17 %) lie within 50 m of the demo route: rtf_work/make_yos_fast.py makes
  a copy without the far mesh collisions (visuals kept). d435i renders twice (rgbd + separate colour camera); the colour
  camera is display-only in the reconf demos (drop_sensors ...,d435i_color). All queued for measurement.
- Flags sent to the test lead for the combined Yosemite run: clock_throttle 200 + fast_env.sh only (validated).
- URDF drive_motor default changed 21:55 (+0.18 kg per carrier); runs record provenance.txt (md5s, variant).

## 23:20 HOLD state (coordinator pacing; resume on "go")
- Yosemite lean, measured read-only in the test lead's Y3_live_lean run (clock 200 + fastpy, GUI with gui_yosemite_fast.config, full-collision world, 2 ms, machine at 11.7 busy cores, load ~40):
  RTF 0.246, 13.1 CPU-s/sim-s (gz server 4.91: main thread 2.60, the other threads 2.05 with the sensor render thread at 0.84; python 6.16; gz GUI 1.46; demo_panel 1.54).
  The gz main thread is the Yosemite bottleneck: 5.2 ms CPU per 2 ms step, which caps RTF at ~0.38 even with a dedicated core.
- Harness: demo_bench.sh now uses gate max 2 and runs gz in a systemd-run MemoryMax scope (3G reconf / 6G Yosemite). Backup: results/demo_bench.sh.pre_oomrules.
- Killed by me on HOLD: R4 queue rtf_work/vlist_r4.txt (ABBA q1..q5 base/lean, 555 motor, VAL_SIM 140). It never got a gate slot. To restart: `nohup setsid ./vbatch.sh vlist_r4.txt`.
- elevation_mapper: on_depth already throttles on the image stamp (sim time). on_cloud (line ~421) still uses time.monotonic. Proposal: use Time.from_msg(m.header.stamp) there too (owner agent to edit).
- Next on resume: R4 reps + reps.py note; 2 ms phys_check; Yosemite A/B (crop world yosemite_reconf_fast.sdf, d435i_color drop, GUI clip) on laptop 2 once ~/remote_sim/READY exists; one opt-in "yosemite fast" profile, then send the flags to the test lead.
