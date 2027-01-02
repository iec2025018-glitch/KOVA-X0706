# Reasons for change: masqiller sim, 24–25 Dec 2026

This folder explains **why** each code or setting change made during the 24–25 Dec night campaign was made. Each file
covers what failed, the root cause, what changed, the alternatives, the evidence, the risks and how to undo it. It is
written for the project owner and for reviewers who were not there.

- Locally the folder is `~/swerve_metrics/change_reasons/`. `sync_github.sh` copies it to `docs/change_reasons/` in the
  repo (change 18).
- Run IDs (R1…R10, Y1…Y6, Y2b_*, L1, L2, e1, g2, h1–h3, f0/f4) refer to rows in
  `~/swerve_metrics/masqiller_tests/results/risk_suite_20261224.md`, with raw data in
  `~/swerve_metrics/masqiller_tests/risk_suite/runs/<run>/` (`summary.json`, `mon.csv`, `*.analyze.txt`).
- Sources used: the backups `results/*.pre_*` diffed against the live files in `~/ros2_ws/src`, the risk-suite table,
  `PROGRESS_LOG.md` (24–25 Dec), `DEFERRED.md`, the install logs in `risk_suite/runs/`, and the staging folders.
  Where a fact could not be found it says **"not recorded"**. Where a document gives its own engineering reasoning, as
  opposed to what the agents wrote down, it says so ("reasoning for this document").
- Written 25 Dec 04:25–04:45. Staged changes may have moved on after that; check the staging folders. File 31 was written by another agent (RL bridge) into this folder.

## Index

| NN | Date / time (25 Dec unless noted) | Component | What | Why | Status | Evidence run |
|---|---|---|---|---|---|---|
| [01](01_cloud_stamp_throttle.md) | ~00:04 | elevation_mapper `on_cloud` | L2 cloud throttle on the cloud stamp (sim time) | wall-clock throttle made the map depend on RTF | live | c1 (R4 vs R5); no isolated A/B |
| [02](02_vegetation_grass_v1_to_v8.md) | 24 Dec 21:00 → 02:57 (v7); v8 04:22, v9 04:37 | vegetation_layer (+ mapper, reconfig_core hooks) | grass is porous vegetation, not geometry; v1→v7 live, v8 + v9 (rear-camera colour, opt-in) staged | visual-only Gazebo grass read as walls/steps; robot stopped on a flat meadow | v7 live, v8/v9 staged | Y2b_meadow_lean v1…v7g (leg 1 PASS since v6; reverse leg still FAIL) |
| [03](03_lift_compensation.md) | 02:01:22 | elevation_mapper | add the mean lift-joint height to the sensor height | TF ignores the 0–80 mm body lift, so fresh ground read too low and 90 mm rocks became "0.125 m" | live | L1_liftcomp, L2_liftcomp_g2 (before: e1, R4, g2) |
| [04](04_path_clearance_rocks.md) | 02:01:22 | reconfig_core path_clearance | fit the ground plane on the travel side; 2 cm step-layer tolerance | the far-side map patch and 1 cm noise pushed a 90 mm rock over the 0.11 m stop | live | L1, L2, R8/R10 (before: e1, R4) |
| [05](05_cloud_zalign_and_anchor.md) | ≤ 00:24 (z-align), ~02:47 (anchor) | elevation_mapper z-align | align each L2 cloud to the map; refuse offsets > 4 cm | rear map inconsistent (18.5 % lethal); then the L2 followed its own writes, giving a 0.115 m phantom step | live | R8_zanchor_lean (before: R7) |
| [06](06_cloud_zalign_base_gain.md) | 03:10:28 | elevation_mapper | accepted z-align offsets also correct the base z | camera (base z) and L2 (map) wrote up to 4 cm apart: lap-start step | live (kept); deadband staged in v8 | Y6, R9, R10 (before: R8); counter-evidence Y2b_v7z/v7g |
| [07](07_passage_exit_gap_memory.md) | 02:36:11 | reconfig_core + reconfig_policy | gap_memory, blind_width, gap narrowing passes the width gate | reversing out of passage 2 the width went home with the tail inside: wedged 182 s | live | R7, R8, R10 (before: R6) |
| [08](08_gap_in_vegetation_guard.md) | 03:46:57 | reconfig_core `gap_memory` | do not store gaps seen in vegetation | tufts stored as passage walls forced a narrow target on the meadow | live | Y2b_meadow_lean_v7g (confounded with zbase off) (before: v7z) |
| [09](09_shutdown_tracebacks.md) | 02:24:06 | reconfig_policy, stability_guard, imu_cov_fill `main()` | swallow RCLError only after shutdown started; clean destroy | SIGINT tracebacks looked like crashes to the analyzer | live | sd1: L2, h1–h3 (before: R2) |
| [10](10_harness_mapper_params.md) | 03:40 | risk-suite harness | per-run mapper params via `STACK_LAUNCH` / `MAPPER_PARAMS` | test zbase-off without editing live code | live (harness only) | Y2b_meadow_lean_v7g provenance + param check |
| [11](11_yosemite_cropped_world.md) | world 24 Dec 22:53; measured ~04:05 | Yosemite world (sim setting) | drop mesh collisions > 50 m from the lane (209 of 484) | gz main thread caps Yosemite RTF | opt-in, not in the live demo | y1_full 0.424 vs y1_crop 0.465 (n = 1 each) |
| [12](12_mass_electronics_and_wheel_fz.md) | staged 04:06 | spawn launch, slip_odometry, grip_presets | spawn the 16.31 kg robot; `wheel_fz` 40 N | sim robot 15.68 kg vs overlays/models at 16.31 kg (m3, m4) | staged; installed at 07:17 if gates pass | none yet (install-time checks only) |
| [13](13_fault_detector_optin.md) | staged 04:07 | start_demo.sh | `FAULT_DETECTOR=1` opt-in | dead-wheel test f4: wheel_fault never fired | staged; installed at 07:17 if gates pass | none yet |
| [14](14_atomic_world_generation.md) | staged 04:06 | make_yosemite_reconf.py | atomic write + skip unchanged | parallel sim starts could read a half-written world (preventive) | staged; installed at 07:17 if gates pass | install test only |
| [15](15_board_mode_555_and_motor_profiles.md) | staged 04:18–04:29 | safety tests, safety_core / teensy_sim / supervisor | 555 board-mode suite; per-motor I2t/peak limits (assumed) | 520 suite 15/42 FAIL on the 555; 520 limits would trip a normal slope hold | staged; installed at 07:17 if gates pass | m2 (before); after: not recorded |
| [16](16_motor_model_passive_friction_power_bound.md) | staged 04:24 | motor_model.py | friction inside the implicit passive step; battery power ≤ V_pack·\|i\| | BRAKE creep under-predicted (0.18 vs 0.41 rad/s); +103 V infeasible power → phantom BMS risk | staged; installed at 07:17 if gates pass | m2 (before); after: not recorded |
| [17](17_rocks_sigma_stop_test.md) | staged 04:23 | reconfig_core path_clearance | sigma-discount the stop test | 100–105 mm rocks stop on map noise | staged, **after the exhibition** (not 07:17) | offline only |
| [18](18_sync_github_change_reasons.md) | ≤ 04:22 | sync_github.sh | sync this folder (and recordings) to the repo | user asked for the reasons in the repo docs | live | not recorded |
| [19](19_laptop2_show_gui_yosemite_pref.md) | ~01:41 | laptop-2 show_gui.sh | GUI follower prefers Yosemite sims | user wanted to watch Yosemite | inactive (showcase off 02:16) | not recorded |
| [20](20_other_backups_24_25dec.md) | 24 Dec 19:43 → 25 Dec | many | index of the other 24–25 Dec backups with recorded reasons | – | live unless noted | see file |
| [21](21_grass_v8_v9_rear_colour.md) | 25 Dec 04:43 | vegetation_layer / elevation_mapper / spawn | grass v8 memory fixes + v9 rear-camera colour (opt-in) | reverse-leg grass is lidar-only and looks solid | staged | live Y2b_v9 run ~07:45 |
| [22](22_mujoco_false_tip_at_start.md) | 05:01 | fastsim/mujoco tasks_env `_reset` (Yosemite patches) | spawn tilted onto the terrain plane, no penetration, same 1 s braked settle; re-draw a start only if the parked robot already fails the tip test | robot spawned level dropped 0.14–0.35 m onto its uphill wheels and tumbled during the settle: 46 % slope / 11 % side patch starts (final eval 60 % / 17 %) were 'tipped at 0.05 s' for every controller | live (new processes only) | test_yos_spawn 10/10; fastsim/rl/falsetip_fix_20261225.md |
| [23](23_stale_sensor_detection.md) | 25 Dec 06:55 | elevation_mapper (on v9) / reconfig_policy | map stamp = sensor data time; policy stops when map data > map_stale_s 1.0 s old (no_map now caps speed) | F2: frozen camera+lidar+IMU looked fresh, robot drove 5.5 m blind | live 07:24 | test_map_freshness 8/8; F2b: camera silence logged, recovered, 0 false stale stops |
| [24](24_bms_cut_all_actuators.md) | 25 Dec 06:55 | lift_actuator / swerve_driver / mission_bt | BatteryState DEAD -> lifts, steering, width hold, wheels 0; BT safety hold, no recovery | G3: after the BMS cut the lifts rose to 80 mm, width narrowed, BT kept recovering | live 07:24 | test_pack_cut 5/5; G3b: all actuators held 95 s, BT safety hold |
| [25](25_f1_warning_and_mapper_shutdown.md) | 25 Dec 06:55 | elevation_mapper | missing / silent input warnings + fix-09 shutdown pattern | F1: missing depth camera silent; F5: mapper shutdown traceback | live 07:24 | F2b warnings; 0 shutdown tracebacks |
| [31](31_rl_v2_action_split.md) | 04:31 | rl_skill_core `MTObsV2` | add the missing `action_split` (written by the RL-bridge agent, not by this pass) | contract-v2 policies crashed at their first step, so the 04:20 policy trials are invalid as RL results | live | per that file: unit 9/9; Yosemite RL trials from 04:47 |
| [32](32_rl_v2_success_rule_and_runner_shutdown.md) | 05:45 | rl_skill_core `MTObsV2.outcome`, rl_skill_runner | success test = training rule (cross the goal line) + shutdown handler | policy crossed the kerbs but was judged on a 0.10 m point, turned back, timed out | live | steps_*_fix_rec runs |
| [33](33_mujoco_start_fall_margin.md) | before 14:30 | fastsim `tasks_env.py` | `START_FALL_MARGIN = 0.05` | MuJoCo episodes could start already counted as fallen | live | test_yos_spawn ALL PASS |
| [34](34_mission_rl_handover.md) | 18:28 | rl_skill_runner, mission_bt | separate info/warning log calls; per-obstacle recovery cap (4, total 12); blocked-after-RL-success -> RL steps_cross | runner crashed after its first skill (rclpy logger severity), later RL calls got bt_timeout / no_runner_status | live | tests 10/10; steps_handover_fixtip: 0 tracebacks, 2nd RL request served |
| [35](35_obstacle_temporal_confirm.md) | 18:28 | reconfig_policy `ObstacleConfirm`, reconfig_core (change 17 rebased) | stop only if 2 of the last 3 maps agree + sigma-discounted stop test | 100 mm rock (climbable) blocked in 36/60 noisy maps; F3 stuck 173 s on phantom steps | live | offline 100 mm 36 -> 2 of 60; F3_noise_x2_mapfix: 2.7 m -> 7.5 m, still stops (noise x2 beyond the filter) |
| [36](36_camera_blind_speed_cap.md) | 18:28 | elevation_mapper `input_status`, reconfig_policy | 0.08 m/s cap while the depth camera is silent > 2 s | robot drove 5.3 m at full speed blind (F2b) | live | F2b_cam_freeze_mapfix PASS: cap at t 52.3-80.4, 2.3 m blind |
| [37](37_split_l2_bridge_freeze_test.md) | 18:50 | spawn launch `split_l2_bridge` (opt-in), freeze_eval.py, queue_freeze_full.sh | L2 lidar on its own bridge so a full sensor freeze can be injected and scored | stale-map stop never triggered live (L2 kept the map fresh) | live (opt-in) | F2c (see PROGRESS_LOG) |
| [38](38_grass_turnround.md) | 18:50 | vegetation_layer `veg_solid_ok_exempt` | wheel-confirmed grass cells exempt from the hidden-rock rule | return-leg block on a tuft already driven over (lowest-hit tracker crept 0.08 -> 0.17 m) | live | replay path_blocked 17 -> 4 (reverse leg 13 -> 0); Y2b_meadow_v10 |
| [39](39_rl_yaw_bridge.md) | 18:47 | test_rl_bridge_path.py; rl_yosemite_trial.sh `CLASS_MAP` | no bridge bug (160 obs match MuJoCo to 5e-8); opt-in mission_bt class map in the trial harness | RL 'spin' is learned rear-first kerb climbing; harness sent every stuck class to steps_cross | live (test + opt-in) | steps_classmap_fixtip: 2 RL successes; all runs stop at the 40 mm kerb = wheel radius |
| [40](40_slope_cap_yield.md) | 19:35 / 19:40 | reconfig_core `slope_yield()` (opt-in `slope_cap_yield_m`) | side-slope 'lift to 0' cap yields to a clearance lift needed within 1.5 m if the tip model allows | grass return leg: 3 deg slope bins held the lift at 0 until the robot was on the 90 mm rocks | live, OFF by default | grass 1/3 ALL PASS (2/3 finish); combined 1/1; reconf 3/3 |

**Known-good live stack (risk suite, 04:00):** lift comp (03) + rocks plane (04) + z-align/anchor (05) + zbase (06) +
passage exit (07) + v7 vegetation (02) + gap guard (08) + shutdown fix (09). Evidence: R10 ALL PASS, Y6 = Y4 ALL PASS,
L2 ALL PASS, Y5 (DEMO_TURN) ALL PASS, h 3/3. Gap guard 08 was installed after R10 started, so no reconf run covers it.

**Install conflict to resolve before 07:17:** the code-fix bundle (12/15) and grass v9 (02) both replace `spawn_masqiller.launch.py`; each installer checks the current live file, so the second one refuses. Merge them first.

**Open (not fixed by anything here):** Y2b meadow reverse leg (best x 5.31–5.36); rocks margin 20 mm (17 staged);
reconf profile repeatability loose (R5 vs R6: width RMS 27 mm, lift 14.5 mm vs tolerances 25 / 10); load sensitivity
(R9 pause at RTF 0.35); clock_throttle SIGINT segfault; new unit tests not wired into colcon; untested fault/soak/BMS
cases (risk suite "Skipped").

## How changes are made safely

These are the rules the agents followed tonight, as seen in the install scripts (`grassfix/staged_v*/install.sh`,
`codefix_staged/install.sh`) and the logs. The reason for each is given with it.

1. **Backup first, outside the source tree.** Before any live file changes, it is copied with `cp -p` to
   `~/swerve_metrics/masqiller_tests/results/<file>.pre_<tag>` (or `codefix_staged/backup/<path>.pre_codefix`).
   *Why:* `src/` is a colcon symlink install, so a backup inside `src/` could be picked up or installed. `-p` keeps the
   mode and mtime. The backup's mtime is therefore the time of the *previous* edit, not of the backup.
   **Backups are a chain:** `.pre_X` is the file just before change X, so restoring an older `.pre_*` also removes
   every later change. Each file here says when a parameter switch or a hand revert is the better rollback.
2. **Stage, then install atomically.** Fixes are written to a staging folder (`grassfix/staged_vN/`, `codefix_staged/`,
   `final_staged/`, `risk_suite/sdfix/`) and tested offline there. Install = copy to a temp file **in the target
   directory**, `chmod --reference` the old file, then `mv` (rename). *Why:* rename is atomic, so a process that opens the
   file sees the old or the new version, never half of one. `chmod --reference` keeps the exec bit (an earlier temp+mv
   had dropped it).
3. **Refuse if the base moved.** Each install script checks the live file's md5/sha256 against the version it was
   staged against, and stops ("changed since staging: merge by hand") unless forced. *Why:* two agents edit the same
   files (reconfig_core had agents for passage, rocks and grass), and a blind copy would silently undo someone's fix.
4. **Refuse while a sim is starting.** Install scripts refuse if any `gz-sim-main` is younger than 90 s. *Why:* with a
   symlink install, a source edit is live for every *new* process. A stack that is importing during the copy would
   load a mix. Running processes keep the code they loaded.
5. **Gates before "kept".** After install: `py_compile`/`bash -n`, the change's unit tests (e.g. test_passage_exit
   3/3, test_cloud_zalign 4/4), then a live risk-suite run analysed by `rs_analyze.py`. A change is only "kept" after an
   ALL PASS run without confounders. Example: zbase passed Y6 but R9 showed a pause; R9 ran beside another sim at RTF
   0.345, so R10 was run **alone** and only then was zbase kept.
6. **Provenance per run.** Every run writes `version.json` and the src sha into `summary.json` (risk suite v1), so each
   result can be tied to the exact code. Where this failed it was recorded: R3 ran while a vegetation edit was live for
   2 minutes and is marked "not a clean pair partner".
7. **Never edit live code during an RL trial or a measured run.** Installs are queued *between* runs ("install v4 after
   R3", "auto-install after R7", "zbase after Y5"). For a one-run variation the harness passes parameters per process
   instead (change 10). RL training itself runs in fastsim/MuJoCo/GPU and does not load the ROS code. It was never
   paused for a change (user rule: swap by checkpoint resume). The Yosemite RL trial queue does use the live stack: its
   cutoff is 07:15, and the staged code fixes (12–16) install at 07:17, after it (PROGRESS_LOG 04:15).
8. **Opt-in by default for anything behaviour-changing that is not yet validated:** `FAULT_DETECTOR`, the lean profile,
   the Yosemite fast world, DEMO_TURN, RL skills and the driver passthrough are all off by default. Where a staged change
   alters default behaviour, its file says so: 12 (mass +4 %), 16 (passive physics), 17 (`obstacle_noise_k` default 1.0).
9. **Machine safety.** At most 2 Gazebo sims at once, a 2.5 GB memory reserve and gz in MemoryMax scopes (after the 22:59
   OOM). Laptop 2 is not a dedicated test machine: capped load, own folders only, never its owner's files.

## Install log — 25 Dec 2026 07:17–07:18 (after the Yosemite RL trials ended)

| Order | Package | Result | Tests after install |
|---|---|---|---|
| 1 | grass v8 (`grassfix/staged_v8/install.sh`) — entries 02/21 | LIVE 07:17:07 (vegetation_layer 604fe6f2, elevation_mapper 236fb3af). Note: this installer has no `--check` mode, so a `--check` call installed it directly; its md5 guards and backups still ran, and it touches no file of the code fixes, so the order did not matter | covered by the v9 tests below |
| 2 | code fixes (`results/codefix_staged/install.sh`) — entries 12–16 | LIVE ~07:17: 11 files (spawn launch, slip_odometry, grip_presets, start_demo.sh, make_yosemite_reconf.py, test_board_mode_555.py, motor_model.py, safety_core.py, teensy_sim.py, safety_supervisor.py, test_motor_profiles.py). The installer's own test section did not run; the same tests were run by hand | slip_odometry selftest PASS; safety pytest 21/21; board 520 42/42; board 555 48/48; py_compile + bash -n OK |
| 3 | grass v9 (`grassfix/staged_v9/install.sh`) — entry 21 | LIVE 07:18:03 (vegetation_layer 94bbd7f9, elevation_mapper 49114cf4, spawn launch 35385486). Rear-camera colour stays OFF by default (`veg_rear_colour`) | test_rear_colour ALL OK, test_mapper_rear ALL OK; test_cloud_zalign + test_passage_exit + RL skill tests 19/19 |
| — | rocks sigma (entry 17) | NOT installed (never tested live; a plain install would switch it on) | — |
| 41 | [Night check: fork plate switch, fault detector crash](41_night_check_fork_and_detector.md) |

First runs on the installed stack: the combined Yosemite out-and-back (all fixes, correct 16.31 kg mass, cropped world, recorded) and the Y2b meadow run with rear-camera colour ON.
| 42 | [Sensor audit: point cloud frame, camera view angles](42_sensor_audit.md) |
| 43 | [Sensors no longer better than the real ones](43_sensor_realism.md) |
| 44 | [Provisional 555 wheel-speed PI gains](44_wheel_pi_555.md) |
| 45 | [Steering torque check](45_steering_torque_check.md) |
| 46 | [Chassis width sensor](46_width_sensor.md) |
| 47 | [Camera object recognition with pipes and can-pass decision](47_object_recognition.md) |
| 48 | [vibration, mounts, IMU failover](48_vibration_mounts_imu_failover.md) |
| 49 | [Chassis feedback: width correction, leg heights, stuck reports](49_chassis_feedback.md) |
| 50 | [Path planning test in new arenas](50_path_planning_test.md) |
| 51 | [Command tracking: commanded vs achieved, command chain](51_command_tracking.md) |
| 52 | [Stepper datasheet and RL transfer check](52_datasheet_and_rl_transfer.md) |
| 53 | [Width motor force test](53_width_force_limit.md) |
| 54 | [Narrow gap passage (opt-in)](54_narrow_gap_passage.md) |
| 55 | [LiDAR blind sector ahead (opt-in fix) and far goals](55_lidar_blind_sector_and_far_goals.md) |
| 59 | [Brackets, fork clearance, 555 motor mount, wheel support](59_mechanical_brackets_fork_motor.md) |
| 60 | [Motion: 5:1 steering default, one-leg motor profile, 555 protections](60_motion_5to1_oneleg_555.md) |
| 61 | [Sensor noise + vibration profile: two causes fixed, drive still not reliable](61_noise_vibration_profile.md) |
| 62 | [New motor defaults in the sim: 555, DC lifts, 5:1; DC lifts fail the course](62_new_motor_defaults.md) |
| 63 | [Hardware audit fixes](63_hardware_audit_fixes.md) |
| 64 | [Corrections to data and result claims (audit), ditch rerun with a height map](64_audit_data_claims.md) |
| 65 | [Physics audit fixes: fork plate cut, friction, suspension, leveller, current limit](65_physics_audit_fixes.md) |
| 66 | [Side drop sensing and a level camera](66_side_drop_and_level_camera.md) |
| 67 | [Carrier cutter solids: fork plate cut, 555 bore](67_carrier_cutters_cad.md) |
| 70 | [Known code faults: RL start-up scan and odometry frame, stepper lift load, motor-model mass](70_known_faults.md) |
