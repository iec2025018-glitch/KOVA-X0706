# 20: Index of the other 24–25 Dec backups (changes without their own file)

There are many smaller changes from the 24 Dec evening (agents started at 20:31, PROGRESS_LOG). This table lists every
`*.pre_*` backup from 24–25 Dec that files 01–19 do not cover. It gives the size of each change and its **recorded**
reason, with the source. "Not recorded" means no reason was found in PROGRESS_LOG.md, the risk suite table, other
results notes or the change's own code comments.

- All backups are in `~/swerve_metrics/masqiller_tests/results/` unless a path is given.
- The time is the **file's mtime at backup** (`cp -p`), which is the time of the *previous* edit, not the install time.
- "+a/−b" is the diff to the next backup of the same file, or to the live file if it is the last one.
- All of these changes are **live** unless the row says otherwise. Every reconf/Yosemite run from R1 onward ran with
  them (R10, Y6, Y5, L2 and h1–h3 ALL PASS on the stack that includes them).

## Demo, live view and sim speed (24 Dec ~19:45–20:05)
| Backup | Time | Change | Recorded reason (source) |
|---|---|---|---|
| `demo_panel.py.pre_flaws`, `demo_reconf.py.pre_flaws`, `rec_true.py.pre_flaws`, `start_demo.sh.pre_flaws` | 19:54 | +14/−6, +72/−7, +17/−2, +9/−5 | Live-view demo fixes (PROGRESS_LOG 19:45 describes the live view; the specific "flaws" are not recorded) |
| `win.py.pre_explain` | 19:58 | +3/−1 | not recorded |
| `start_demo.sh.pre_rtf`, `reconf_demo.launch.py.pre_lean` | 20:01 | +9/−3, +1/−1 | `PROFILE=lean` (clock_throttle 200 Hz + EventsExecutor) and `GUI=0`, opt-in (`results/rtf_interim.md`; PROGRESS_LOG 22:01: RTF 0.147 → 0.292 on a loaded machine) |
| `rtf_demo_demo_panel.py`, `rtf_demo_demo_reconf.py`, `rtf_demo_explain_window.py` `.pre_refresh` | 20:01–20:05 | 0, +24/−3, 0 | the rtf_work copies of the demo were refreshed (two are identical to live now) |
| `demo_reconf.py.pre_rear` | 20:05 | +24/−3 | out-and-back laps through mission_bt (code docstring) |
| `make_yosemite_reconf.py.pre_gentlebank` → `.pre_rlbridge` | 20:02 | +6/−6, +18/−3 | bank: PROGRESS_LOG 19:45 open item "bank climb_limited crawl (lower the bank rise…)"; rlbridge: kerb steps behind `YR_STEPS=1`, default world byte-identical (PROGRESS_LOG 00:05) |

## Motor switch to the GM37-555 (24 Dec 21:30–22:39)
| Backup | Time | Change | Recorded reason (source) |
|---|---|---|---|
| `motor_model.yaml.pre_555default`, `start_demo.sh.pre_555default`, `SHOPPING_LIST.md.pre_555default` (live: repo `docs/SHOPPING_LIST.md`) | 21:30, 21:46, 20:23 | +37/−2, +1/−1 | User decision: 555 motor only, datasheet numbers, unbenched (PROGRESS_LOG 21:42 (a), 22:18; `planning/slope_limits/README.md` "555 motor default") |
| `motor_slope_limits.py.pre_555fix`, `terrain_motor_gm37_555pm_12v_250rpm_enc_{planner,dir,critic}.yaml.pre_555fix`, `nav.launch.py.pre_555fix` | 21:53, 22:24 | +8/−4, +3/−3, +2/−2 ×2, +42/−7 | Risk suite **a5**: absolute `/home/...` BT paths; now a launch-time token. nav.launch.py `motor_variant` defaults to auto (PROGRESS_LOG 22:39) |
| `start_demo.sh.pre_nvfix`, `.pre_idealnv` | 21:55, 22:20 | +1/−1 each | Risk suite **m1**: the Yosemite branch overwrote `NV` and dropped the motor overlay; the ideal branch now passes `motor_variant:=none` (PROGRESS_LOG 22:25, 22:39) |

## Inverted Unitree L2 rear lidar (24 Dec 20:41–22:33)
| Backup | Time | Change | Recorded reason (source) |
|---|---|---|---|
| `run_rear.sh.pre_l2inv`, `rear_test.py.pre_l2inv` | 20:41 | +6/−4, +8/−3 | rear-lidar test harness for the mount variants (code comment) |
| `sensors.yaml.pre_l2inv`, `.pre_l2inv2` | 21:05, 22:17 | +8/−4, +4/−1 | inverted L2 sees its own wheels: width-aware self-filter box; mount 0.58 m, FOV −90..+6° (code comments) |
| `gen.py.pre_l2inv`, `masqiller.urdf.xacro.pre_l2inv` | 21:54, 21:55 | +51/−4, +30/−2 | User decision: L2 inverted becomes the sim default (PROGRESS_LOG 21:42 (b), 23:15: lidar_link z 0.4585 on a 100 mm hanger; `lidar:=2d` keeps the RPLIDAR) |
| `elevation_mapper.py.pre_l2inv` | 21:43 | +33/−2 | cloud self-filter for the inverted L2 (code comment) |
| `reconfig_core.py.pre_l2inv` … `.pre_l2inv5` | 21:46–22:33 | +5/−1, +14, +4/−1, +54/−16, +34/−2 | path_clearance floor fit (trimmed LSQ, low percentile), passage walls on both sides → gap logic, the stationary width gate (anti limit cycle, risk suite **f0b**) (PROGRESS_LOG 23:15; code comments) |
| `mission_bt.py.pre_l2inv` | 21:10 | +16 | speed_cap obstacle cap beats the v_attempt floor; before, it reversed at 0.3 m/s and stopped 0.09 m from the box (PROGRESS_LOG 23:15) |
| `start_demo.sh.pre_keepl2` | 22:39 | +3/−3 | `drop_sensors` names `lidar_2d`: the `lidar` prefix had removed the new L2 from every demo (PROGRESS_LOG 23:40; risk suite Y3 note) |

## Policy fix, stuck-wheel heading guard, deadlock (24 Dec 21:10–23:54)
| Backup | Time | Change | Recorded reason (source) |
|---|---|---|---|
| `reconfig_core.py.pre_policyfix`, `reconfig_policy.py.pre_policyfix` | 21:10 | +241/−28, +42/−2 | speed-dependent climb limit from the motor curve, lift memory when blind, width gate, lean-then-go (PROGRESS_LOG 00:18 "policy fix final"; Y3 reverse-leg failure) |
| `reconfig_core.py.pre_vegmin` | 22:20 | +28/−4 | side-slope lean rule (code comment); the specific trigger is not recorded |
| `reconfig_core.py.pre_policyfix_ground`, `mission_bt.py.pre_policyfix_lane` | 22:45, 23:35 | +59/−2, +43/−1 | width-target flicker 236 ↔ 476 mm on the Y2 meadow; `heading_mode=lane` fixes the Y3 52° → 102° yaw (PROGRESS_LOG 00:18; code comments) |
| `mission_bt.py.pre_stuck`, `.pre_stuck2` | 20:39, 22:40 | +73/−1, +3/−2 | coordinated one-wheel escape, opt-in `stuck_escape` (default false) (PROGRESS_LOG 20:31 item 4); stuck2: not recorded |
| `stuck_escape.py.pre_heading`, `test_stuck_escape.py.pre_heading`, `mission_bt.py.pre_heading`, `research/stuck_wheel/sw_trials.py.pre_heading` | 22:43–23:09 | +122/−11, +164/−3, +87/−13, +0/−3 | Y3 spin: the BT's Extract had no heading feedback, 1→49° in 2 s. HeadingGuard (≤ 0.3 rad/s back, trip at +12° or > 20°/s for 0.2 s), side exits only on a known lane ≥ 0.86 m; 23/23 tests (PROGRESS_LOG 23:38) |
| `mission_bt.py.pre_deadlock`, `reconfig_core.py.pre_deadlock` | 23:44, 23:54 | +2/−1, +32/−4 | R1 lap-2 slope deadlock: speed cap 0 at a healthy margin. `config_stalled` surfaces a long zero cap to the BT (PROGRESS_LOG 23:58; diff comment "slope deadlock fix"). Verified: R2/R3/L2 passed the side slope |
| `research/stuck_wheel/worlds/stuck_wheel.sdf.pre_p80` | 22:43 | – | not recorded (the stuck-wheel matrix has a P80 pit row, PROGRESS_LOG 03:30) |

## RL → Gazebo bridge (24 Dec 20:44–23:42), code only, opt-in
| Backup | Time | Change | Recorded reason (source) |
|---|---|---|---|
| `CMakeLists.txt.pre_rlbridge` (= `masqiller_reconfig/CMakeLists.txt`) | 20:44 | installs `rl_skill_runner.py`, `rl_skill_core.py` | RL bridge (PROGRESS_LOG 23:54) |
| `swerve_driver.py.pre_rlbridge`, `mission_bt.py.pre_rlbridge`, `.pre_rlskills` | 22:46, 23:42 | +93, 0, +113/−1 | driver module passthrough (opt-in, 0.2 s watchdog), BT RLSkill (`rl_skills:=false` = identical tree); 7 + 7 tests (PROGRESS_LOG 23:54) |
| `rl_skill_runner.py.pre_v2`, `.pre_passthrough`, `rl_skill_core.py.pre_v2`, `test_rl_obs.py.pre_v2` | 22:47–23:22 | +31/−5, +7/−17, +102/−2, +87 | POLICY_CONTRACT v2 (160 observations, all deployable) (PROGRESS_LOG 23:25) |
| `rl_envs.py.pre_heldout` (fastsim) | 20:46 | +45/−7 | held-out motor evaluation for paper R1 (PROGRESS_LOG 23:15) |

## Grass v1–v3 and mapper (see file 02 for the story)
| Backup | Time | Change | Recorded reason (source) |
|---|---|---|---|
| `elevation_mapper.py.pre_grass`, `reconfig_core.py.pre_grass`, `reconfig_policy.py.pre_grass`, `mission_bt.py.pre_grass` | 20:36–21:01 | +163/−2, +88, +7, +2/−1 | grass v1 (file 02) |
| `elevation_mapper.py.pre_simtime` | 22:01 | +9/−4 | depth throttle on the image stamp: "the map must not depend on the real-time factor" (code comment); risk suite **c0** |
| `elevation_mapper.py.pre_motorstate` | 22:07 | +24 | per-wheel torque from the motor model for proprioception (code comment; PROGRESS_LOG 23:16 "motor-model torque") |
| `elevation_mapper.py.pre_yos`, `vegetation_layer.py.pre_yos`, `reconfig_core.py.pre_yos`, `replay.py.pre_yos` (`grassfix/offline/replay.py`) | 22:19–23:37 | +8/−3, +93/−9, +19/−2, – | grass v2 (file 02) |
| `vegetation_layer.py.pre_vmem`, `reconfig_core.py.pre_vegdamp` | 23:56, 00:03 | +72/−3, +17 | grass v3 (file 02) |
| `vegetation_layer.py.pre_bodyspread` | 00:22 | 0 (identical to `.pre_v4`) | no lasting change |
| `sim_perf_CMakeLists.txt.pre_yos` | 23:46 | +1/−1 | installs `make_yos_fast.py` (file 11) |

## Harness, infrastructure, test wiring
| Backup | Time | Change | Recorded reason (source) |
|---|---|---|---|
| `reconfig_CMakeLists.txt.pre_testwire`, `reconfig_package.xml.pre_testwire`, `perception_setup.py.pre_testwire` | logged 24 Dec 22:44–23:20 | +9 | Risk suite **u1**: unit tests were not run by `colcon test`. Now: stuck_escape, mission_bt_progress, test_reconfig_core; perception 3/3 (scratch colcon test 18/18). **Not wired:** test_rl_obs, and the new test_cloud_zalign / test_passage_exit |
| `sim_gate.sh.pre_oomcap` (mtime 11 Dec; change logged 24 Dec 23:08), `demo_bench.sh.pre_oomrules` | –, 23:11 | –, +4/−4 | Machine OOM at 22:59: max 2 sims machine-wide, 2.5 GB reserve, gz in MemoryMax scopes (PROGRESS_LOG 23:08; `rtf_interim.md`) |
| `spawn_masqiller.launch.py.pre_wheelspeed`, `.pre_perpartition` | 24 Dec | – | `max_wheel_speed` spawn arg (PROGRESS_LOG 19:45); generated files per GZ_PARTITION, which fixes a race between sims (PROGRESS_LOG 22:01) |
| `rtf_yb1.txt.pre_trim` | 23:44 | −3 | trimmed laptop-2 RTF A/B list (PROGRESS_LOG 00:04) |
| `~/swerve_metrics/bundle/sync_github.sh.pre_bigfiles`, `bundle/KOVA-X0706.git.pre_repair_2334` | 22:51, 23:31 | – | GitHub sync repair: 8 empty objects after the power cycle; skip files > 40 MB; no force push (PROGRESS_LOG 23:36) |
| `bundle/run_remote.sh.pre_11gb` | 00:04 | – | laptop-2 WSL memory 9 → 11 GB with the user's permission (PROGRESS_LOG 00:12) |
| `bundle/PROGRESS_LOG.md.pre_reconfview`, `.pre_rlstart`, `bundle/DEFERRED.md.pre_555` | 19:43–22:18 | – | log/document backups before edits (no code) |
| `risk_suite_20261224.md.pre_final` | 03:59 | 0 | identical to the live table |
