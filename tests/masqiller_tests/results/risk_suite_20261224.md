# Masqiller risk suite, 24/25 Dec 2026 (test lead)

Harness: `~/swerve_metrics/masqiller_tests/risk_suite/`. It holds `rs_run.sh` (a headless mirror of start_demo.sh, reconf branches),
`rs_mon.py` (observer + fault injection), `rs_analyze.py` (verdicts), `frozen_pre/` (21:14 snapshot of the reconf stack)
and `runs/<tag>/`, whose summary.json, mon.csv, mem.csv and logs are small.
Domains 50-55, partitions test5x_<tag>, every sim through sim_gate.sh.

Status legend: PASS, FAIL (needs a code fix), EXPECTED (a deliberate change needs a baseline update), WARN, SKIP, PENDING.

| # | Test | Result | Evidence | Suspected cause / owner |
|---|---|---|---|---|
| a1 | Clean checkout build (GitHub HEAD c57d740 = origin/main, fresh ws, only /opt/ros/lyrical, MemoryMax=3G) | **FAIL** | swerve_sim_env: `install(DIRECTORY models/yosemite_real)` (cmake/yosemite_real.cmake:3) but the dir is gitignored, so colcon aborts the remaining packages | Make the install conditional (`if(EXISTS ...)`) or require `fetch_assets.sh yosemite` in the README |
| a2 | same | **FAIL** | masqiller_calibration CMakeLists.txt:8 installs `config`, an empty dir locally that git does not store | Add config/.gitkeep or drop it from install() |
| a3 | same, with stand-ins for a1/a2 | PASS | 17/17 packages built in 82 s; `colcon test` 72 tests, 0 failures, 1 skipped | - |
| a1b | Clean checkout re-run after the fixes (GitHub 7a19950, autosync 22:25, NO stand-ins) | PASS | 17/17 built in 219 s (MemoryMax=3G); colcon test 72 tests, 0 failures (perception still "no tests", see u1); temp ws deleted | 1a/1b fixed by main |
| a4 | rosdep check | SKIP | `rosdep` is not installed on this machine (no sudo) | Run it on the WSL2 machine |
| a5 | Portability: absolute paths | **FAIL** | Every generated terrain_motor_*_{planner,dir,critic}.yaml and terrain_motor_ideal_planner.yaml has `default_nav_to_pose_bt_xml: /home/asus_kash/ros2_ws/src/...` | motor_slope_limits.py --write-v2 writes absolute paths. Breaks on any other user or clone (WSL2?) |
| u1 | Unit tests not wired into colcon test | WARN | reconfig (test_stuck_escape 8, test_mission_bt_progress 4, test_reconfig_core = script), perception test_geometry (colcon: "NO TESTS RAN", rc 5), calibration offline scripts: colcon never runs them. All pass when run directly on the live src (22:25) | perception: setup.py extras_require test pytest (22:44, backup results/perception_setup.py.pre_testwire): colcon test 3/3. reconfig (23:20, backups results/reconfig_{CMakeLists.txt,package.xml}.pre_testwire): ament_add_pytest_test stuck_escape + mission_bt_progress, ament_add_test test_reconfig_core (script); scratch colcon test 18/18. test_rl_obs.py NOT wired (needs ~/swerve_metrics/fastsim/rl + masq_rl venv) |
| r1 | Offline regress tier (22:10) | EXPECTED, 13 FAIL | default_variant jgb37 -> gm37_555 (pinned); arc_085/095 fraction 0.967/0.51 -> 1.0; xacro mass 14.96 -> 15.68 kg (+4 motor-mass links), v2_electronics 15.38 -> 16.1; v1_matches_masqiller_urdf False (the static masqiller.urdf of 11 Dec, stability_guard mimic only) | Motor switch (agent 46). Re-accept the baselines with a note (pinned checks need user OK) |
| m1 | Nav runs load the 555 overlay | **FAIL** | start_demo.sh yosemite branch: `NV="slam:=false"` overwrites `NV="motor_variant:=$MV"`, so the Yosemite Nav2 demo runs on the base nav2_params limits. planning/nav_test.py, nav/nav_test.py, rt_diag.py and yosgate_probe pass motor_variant only through NAV_ARGS. The maze branch is OK | start_demo.sh (NV="$NV slam:=false"); nav.launch.py has no default |
| m2 | safety/test_board_mode.py on the 555 | **FAIL** (15/42) | Pinned 520: 42/42 OK. MM_VARIANT=gm37_555pm_12v_250rpm_enc MM_DRIVE_MOTOR=555: 15 fail; see the m2 notes below | Some failures are fixture constants, some are real behaviour (H, B, G) |
| m3 | Tip/lean tables vs URDF (mass) | PASS, with a note | TipModel is built at runtime from /robot_description (stability_guard and reconfig_policy), so it follows the URDF. Offline: 520 14.957 kg, 555 15.677 kg, 555+electronics 16.307 kg; tip angles change <= 1.05 deg (the 555 is ~1 deg MORE stable, lower CoG). **Mismatch:** spawn_masqiller does not set electronics, so the sim robot is 15.68 kg while the 555 nav/slope overlays assume 16.307 kg | Decide which mass the demo/paper uses (MASQILLER_ELECTRONICS) |
| m4 | grip_presets.yaml wheel_normal_force | WARN | 36.7 N = 14.96 kg; 16.31 kg -> 40.0 N (9 % low, WheelSlip constant normal force) | Motor/mass switch follow-up |
| m5 | Shutdown segfaults / zombies (item 4) | PASS, with a note | f0_base: no leftover or zombie processes after cleanup; trace and mon CSV complete. Lean profile: every rclpy node exits code 1 with an ExternalShutdownException traceback on SIGINT ("process has died" in the launch logs) | fastpy hook (agent 45) could catch it |
| f0 | Frozen-stack baseline, reconf_demo, lean (positive control for the harness) | FAIL, as expected | runs/f0_base: passage 1 narrowed to 350 mm before entry, rocks lift 62 mm, slope widened to 692 mm with an 80 mm lean, margin min 29 deg; then path_blocked at x 20.57 for 110 s (the known passage-2 bug); 4 short impassable blips (< 1 s). RTF 0.54 | Known, frozen 21:14 code |
| f0b | **Parked limit cycle at path_blocked** | **FAIL** | While parked with cmd_vel 0, the width target cycles 250<->500 mm every ~4.5 s; tyre scrub draws 5.5 A per wheel (22 A); SoC -8-9 %/sim-min; pack 10.8 V; the robot creeps (yaw -5 -> -17 deg, y +0.37 m) | Policy (agent 44): no hold/hysteresis on the width target while stopped. Motor/battery consequence (agent 46) |
| f0c | Log spam | WARN | gz_ros_control ERROR "Command ... out of limits: width_left_joint" once per second (323 per 200 sim s): step width commands above the 0.05 m/s rate limit. world.log 252 lines/sim-min, stack.log 214 | Rate-limit the width target in lift_arbiter/policy |
| v1 | Version stamp (R5) | DONE | `~/swerve_metrics/masqiller_tests/version_stamp.sh` (JSON / --short); every run writes version.json; summary.json carries it | - |
| f4 | Failure: one drive motor dead (front_left:free at 50 s), frozen stack, reconf | WARN | runs/f4_wheel_dead: no crash, no wild motion (lateral 0.14 m, yaw rate 0.28 rad/s); a 46 s stall at the slope exit (x 19.2, navigate, width_conflict), then the known passage-2 block. wheel_fault never fires (the demo runs without fault_detector) | Demo config / agent 43: start fault_detector:=true in the exhibition stack? |
| c0 | RTF dependence, OLD code (f0 at RTF 0.54 vs f4 at RTF 0.23, identical up to 50 s) | FAIL (old code) | Arrival at x 6/9/12 m: 15.1/20.8/34.3 s vs 9.8/15.3/22.3 s sim | Wall-time throttle in the pre_simtime elevation_mapper (fixed in live). Paper evidence; live check pending |
| Y1 | **Yosemite combined, live stack + 555, lean** (22:46, killed by the 22:59 OOM reboot) | PARTIAL PASS (leg 1) | runs/Y1_live_lean_oom: leg 1 (24.6 m) with no stall or false stop; logs gap 350 mm before entry; rocks lift 66 mm; bank widened to 644 mm, lean 78 mm, roll 9.4 deg, margin min 33.3 deg; peak motor current 3.45 A (VNH5019 12 A OK); drain 1.23 %/sim-min; RTF 0.26 alone, 0.12 with 2 sims. Return leg: reverse creep at 0.08 m/s (blind_ahead) | The reverse creep is by design (no rear map); a lap takes ~6 sim-min |
| Y3 | Yosemite combined rerun (23:09, after the reboot, gz in a MemoryMax=6500M scope) | PENDING | runs/Y3_live_lean; GUI attach details in ~/swerve_metrics/.yosemite_live | - |
| ops1 | Machine OOM 22:59 (desktop froze, power cycle) | INCIDENT | 4 sims + agents; my Y1 + Y2 (2 Yosemite) were running; available memory read 3-7 GB minutes before. sim_gate now caps 2 sims + a 2.5 GB reserve | Never run 2 Yosemite sims on this laptop; gz now in memory-capped scopes |

## Notes
### m2: test_board_mode.py on the 555 (scratchpad logs board_520.txt / board_555.txt)
- Fixture constants (the expected value is a 520 number): J mass 14.957; K rollback tests expect the 520 to roll back
  at 20/25 deg (the 555 holds); G constant-load steady state (w_exp 0.227 rad/s vs 0: the 555 holds); A standstill hold
  and stop distance (4.7 vs 1.9 mm).
- Probably real behaviour changes, re-derive for the 555:
  - H terminal voltage: the excess over the supply is 103 V (520: 0) in the sweep with gz-like wheel-speed spikes
    (+-300 rad/s). The 555 back-EMF plus the 12 A clamp makes the current infeasible. This is the same class as the
    11 Dec phantom battery load that latched the BMS: risk of a phantom BMS cut on wheel-speed spikes.
  - B I2t trip 1.77 vs 2.0.
  - G wall-preload release peak 3.53 rad/s (> 3.0).
  - D pack sag 10 mV.
- Verdict: a 555 version of the suite is needed before the exhibition, at least for A (E-stop stop distances),
  B (I2t), H (current feasibility) and K (roll-back on slopes), because the exhibition runs the 555.
