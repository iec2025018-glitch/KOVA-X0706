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
| a4 | rosdep check | SKIP | `rosdep` is not installed on this machine (no sudo) | Run it on the WSL2 machine |
| a5 | Portability: absolute paths | **FAIL** | Every generated terrain_motor_*_{planner,dir,critic}.yaml and terrain_motor_ideal_planner.yaml has `default_nav_to_pose_bt_xml: /home/asus_kash/ros2_ws/src/...` | motor_slope_limits.py --write-v2 writes absolute paths. Breaks on any other user or clone (WSL2?) |
| u1 | Unit tests not wired into colcon test | WARN | reconfig (test_stuck_escape 8, test_mission_bt_progress 4, test_reconfig_core = script), perception test_geometry (colcon: "NO TESTS RAN", rc 5), calibration offline scripts: colcon never runs them. All pass when run directly on the live src (22:25) | Add pytest/ament hooks, or a runner script |
| r1 | Offline regress tier (22:10) | EXPECTED, 13 FAIL | default_variant jgb37 -> gm37_555 (pinned); arc_085/095 fraction 0.967/0.51 -> 1.0; xacro mass 14.96 -> 15.68 kg (+4 motor-mass links), v2_electronics 15.38 -> 16.1; v1_matches_masqiller_urdf False (the static masqiller.urdf of 11 Dec, stability_guard mimic only) | Motor switch (agent 46). Re-accept the baselines with a note (pinned checks need user OK) |
| m1 | Nav runs load the 555 overlay | **FAIL** | start_demo.sh yosemite branch: `NV="slam:=false"` overwrites `NV="motor_variant:=$MV"`, so the Yosemite Nav2 demo runs on the base nav2_params limits. planning/nav_test.py, nav/nav_test.py, rt_diag.py and yosgate_probe pass motor_variant only through NAV_ARGS. The maze branch is OK | start_demo.sh (NV="$NV slam:=false"); nav.launch.py has no default |
| m2 | safety/test_board_mode.py on the 555 | **FAIL** (15/42) | Pinned 520: 42/42 OK. MM_VARIANT=gm37_555pm_12v_250rpm_enc MM_DRIVE_MOTOR=555: 15 fail; see the m2 notes below | Some failures are fixture constants, some are real behaviour (H, B, G) |
| m3 | Tip/lean tables vs URDF (mass) | PASS, with a note | TipModel is built at runtime from /robot_description (stability_guard and reconfig_policy), so it follows the URDF. Offline: 520 14.957 kg, 555 15.677 kg, 555+electronics 16.307 kg; tip angles change <= 1.05 deg (the 555 is ~1 deg MORE stable, lower CoG). **Mismatch:** spawn_masqiller does not set electronics, so the sim robot is 15.68 kg while the 555 nav/slope overlays assume 16.307 kg | Decide which mass the demo/paper uses (MASQILLER_ELECTRONICS) |
| m4 | grip_presets.yaml wheel_normal_force | WARN | 36.7 N = 14.96 kg; 16.31 kg -> 40.0 N (9 % low, WheelSlip constant normal force) | Motor/mass switch follow-up |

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
