# RoboTerrain Nav2 gates: rt_maze, rt_inspection, rt_island (12 Dec)

Status: IN PROGRESS (this file is filled in as the runs finish).

## Setup

- Runner: `planning/run_rt.sh <tag> nav_test.py <maze|inspection|island|rubicon> [x y z yaw]` (new file; a copy of
  run.sh's logic with the RoboTerrain world table; run.sh / harness.sh untouched). World names from the SDFs:
  rt_maze `maze`, rt_inspection `inspect`, rt_island `moon`. Spawn defaults = swerve_sim_env
  `config/roboterrain/worlds.yaml`. Exports PLAN_DOMAIN=43, PART=plan3, GZ_IP=127.0.0.1,
  ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST; writes `results/<tag>.cmd` (the full env of the run) next to `results/<tag>.txt`.
- Domain 43 / partition plan3 only, one sim at a time, through the shared sim_gate.sh (harness.sh).
- Fix needed to run outside domain 88 at all: `planning/common.py` asserted `ROS_DOMAIN_ID == '88'`, so every
  nav_test.py run with harness.sh `PLAN_DOMAIN` != 88 died at import (harness bug: PLAN_DOMAIN was added to
  harness.sh on 12 Dec but common.py was not updated). Now `assert DOM == os.environ.get('PLAN_DOMAIN', '88')` —
  identical behaviour when PLAN_DOMAIN is unset (88). Atomic replace (temp + chmod --reference + mv); backup
  `results/common.py.pre_rtgates`. Processes already running had loaded the old module (no effect on them).
- nav_test.py NOT changed. Mode per world (nav_test.py only uses MODE to pick the stack, nothing else is
  Rubicon-specific: the post/kerb clearance code runs only for MODE flat/edge):
  - rt_maze: `MODE=maze` -> the default (flat) stack: slam_toolbox map + static layer, /scan obstacle layer at full
    range, ToF layer, base nav2_params. Flat floor + 1 m tall walls = what that stack is for.
  - rt_inspection, rt_island: `MODE=rubicon` -> the rough-terrain stack of the Rubicon gate (make_rough_params.py:
    no SLAM, map = odom static TF, /scan only within 1.2 m, ToF layer off, collision monitor on tof_cliff only; the
    terrain_layer grades the D435i elevation map). The REPORT line says `"mode": "rubicon"`; that is the stack name.
- Ideal: `LAUNCH_EXTRA="cascade:=stages odom_tf:=false stability_guard:=true"`, no NAV_ARGS (= the Rubicon
  reference gate gate_rubicon1_b4: base nav2_params, Smac 2D, base BT). GOAL_TIMEOUT=200 sim s, TEST_TIMEOUT=6000.
- Real motor: LAUNCH_EXTRA + `motor_model:=true motor_variant:=jgb37_520_12v_330rpm`; NAV_ARGS per world:
  - rt_maze: `motor_variant:=jgb37_520_12v_330rpm` (plain overlay). Why: the maze floor is flat (0 deg, a 0.5 m slab
    with its top at z = 0) and the walls are 1 m boxes, so no slope limit of either overlay can ever bind. The plain
    overlay keeps the ideal gate's planner (Smac 2D), BT and progress checker and only lowers the terrain_layer slope
    / uphill limits (non-binding here), so ideal vs 330 differ ONLY by the motor model -> a clean A/B of the motor on
    a turn-heavy course. The _planner overlay would additionally swap the planner (SlopeLatticePlanner), the BT
    (fail-fast 0.25 m / 8 s progress checker), the critics (slope critic + PathAngleCritic); none of that has any
    terrain to act on in a flat maze, so it would only confound the comparison.
  - rt_inspection, rt_island: `motor_variant:=jgb37_520_12v_330rpm_planner` (direction-aware switchback planner).
    Why: both have legs whose fall-line grade exceeds the motor's 2.0 (cruise) / 2.5 (climb at 0.1 m/s) deg uphill
    limit (inspection site 3-10 deg around the marker field; island shores 4-6 deg), where the plain overlay makes
    every uphill cell > 2.5 deg lethal for an isotropic Smac 2D plan (no switchbacks) — the failure mode the planner
    overlay was built to fix on Rubicon (slope_limits/README.md "planner (12 Dec)").
