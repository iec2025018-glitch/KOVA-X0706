# Motor-limited slope limits for the terrain_layer (11 Dec 2026)

Motor: JGB37-520 12 V 330 rpm, ratio 18.8 (fixed). Script: `motor_slope_limits.py` (reads `motor_model.yaml`;
`--write` regenerates the Nav2 overlays `~/ros2_ws/src/masqiller_navigation/config/terrain_motor_<variant>.yaml`).

## Model (per wheel, gearbox output, 4 wheels share the load equally)
- R = 12 V / 1.2 A = 10.0 ohm, + VNH5019 0.05 = 10.05 ohm; Ko = Kt N = (12 - 0.08*10) / 34.56 rad/s = 0.324 N m/A.
- Drive torque at wheel speed w: tau(w) = Ko eta ((V - Ko w)/R - I0), I0 = 0.08 A (eta 0.297 vendor, 0.6 band).
- Load on an along-track grade theta: (m g r / 4)(sin theta + Crr cos theta) = 1.509 N m x (...), m 15.38 kg, r 0.04 m.
- Thermal (R_th 15 K/W, 120 C max): I_cont = 0.68 A. Stall current 1.17 A heats to 120 C in ~140 s.
- Downhill: reverse-drive braking at standstill Ko (V/R + I0) = 0.38-0.41 N m (no eta in the model's brake path).
  BRAKE/DISABLE board modes hold only friction Ko I0 = 0.026 N m.

## Results (deg of along-track grade)
Design point: V 11.1 V (3S nominal under load), Crr 0.015. Sim point: V 11.8, Crr 0 (Gazebo has ~no rolling loss).

| | eta 0.297 design | eta 0.297 sim | eta 0.6 design | eta 0.6 sim |
|---|---|---|---|---|
| stall torque (N m) | 0.099 | 0.105 | 0.199 | 0.213 |
| hold (w = 0) | 2.9 | 4.0 | 6.7 | 8.1 |
| climb at 0.1 m/s | **2.6** | 3.7 | **6.1** | 7.5 |
| climb at 0.3 m/s | **2.0** | 3.1 | **4.9** | 6.3 |
| thermal continuous | 0.9 | 1.8 | 2.7 | 3.6 |
| downhill hold, drive-brake / BRAKE mode | 15.6 / 1.8 | 15.6 / 1.0 | 15.6 / 1.8 | 15.6 / 1.0 |
| any-heading cap (climb crossed >= 60 deg off fall line) | **5.2** | 7.4 | **12.1** | 14.8 |

Crr 0.03 (packed dirt) lowers the design climb to 1.7 / 5.3. Lateral (side-slope) load needs no motor torque
(wheel rolling direction is level), so sideways the limit is stability (13-30 deg) and grip, not the motor:
along-track grade = atan(tan(slope) cos(angle off the fall line)).

## Validation against sim climbs (slope ladder vx 0.3 m/s, current VNH5019 driver, results_slope_vnh.log)
- eta 0.297 (predicted hold 4.0-4.2, 0.3 m/s 3.1-3.3): 5 deg "slow" 0.12 m/s, 0.43 m (fails), 10+ stall. OK.
- eta 0.6 (predicted hold 8.1-8.5, 0.3 m/s 6.3-6.7): 5 deg success 0.31 m/s; 10 deg 0.05 m/s, 0.34 m (fails); 15 stall. OK
  (the sim reaches ~1 deg beyond the static stall line: effort filter / drive_floor_margin).
- L298N ladder (results_slope330b.log; predicted 3.1 / 6.3): eta 0.297 stalls at 5, eta 0.6 climbs 5, stalls 10. OK.
- Nav2: eta 0.6 Rubicon gate rolled back on ~14 deg (> 8.5); eta 0.297 gate stuck in a 6 deg dip (> 4.2); loc ramp1
  stalled at 10. All above the computed limits. sysid has only synthetic self-tests (no bench motor data yet).

## How the layer uses it (no C++ change)
The layer's uphill term is the grade along the robot->cell line at observation time (not the path's travel
direction; a 2D costmap is isotropic), and cells keep that cost in memory. A slope first seen side-on gets ~0
uphill cost, and descents are never penalised; that is how the planner took the 14 deg slope despite the existing
7.5 deg uphill lethal. The overlay therefore also caps the isotropic slope term:
- `slope_free_deg` = climb at 0.3 m/s; slope lethal = `foreaft_limit_deg` - 2 = any-heading cap (side table kept);
- `uphill_free_deg` / `uphill_full_deg` (lethal) = climb at 0.3 / 0.1 m/s.
Opt-in with `nav.launch.py motor_variant:=<variant>`; the default (no arg) is unchanged. A truly heading-aware
limit (cross a slope sideways, refuse it head-on) needs an MPPI critic on the elevation map, not a costmap layer.

## slope2 (11 Dec ~16:00): direction-aware limits + fail fast (backups: results/*.pre_slope2)
Why: the any-heading cap made 54-62 % of the eta0.297 costmap lethal (goal 1 "in lethal", robot trapped) and
stuck goals took 107-160 sim-s (9-12 min wall at RTF 0.2) to fail.

**Limits along the travel direction** (`motor_slope_limits.py` `limits_v2`; a swerve wheel rolls along the travel
direction, so only that grade loads the motor):
- uphill (motor), speed dependent: hold / climb@0.1 / cruise@0.3 = 2.9 / 2.6 / 2.0 deg (eta 0.297), 6.7 / 6.1 / 4.9 (eta 0.6).
- downhill (braking, same for both eta): free to 7.6 deg (thermal-continuous drive-brake current), forbidden above
  12.0 deg (steepest grade on which drive-brake 0.38 N m still stops at the 0.6 m/s^2 ramp; static hold is 15.6).
  The firmware holds a stopped wheel in velocity mode (drive-brake); the 1.0-1.8 deg BRAKE-mode figure only applies
  to E-stop / watchdog / fault, and then the robot creeps down (shorted-motor braking, ~0.03 m/s at 5 deg,
  ~0.1 m/s at 12 deg).
- lateral (wheel side grip, no motor torque): free to 15, forbidden above 20 deg (loose-ground figure).
- body tip-over (fore/aft vs side by width/lift) stays in the costmap tables (lethal 22 deg at home width).

**Variants** (`--write-v2`; nav `motor_variant:=<variant>_dir|_critic`, spawn keeps `motor_variant:=<variant>`):
- `_critic`: package `masqiller_slope_critic` (new, `~/ros2_ws_bundle/src/masqiller_slope_critic`): MPPI critic
  `MasqillerSlopeCritic` reads `/elevation_map/cells` grad_x/grad_y and scores each sampled trajectory segment
  (along / lateral grade at the midpoint, speed from the segment): forbidden segments add 10000 x share,
  the soft band up to 20. Costmap: no motor cap; local layer drops the uphill term (slope cost from 15 deg),
  global keeps a non-lethal slope + robot->cell uphill cost so Smac 2D prefers level routes.
  Must be built into ~/ros2_ws first (rerun5 step 0), else controller_server fails to configure.
  Tests: 9 unit tests (`test_slope_model`) + pluginlib/lifecycle integration (`test_slope_critic_plugin`), pass.
- `_dir`: param-only, works now: isotropic lethal = climb crossed >= 75 deg off the fall line, capped at the 12 deg
  downhill limit (eta 0.297: 9.9 instead of 5.2; eta 0.6: 12.0, i.e. unchanged), uphill sightline lethal as before.
- both: fail fast: progress checker 0.25 m / 8 s, BT `config/bt_nav_to_pose_failfast.xml` (2 instead of 6
  recoveries; recoveries = clear costmaps, back-up 0.15 m / 4 s; no Spin (always "Collision Ahead") or Wait).
  Stuck goal -> ABORTED 105 in ~50 sim-s (measured old: 107 s = 7 x 15 s). Goal-in-lethal stays an immediate 206.

**Offline check** (`rubicon_offline.py`: Rubicon Heightmap.png, GT z std 5 mm; 0.5 m plane-fit grades; Dijkstra
with 16 headings; rocks not modelled). Legs admissible of 10 (path / straight line):

| | lethal area | eta 0.297 | eta 0.6 |
|---|---|---|---|
| old overlay (5.2 / 12.1 cap) | 77 % / 28 % | 0 (goal 1 lethal, as logged) | 10 |
| `_dir` | 39 % / 29 % | 6 (window 0.35 m) - 10 (0.8 m) | 10 |
| `_critic` | 9 % | 10 (goal 4: 2.7x, goal 6: 3.5x detour) | 10 |

The offline model is optimistic for eta 0.6 (logged goal 4 failed: rocks, viewpoint-dependent uphill memory) and
the global planner is isotropic, so legs that need a switchback/detour may still fail - but now fast.

**eta0.6 goal 6 (14.5 m "drift")**: not slip and not a BMS cut. (1) `path_m` integrates the EKF pose at 20 Hz wall,
so oscillation counts: net displacement was 3.9 m (world -7.08,2.41 -> -3.56,0.82). (2) The goal is 0.43 m higher
(mean 5.1 deg uphill); cells on that slope seen from below got the lethal sightline-uphill cost, descents are never
penalised, and cells the D435 has not seen are free (terrain layer writes nothing, static/scan layers say free).
Smac 2D therefore kept routing around the hill through unseen, downhill terrain; each 1 Hz replan moved the route as
new cells turned lethal (global costmap also cleared once by recovery at ~+415 s, dropping the memory). The robot
followed it 3.5 m east and 0.33 m down into a bowl (median 9 deg, 22 % > 12.1 cap; local layer 888/1749 lethal),
then 53 MPPI soft resets, 4 progress failures, Spin "Collision Ahead", until the 806 s wall timeout (159 sim-s).
Progress was made all along, so no Nav2 checker fired. Fixes: `_critic` removes most of the lethal ring; a real
cure is a terrain-layer cost for unseen cells (C++ change, not done) or a goal time budget (BT TimeExpired is reset
under Inverter/reactive nodes, so it needs a custom node); rerun5 caps goals at 120 sim-s meanwhile.

**Re-validation**: `planning/rerun5/queue_prio.sh` (not started; acceptance criteria A1-A5 in its header).

## Follow-ups to the fix bundle (11 Dec ~16:30; backups: results/*.pre_followup, results/*.pre_mass)
* **`unseen_cost`** (constant `UNSEEN_COST_GLOBAL = 60.0` in motor_slope_limits.py): bundle (h) gives terrain_layer
  cells the D435i has not seen a cost of 60 instead of free in the GLOBAL costmap (Smac 2D travel x1.48 at
  `cost_travel_multiplier` 2: plans prefer seen terrain but can still explore; 0 = off). `--write-v2` now emits it
  into the `_dir` and `_critic` overlays' `global_costmap.terrain_layer` (plus the two header comment lines), so a
  regeneration no longer drops it. The v1 overlays (`--write`) do not get it (the bundle did not add it there).
* **`--out-dir DIR` / `--base-dir DIR`**: write the overlays somewhere else / read `nav2_params.yaml` (the `_critic`
  critic list) from another config dir. Default both = the live `~/ros2_ws/src/masqiller_navigation/config`.
  Check against the bundle without touching the live config:
  `python3 motor_slope_limits.py --write-v2 --mass 15.38 --out-dir /tmp/x --base-dir ~/ros2_ws_bundle/src/masqiller_navigation/config`
  (byte-identical to the bundled `_dir`/`_critic` files except their stale "Hand-added ... does not emit it yet" line).
* **Mass** (`ROBOT_MASS_KG = 15.587`): default `--mass` was 15.38 (electronics with the 2200 mAh pack); the bundle's
  default large 5000 mAh pack makes the robot 15.587 kg. Effect if regenerated: climb@0.1 2.6 -> 2.5 deg (eta 0.297),
  6.1 -> 6.0 (eta 0.6), hold -0.1, downhill free/max 7.6/12.0 -> 7.5/11.8, foreaft caps -0.1..-0.2 deg. The bundled
  overlays still say m 15.38; bundle/followup.patch carries the 15.587 regeneration. `rubicon_offline.py` uses the same
  constant.

## planner (12 Dec): direction-aware (switchback) global planner + critic slow-segment fix (backups: results/*.pre_planner)
Why: Smac 2D plans isotropically (straight up the fall line) and MPPI looks ~0.9 m ahead, so the eta 0.297 critic
gate scored 1/10 (b4fix) although switchback routes exist for every leg.

**Package `~/ros2_ws/src/masqiller_slope_planner`**: Nav2 `nav2_core::GlobalPlanner`
`masqiller_slope_planner::SlopeLatticePlanner` (design notes in `include/masqiller_slope_planner/lattice_planner.hpp`).
- Terrain: `/elevation_map/cells` grad_x/grad_y (as the critic), transformed into the costmap frame and kept in a
  40 m persistent memory (the mapper publishes only an 8 x 8 m robot-centred window). Global costmap cells
  >= 253 (inscribed / lethal) block; non-lethal cost adds `costmap_weight` x cost/252 per m.
- Search: lattice 0.1 m over the start/goal box + 6 m; state = (cell, travel direction); `lattice_reach` 4 = 48
  directions (the steepest non-contour move is 76 deg off the fall line, so a 2 deg limit switchbacks planes up to
  8.2 deg; reach 2 = 16 directions only reaches 4.5 deg). Edge hard limits per sample point (nearest 5 cm cell,
  like the critic's segment midpoint): along-track uphill > `uphill_max_deg`, downhill > `downhill_max_deg`,
  lateral > `lateral_max_deg`. Soft: ramps from `uphill_soft_fraction` x limit / `downhill_free_deg` /
  `lateral_free_deg`, `unseen_cost` per m for unknown terrain, `turn_cost` per rad + `hairpin_cost` per > 90 deg turn.
  Heuristic: exact 2D backward Dijkstra (also detects "no route" before the 3D search). Fallback search at
  `fallback_uphill_max_deg` if the strict limit has no route. Start zone (0.35 m) may break limits (costed), goal
  within `tolerance`. Output: any-angle shortcuts (same hard checks, <= +2 % cost), densified to 0.05 m,
  yaw = travel direction, hysteresis 10 % discount along the previous path for the same goal.
- Plan time (12 cores, 4 threads for edges): Rubicon legs 20-45 ms, a whole 20 x 20 m map ~160 ms (budget 1.5 s).
- A goal within `start_clear_radius` gets a direct segment (no lattice loop near the goal).
- Unseen ground (`unknown_fill_radius`, overlays 1.0 m; 0 = off): before each plan, unknown memory cells with >= 5 %
  seen cells in their 2 x 2 m box take the mean seen gradient (hard limits + grade costs; still the unseen cost). p2:
  from the goal-3 spot the route ran straight up an unseen 9-12 deg slope (82 % of the plan unknown) and every wheel
  stalled (motor_model: tau_load 0.41 > tau_avail 0.07 N m, windings 92-100 C).
- Ground around the robot (`attitude_fill_radius`, overlays 0.8 m; `imu_topic` /imu/data): unseen cells within 0.8 m
  take the plane of the robot's IMU roll / pitch at its map heading (the EKF is two_d_mode, so the start pose is flat),
  before the box fill. p3: with the box fill alone the route from the goal-3 spot (10-11 deg) still left up the unseen
  fall line (the camera faced away; a spin there is beyond the motor).
- Tests: `colcon test --packages-select masqiller_slope_planner` (15 cases: switchback on a too-steep plane with max
  along-track uphill <= limit, flat -> straight, lethal wall / impassable ridge -> failure, goal occupied, start in
  lethal, fallback, unknown terrain, unseen band filled, attitude disc, 20 m timing, hysteresis); `test_slope_planner_plugin` by hand (pluginlib +
  lifecycle + the real overlay file, `OVERLAY=...`); `rubicon_planner_offline.py` (Rubicon heightmap gradients like
  the mapper, all 10 gate legs: 10/10 planned at 2.0 / 2.5 / 4.9 deg).

**Overlays** (`motor_slope_limits.py --write-v2 --v2-suffixes planner`, `--write-ideal-planner`; the default
`--v2-suffixes dir,critic,planner` regenerates all three; `_dir` / `_critic` output unchanged):
- `terrain_motor_<variant>_planner.yaml` = `_critic` + `planner_server.GridBased` = SlopeLatticePlanner with uphill
  = cruise@0.3 (2.0 / 4.9 deg), fallback = climb@0.1 (2.5 / 6.0), downhill free/max and lateral = the critic's;
  `sample_step` 0.025 (0.05 skipped 5 cm cells: a sim plan showed 5.1 deg up), hysteresis 0.1.
  Controller: `PathAngleCritic` (mode 0, weight 4) appended to the critics: the omni MPPI otherwise drove backwards
  / crabbed and the FRONT-only D435i never saw the travel direction (gate p1: plans 100 % unknown, robot stalled).
  BT: `bt_nav_to_pose_failfast_replan.xml` (= failfast with IsGoalNearby proximity 0.5 instead of 4.0, so the plan
  is refreshed at 1 Hz with the terrain seen on the way; p1 goal 1 followed a stale first plan).
  Global costmap terrain_layer: no robot->cell uphill term, slope cost from 15 deg, unseen_cost 0 (the planner
  grades direction-aware and costs unseen terrain itself). NOTE eta06: the generator's critic block (step 5,
  min_speed 0.005, downhill free 6.0) differs from the live hand-kept `..._eta06_critic.yaml` (step 2, 0.03, 7.5).
- `terrain_motor_ideal_planner.yaml` (no motor model): base params + the planner with the base terrain_layer limits
  (uphill 7.5, soft from 4.0, downhill max 22 = fore/aft stability lethal, lateral 15/20); BT
  `bt_nav_to_pose_replan.xml` (Lyrical default replanning BT with proximity 0.5); + PathAngleCritic.
- Use: `nav.launch.py motor_variant:=jgb37_520_12v_330rpm_planner` (spawn keeps `motor_variant:=jgb37_520_12v_330rpm`).

**Critic loophole fixed** (`masqiller_slope_critic` slope_model.cpp evalSegment): segments slower than `min_speed`
are now scored against the HOLD limit (uphill limit at 0 m/s) instead of skipped; `score_slow_segments: false`
restores the old skip; segments shorter than `slow_min_dist` (1 mm) have no direction and are not scored.
Applies to every critic overlay (default on). Tests 10/10 (incl. Model.SlowSegmentsSeeTheHoldLimit).

## 12 Dec follow-up (gate failures, ideal regression): see FOLLOWUP_12DEC.md
Per-goal diagnosis of the real / eta06 / ideal Rubicon planner gates, the trace tooling (`planning/nav_trace.py` +
`planning/trace_rec.py`, `rubicon_planner_offline.py --legs/--params/--overlay`), and the changes: BT 206 retry in
`bt_nav_to_pose_failfast_replan.xml` and `bt_nav_to_pose_replan.xml`; ideal overlay planner uphill = grip 20 (cost from
7.5) via `IDEAL_UPHILL_GRIP`; ideal overlay without PathAngleCritic (`IDEAL_PATH_ANGLE`) and with the base
global uphill sightline term (`IDEAL_COSTMAP_UPHILL`): ideal gate p9 9/10 (b4 8/10, p5 5/10); RotationShimController
tried and left off (`ROTATION_SHIM_ON`). Motor, motor model,
driver and safety limits unchanged.

## 555 motor default (24 Dec 2026; backups: results/*.pre_555default)
The sim motor is now `gm37_555pm_12v_250rpm_enc` (TT Motor GM37-555PM 1:19, datasheet, unbenched; motor_model.yaml).
Its motor-limited grades (hold 89, climb@0.1 70, cruise@0.3 46 deg at 16.307 kg, 11.1 V) are far above grip, so the
generator now caps every overlay grade at `GRIP_MAX_DEG` 20 (= lat_max) and `foreaft_limit_deg` at the base nav2_params
table per lift (`grip_cap()`, `foreaft()`; the JGB37-520 overlays regenerate byte-identical). Those overlays raise the
base uphill 4 / 7.5 deg (a 520 proxy) to grip; the header says so (GRIP CAP line). Regenerate:

    python3 motor_slope_limits.py --variants gm37_555pm_12v_250rpm_enc --mass 16.307 --write --write-v2

(16.307 kg = URDF with electronics:=true + large pack + drive_motor:=555, i.e. +4 x 0.18 kg over 15.587.)
