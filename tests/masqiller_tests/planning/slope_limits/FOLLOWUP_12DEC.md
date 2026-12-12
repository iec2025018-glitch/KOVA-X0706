# Slope-planner follow-up, 12 Dec 2026: why Rubicon gate goals fail, what was fixed

Scope: Rubicon Nav2 gate (10 chained goals from (-8.5,-1.0), `MODE=rubicon`, goal yaw = world north, tolerance
xy 0.07 m / yaw 0.25 rad) with the direction-aware SlopeLatticePlanner overlays. The drive motor is fixed: JGB37-520
12 V 330 rpm (variant `jgb37_520_12v_330rpm`, eta 0.297; `_eta06` = the same motor with gearbox efficiency 0.6). The
motor, its model (`motor_model.py`, `motor_model.yaml`), the swerve driver and every safety limit are unchanged.
All runs of this follow-up: ROS domain 39 / GZ partition plan2, the p4 / p5 launch settings (real and eta06:
`GOAL_TIMEOUT=240 TEST_TIMEOUT=14400`; ideal: `GOAL_TIMEOUT=200 TEST_TIMEOUT=10800`, as planner_resume.sh),
recorded with `nav_trace.py` (section 1).

STATUS: this file is written while the runs go; section 5 is the results table.

## 1. Tools (diagnosis only, no effect on a run)
- `planning/nav_trace.py`: runs `nav_test.py` unchanged plus the recorder `planning/trace_rec.py` (own session, SIGINT
  at the end). Use `./run.sh <tag> nav_trace.py rubicon ...` instead of `nav_test.py`. Output
  `logs/trace_<TAG>.jsonl` (sim time t): `gt` (gz pose, ~1 Hz wall), `ekf` 2 Hz, `cmd` (/cmd_vel_nav) 2 Hz, `plan`
  (/plan <= 1 Hz, every 4th pose, map frame), `motor` 2 Hz (/motor_model/state: `cmd` = motor output, `req` =
  swerve_driver wheel request, w_meas, tau_load, tau_avail, grav, limited, temp_c, rollback; `steer` = measured
  steering angles FL FR RL RR), `cm_goal` (max global-costmap cost within 0.35 m of every goal, 1 Hz), `cells`
  (elevation map, 0.1 m, every 3 s). `req` / `steer` from p6 on (backup `results/trace_rec.py.pre_req`).
- `slope_limits/rubicon_planner_offline.py`: new `--legs 'sx,sy:gx,gy;...'`, `--params k=v,...`, `--overlay` (the
  gate search settings: lattice_reach 4, sample_step 0.025, uphill_weight 2, downhill_weight 1). Backup
  `results/rubicon_planner_offline.py.pre_followup12`.

## 2. Mechanisms found

### A. Combined turn + translation stalls the swerve drive (all variants; worst for the real motor)
The steering joints are limited to +-90 deg (URDF `lower=-1.5708 upper=1.5708`). swerve_driver.py uses, per module, the
one of the two equivalent solutions (angle, +v) / (angle +-180, -v) inside that range, so a module whose travel
direction crosses sideways (90 deg off the body x axis) swings ~140-180 deg to the other end of its range. The common
steer gate (11 Dec) holds EVERY wheel at 0 and freezes the ramp until all modules are within 0.3 rad (after 1.5 s it
falls back to per-module gating, i.e. the modules fight). MPPI (Omni + PathAngleCritic forward preference +
GoalAngleCritic) combines rotation with translation; with the robot not moving its vx sign jitters around 0 while
vy ~0.12 and wz 0.2-0.4 stay, so some module directions sit near sideways and flip every few cycles.
- p4trace (real motor): control samples with a moving command and some module direction within 20 deg of sideways:
  motor output 0 on 87 % (n 210); other combined commands 45 % (n 129); translation only 56 % (n 132, grade stalls).
- live probe during p4trace goal 6 (`scratchpad/live_gate.py`, 45 x 1 s): driver wheel request 0 on 34 of 45
  samples; steering commands slewing end to end (RR 0.01 -> 0.76 -> 1.21 rad, FL -0.97 -> 0.16 -> 1.48 rad) while
  cmd_vel alternated e.g. (0.12, 0.12, 0.25) / (-0.06, 0.12, 0.10).
- p4trace goal 3: a flat 2 m leg (gravity load 0); the robot did not move for 41.7 s; wheels requested 0 most of the
  time, per-module fallback fights (load -0.25..-0.54 N m vs 0.09 available), windings to 75 C. Over goals 7-9 the
  windings reached 119-125 C (max_winding_c 120) with the robot stalled.
- swerve_driver "common steer gate ... per-module gating" warnings: b4 22, ideal p5 83, real p4 21, p4trace 23, eta06
  p4 24 (per sim-second b4 and p5 are similar, ~0.1/s, so this is not what separates b4 from p5).

### B. The real motor cannot spin or back up on most of Rubicon
p6 trace (real motor, goal 1, tilt 5-6 deg): a spin at 0.4 rad/s moved with 0.11 N m per wheel (0.096 available, on
the edge); spin requests of 0.1 rad/s stalled at 0.17-0.18 N m vs 0.10-0.11 available; the BT back-up (-0.10 m/s,
3.4 deg pitch) stalled at 0.12 N m vs 0.095. The motor model keeps a stalled wheel stalled while the request keeps its
direction / steer angle. With hold 2.8 deg along track, on 5-10 deg ground only contour / downhill translations are
reliable: every heading change (forward camera, hairpins, goal yaw) is at or past the motor limit there.

### C. Goal 2 GOAL_OCCUPIED (eta06 p4): transient lidar mark -> FIXED (BT)
eta06 p4 goal 2 aborted 206 after 6 s ("goal and every cell within 0.25 m blocked"). p4trace `cm_goal`: the goal-2
area read 99 from t 18.7 s (robot rolled ~8 deg on goal 1, /scan hits the hillside) until t 32 s (robot level,
then 0-9). failfast_replan aborted 206 at once (only UNKNOWN / NO_VALID_PATH / TIMEOUT got a planner recovery).
Ideal p5 goal 9 and b4 goal 2 also ended 206 after 3-8 s.

### D. Ideal planner 7.5 deg hard uphill limit -> zigzags the ideal robot does not need -> FIXED (ideal overlay)
The base terrain_layer uphill lethal 7.5 deg is a MOTOR proxy (nav2_params: "drive motor ... climbs only ~5-8 deg")
applied to the grade along the robot->cell sightline (averaged over metres). The ideal overlay used it as the
planner's hard limit on every 2.5 cm sample of the 5 cm gradient map. Offline on the Rubicon heightmap (`drv`, ideal
params): goal 4 leg 4.18 m with 7 corners at 7.5 deg vs the straight 3.00 m (max sample 9.3 deg); goal 6 leg 2.95 m
with a hairpin vs straight 1.81 m (13-14.7 deg samples). b4 (Smac 2D) drove exactly those straight legs in 21 s and
6 s. p5: goal 4 took 112 s (4 progress failures at corners), goal 6 wandered 200 s on 2.0-3.5 m zigzags with 4-9
corners and hairpins (robot moved back and forth between map (0.2,0.5) and (2.4,1.8)), goal 7 inherited the bad
start (200 s timeout), goal 8 stalled 0.49 m short, goal 9 206 (C).

## 3. Per-goal diagnosis

### Real motor, p4 (3/10) and p4trace (2/10, same config)
| goal | p4 | p4trace | why |
|---|---|---|---|
| 1 (-8.5,1.5) | S 17.9 | S 10.5 | |
| 2 (-6.5,2.0) | S 26.1 | S 63.6 | p4trace: drifted 1 m downhill while turning, recovered |
| 3 (-6.5,0.0) | S 33.9 | A105 41.7 | p4trace: flat leg, 180 deg heading change + translation -> A (no motion at all) |
| 4 (-9.5,0.0) | A105 35.6 | A105 59.7 | p4: plans 5.7-6.3 m, 97-98 % unseen, moved 0.44 m; p4trace: drove 2 m S (backwards, crabbing), stalled under wz, slid SE into the hollow (-6.2,-1.3), pitch -9 |
| 5 (-10.5,2.0) | A105 48.4 | A105 41.3 | p4: plans 77-84 % unseen (up to 3.1 deg up there), descended into the hollow; then start-position trap |
| 6-10 | A105 x5 | A105 / A104 | all start in or next to the hollow (-6.1..-6.3, -1.1..-1.9); each moved 0.3-1.0 m. A + B: escape needs heading changes and climbs at 2-2.8 deg on 9-10 deg ground. A104 = MPPI "Optimizer fail" (all samples rejected) |

Physically impossible? Not proven: with full knowledge of the heightmap the offline planner finds admissible
routes (<= 2.0 deg up, fallback 2.5) for all 10 legs, and from every stall position of p4 (7.97-24.59 m, with
hairpins). But those routes need heading reversals on 5-10 deg ground, which the real motor cannot do in place (B)
and the MPPI + +-90 deg steering cannot do while moving (A). Rocks are not in the heightmap.
Classification: goals 4-10 = limited by A + B; goals 5-10 additionally caused by the start position (chained).

### eta06, p4 (5/10)
| goal | p4 | why |
|---|---|---|
| 1 | S 10.5 | |
| 2 (-6.5,2.0) | A206 6.0 | C: transient lidar mark -> fixed (BT) |
| 3 | S 30.5 | (started from the goal-2 abort spot) |
| 4 (-9.5,0.0) | A105 97.8 | ended 0.7 m short; progress failures on the last 0.5-0.8 m, plans up 3.4-4.1 deg (limit 4.9): A near the goal (approach + yaw) |
| 5 | S 18.3 | |
| 6 (-11.5,0.5) | A105 53.6 | 1.6 m short; hairpin plans at 4.4-4.8 deg up: A at the hairpins |
| 7 (-11.0,-1.5) | A105 111.6 | started 1.6 m off (chain), 1.0 m short |
| 8 | S 7.8 | |
| 9 (-7.5,-1.0) | A105 78.6 | 0.19 m from the goal on "goal within the start zone: direct" plans; progress checker needs 0.25 m; back-up "Collision Ahead": A at the goal (yaw) |
| 10 | S 32.7 | |

### Ideal planner gate, p5 (5/10) vs b4 (8/10)
b4 = Smac 2D, base BT, no PathAngleCritic. p5 per goal (status, sim s): S10 S12 S11 S112 A140 C202 C202 A129
A3(206) S19; b4: S10 A8(206) S7 S21 A109 S6 S9 S12 S8 S5. Goal 5 fails in both (0.5-0.6 m short).
The regression is goals 4 and 6-9: D (zigzags) for 4 and 6, the chained start for 7-8, C for 9. In the p5 log the
plans of goals 4 and 6 kept the same zigzag shape (6-9 corners, max up 5.3-7.5 deg) while the robot sat at the
corners; I found no sign of plan oscillation. PathAngleCritic turned out to matter as well (ideal p7 below).

### Ideal follow-up runs
- ideal p6 (grip limit + 206 retry + RotationShim once per goal): S11.7 S14.9 A105 146 (goal 3: spin to face south,
  2 m in 6 s, then the 180 deg turn to the north goal yaw by MPPI dithered 0.3 m from the goal for 90 s). Stopped
  after goal 3 (shim rejected).
- ideal p7 (grip limit + 206 retry, PathAngleCritic kept, no shim): S10.3, A105 112.5 (goal 2: stopped 0.2 m short;
  "Path validation failed" and goal-area cost 100 from t 32 s, i.e. marked lethal next to the goal; p5 reached it in
  12 s), S11.3, S89.4 (goal 4: near-straight plans 2.5-3.5 m, 3-5 corners, 8.4-10.4 deg up, i.e. D fixed, but slow),
  A105 139.5 (goal 5: same stop as b4 and p5, ~0.3 m below the goal on 9-10 deg; the goal area itself read 0-40, so
  not a lethal goal), C202 (goal 6: straight 1.5-1.7 m plan at 9 deg, robot wandered 17 m in 200 s; live probe:
  behaviour-server Spin, then MPPI turning while translating with wheel request 0 for ~7 of 12 s = mechanism A).
  Stopped during goal 7. Conclusion: the zigzags were removed, but the PathAngleCritic (not in b4) makes the omni
  MPPI turn while it translates, which stalls the drive (A) also without a motor model. b4 drove goal 6 in 6 s.
- ideal p8 (grip limit + 206 retry + base controller without PathAngleCritic, i.e. b4's controller): S10.1 S24.5
  S8.6 S82.5 (goal 4: stuck ~60 s at (-7.6,-0.12) before it got over) A105 108.9 (goal 5, as everywhere), then goal 6
  stuck: MPPI ~0.03 m/s for > 100 s on a straight 1.75 m plan whose samples reach 11.6 deg up. Cause (new, E): the
  LOCAL costmap MPPI scores against keeps the base terrain_layer uphill term (robot->cell sightline grade, cost from
  4, lethal 7.5; 953 lethal local cells), so the plan that the grip-20 planner now allows runs through cells the
  controller treats as lethal. Smac 2D in b4 planned on a GLOBAL costmap that had the same sightline term, so planner
  and controller agreed. Stopped during goal 6 (rc 130).
  Fix E: `IDEAL_COSTMAP_UPHILL = True` (below). The planner's own per-sample hard limit stays at grip 20 (no zigzags
  from 2.5 cm samples, D), and the costmap sightline term (which averages over metres, like the controller sees it)
  again decides which climbs are lethal, as in b4.
- ideal p9 (grip limit + 206 retry + no PathAngleCritic + IDEAL_COSTMAP_UPHILL = the current ideal overlay):
  9/10, S10.3 S9.2 S8.8 S26.9 A206(2.6) S13.3 S9.2 S9.5 S8.0 S11.9, all goals valid, controller keep-up ok.
  Goal 5 (-10.5,2.0): "goal and every cell within 0.25 m blocked" (206), three tries (the 206 retry ran, the robot
  moved 0.5 m towards it meanwhile), then abort. Cause: the base uphill sightline term (lethal > 7.5 deg robot->cell)
  marks the goal area itself lethal from below; it lies on 9-10 deg ground. Goal 5 failed in EVERY ideal run (b4 A109,
  p5 A140, p7 A139.5, p8 A108.9: all 0.3-0.6 m short where the LOCAL costmap, with the same term, stops MPPI). It is
  the base costmap's motor proxy (7.5 deg along the sightline), not physics or a planner fault: see open items.

## 4. Changes (file, backup, why)
1. `~/ros2_ws/src/masqiller_navigation/config/bt_nav_to_pose_failfast_replan.xml` (backup
   `results/bt_nav_to_pose_failfast_replan.xml.pre_followup12`) and `.../bt_nav_to_pose_replan.xml` (ideal BT,
   backup `results/bt_nav_to_pose_replan.xml.pre_followup12`): the ComputePathToPose recovery also runs for 206
   (`Fallback(WouldAPlannerRecoveryHelp, AreErrorCodesPresent 206)` -> clear the global costmap, plan again). One
   retry: a real obstacle is re-marked and the goal still aborts ~1 s later. Fixes C. AreErrorCodesPresent is a
   Lyrical built-in BT node.
2. `slope_limits/motor_slope_limits.py` (backups `results/motor_slope_limits.py.pre_followup12`, `.pre_shim_v2`,
   `.pre_shim_off`): `IDEAL_UPHILL_GRIP = True`: the ideal overlay's planner uphill hard limit = wheel grip 20 deg
   (as lateral), cost from 7.5 (the old lethal: gentle legs still preferred; uphill_soft_fraction 0.375). Offline all
   10 legs plan as straight as Smac (goal 4 3.00 m, goal 6 1.81 m). Fixes D.
   `--write-ideal-planner` -> `config/terrain_motor_ideal_planner.yaml` (backup
   `results/terrain_motor_ideal_planner.yaml.pre_followup12`). No motor model is spawned in the ideal gate, so this
   is not a safety limit (stability stays: downhill max 22 = fore/aft lethal, costmap tables unchanged).
   `IDEAL_PATH_ANGLE = False`: the ideal overlay no longer adds PathAngleCritic (b4's controller; ideal p7 above).
   `IDEAL_COSTMAP_UPHILL = True`: the ideal overlay no longer overrides the global terrain_layer `uphill_cost` /
   `uphill_lethal` (they were 0 / false), so the base robot->cell uphill term (4 / 7.5 deg, cost 180, lethal) applies
   to the planner's costmap again, the same rule the local costmap applies to MPPI (E, ideal p8). Global
   `slope_free_deg 15` and `unseen_cost 0` stay.
   Backups of the intermediate generator states: `results/motor_slope_limits.py.pre_shim_v2`, `.pre_shim_off`,
   `.pre_ideal_nopathangle`, `.pre_ideal_costmap_uphill`.
3. RotationShimController (spin in place, then MPPI), tried for A, REJECTED and left OFF (`ROTATION_SHIM_ON = False`,
   code kept, opt-in): p6 real (spin on every new path + goal heading by the shim): goal 1 lost: next to the goal a
   replan put the shim's "0.5 m ahead" point on the goal itself, it spun 40 deg the wrong way and stalled (B).
   ideal p6 (spin once per goal, goal yaw by MPPI): goal 3 spun to face south, drove the 2 m leg in 6 s, but the
   north goal yaw then needs a 180 deg turn and MPPI dithered 0.3 m from the goal for 90 s (A105 146 s; p5 11 s).
   Facing the path makes every southward leg end in a 180 deg goal-yaw turn. The real / eta06 `_planner` overlays
   are regenerated identical to their pre-follow-up content (diff empty; backups `results/terrain_motor_*_planner.yaml.pre_followup12`).
4. Tools (section 1).

Not changed: motor model / yaml, swerve_driver, safety limits, critic / planner C++ (no rebuild needed), _dir / _critic
overlays.

### eta06 critic overlay discrepancy (decision)
Generator (critic0fix, 11 Dec): trajectory_point_step 5, min_speed 0.005, downhill_free_deg = re-climbable grade
(eta06: 6.0). Live `terrain_motor_jgb37_520_12v_330rpm_eta06_critic.yaml` is hand-kept older (2, 0.03, 7.5). The
generator values are right for both motors (the loophole logic is motor independent; downhill_free = the grade the
robot can climb back). `terrain_motor_jgb37_520_12v_330rpm_eta06_planner.yaml` already carries the generator values
(verified: regenerating gives an identical file), so the planner gates are consistent. The live eta06 `_critic` file
is left as is (it is the baseline of the b5 eta06 critic gate, 4/10); regenerating with `--v2-suffixes critic` will
update it. Also noted: the generator's `_dir` foreaft_limit for 330rpm is 11.8 vs live 10.6 (hand edit 11 Dec,
downhill max 10.6); out of scope, regenerate deliberately.

## 5. Results (before -> after)
| gate | before | after |
|---|---|---|
| ideal | p5 5/10 (b4 baseline 8/10) | p9 9/10: S10.3 S9.2 S8.8 S26.9 A206 S13.3 S9.2 S9.5 S8.0 S11.9 |
| eta06 | p4 5/10 | p6 (= p4 overlay + BT 206 retry) launched 06:35, not finished when this was written; see results/gate_rubicon1_slope2planner_eta06_p6.txt |
| real | p4 3/10, p4trace 2/10 | not rerun with the final config (overlay identical to p4, only the BT 206 retry differs; p6 shim run rejected) |
Partial ideal runs: p6 (shim) S S A105 stopped; p7 (PathAngle kept) S A105 S S A105 C202 stopped; p8 (no PathAngle, no
costmap uphill) S S S S A105 stuck at goal 6, stopped.
Checks: no C++ changed; test_lattice_planner 14 pass / 1 skip, test_slope_model 10 pass; regress quick 229 PASS / 0
FAIL (run by planner_resume.sh, report regress/reports/20261212_042534.md; it does not use the planner overlays).

## 6. Open items
- Mechanism A (root): swerve_driver +-90 deg steering plus the common steer gate: MPPI vx sign jitter while turning
  swings modules 140-180 deg and the gate zeroes all wheels. Needs a driver-level fix (out of this task's scope).
- Mechanism B: the real JGB37-520 cannot spin in place or back up on 5-6 deg ground (load 0.11-0.18 N m vs 0.10 N m
  per wheel). Goals 4-10 of the real gate need heading reversals there; not proven impossible, not fixed.
- Ideal goal 5 (and the real/eta06 goals near 9-10 deg ground): base costmap uphill sightline lethal 7.5 deg is a motor
  proxy also applied to the ideal robot. Raising it for ideal only would be the next step if wanted (user decision).
- Transient lidar/ToF marks near goals (goal 2): BT 206 retry clears the global costmap once.
- RotationShim kept opt-in (ROTATION_SHIM_ON); eta06 live critic yaml stale vs generator (documented); _dir drift.
