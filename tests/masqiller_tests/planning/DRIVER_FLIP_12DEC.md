# Swerve driver flip / jitter fix ("mechanism A"), 12 Dec 2026

STATUS: written while the work runs. Sections 4-6 are filled in as results arrive.

Problem (FOLLOWUP_12DEC.md section 2.A): steering joints are limited to +-90 deg; swerve_driver.py picks per module
the equivalent solution (angle, +v) / (angle +-180, -v) inside the range nearest the measured angle. When MPPI's vx
sign jitters while vy ~0.12 and wz 0.2-0.4 stay, module directions cross sideways and modules swing end to end; the
11 Dec common steer gate then holds every wheel at 0 (and the body ramp) until all modules are within 0.3 rad, falling
back to per-module gating (modules fight) after 1.5 s. Gazebo: motor output 0 on 87 % of near-sideways moving
samples (p4trace), windings 119-125 C while stalled.

## 1. Hardware facts (limit not changed)
- The +-90 deg limit is mechanical: `masqiller_bringup/config/hardware.yaml` steer `mech_min/mech_max -1.5708/1.5708`
  ("mechanical stops = URDF limits"), soft limit 0.026 rad (1.5 deg) inside (`limit_margin`, applied by
  `masqiller_hardware/src/masqiller_system.cpp` lines 170-181); `firmware/motor_board/motor_board.ino`: "never across
  the +/-90 deg hard stop"; `teensy_drive/lib/masq_steer_enc/src/stepper_encoder.h`: steering AS5600 "single turn,
  +/-90 deg". URDF `masqiller.urdf.xacro` steer joints lower/upper -1.5708/1.5708. Nothing was changed there.
- Consequence for the fix: a module clamped at the stop is pushed by its tyre's lateral force towards the required
  direction, i.e. further INTO the stop: the stop takes that load (at most the 1.5 deg soft-limit gap is taken from
  the stepper, re-synced by the AS5600).
- swerve_driver.py is the same file on the robot (bringup.launch.py) and in the sim (both install entries are symlinks
  to `masqiller_description/scripts/swerve_driver.py`).

## 2. Standard practice used (sources)
- WPILib `SwerveModuleState.optimize` + cosine compensation: flip the module (angle +180, -speed) when the change
  would exceed 90 deg, then multiply the speed by cos(angle error) so a module only drives the part of its velocity it
  points along. https://docs.wpilib.org/en/stable/docs/software/kinematics-and-odometry/swerve-drive-kinematics.html ,
  C++ source https://github.wpilib.org/allwpilib/docs/release/cpp/_swerve_module_state_8h_source.html ,
  RobotPy docs https://robotpy.readthedocs.io/projects/robotpy/en/stable/wpimath.kinematics/SwerveModuleState.html
- "Do not re-steer when the requested speed is ~0" (anti-jitter): YAGSL `SwerveMath.antiJitter(moduleState,
  lastModuleState, maxSpeed)`: "Perform anti-jitter within modules if the speed requested is too low" (keeps the last
  angle; 1 % of max speed in its source). https://broncbotz.org/YAGSL-Lib/docs/swervelib/math/SwerveMath.html
- Limited-range steering: Liu, Hadzic, Gupta, Arab, "Motion Planning and Control of an Overactuated 4-Wheel Drive with
  Constrained Independent Steering", arXiv:2510.19054 (2025): steering limits (no 360 deg swerve) split the velocity
  space by "discontinuity planes"; crossing one means "temporarily stopping the motion and repositioning the
  wheels" (exactly the common gate) and should be avoided by planning. https://arxiv.org/abs/2510.19054v1
- Hysteresis: no swerve-specific source found; standard Schmitt-trigger practice (switch only past a margin, or after
  the condition persists). The existing driver already had a 0.1 rad (`limit_margin`) version of it.
- Kinematic consistency: the driver's own fault mode (`steer_stuck`, 11 Dec) projects the twist (W-weighted least
  squares) so a module with a fixed heading rolls without side slip; reused for clamped modules (below).

## 3. Design (swerve_driver.py, parameter `steer_hysteresis`, false = old code path, bit-identical)
Measured on the gz command logs (`slope_limits`-style analysis, 2 Hz /cmd_vel_nav of p4trace / ideal p7 / p9): today's
rule flips a module 47-108 times per minute; the required angle at a flip is p25 18-30 deg, median 44-57 deg past
the stop; 40-50 % of flips are undone within 1 s. So hysteresis alone (10-20 deg) would remove only 20-30 % of flips,
and in synthetic MPPI jitter the gate still zeroed the wheels 49 % of the time without flips: the in-range direction
jumps (e.g. RR 25 deg <-> 90 deg on each vx sign change) keep one module 17-25 deg behind its target, just above the
0.3 rad gate. Hence three parts:

(a) `steer_hold_speed` 0.01 m/s: a module slower than this keeps its steering angle; its wheel gets the signed
    projection of its velocity on the current heading (< 0.01 m/s, cosine-compensated). 1.7 % of the 0.6 m/s wheel
    limit (YAGSL: 1 %); 0.25 rad/s at the wheel, below what the JGB37 PI loop resolves usefully.
(b) flip hysteresis: the solution on the module's current side is kept, clamped at the stop, while the required angle
    is at most `flip_margin` 0.70 rad (40 deg) past it; if it stays more than `limit_margin` (0.1 rad) past the stop
    for `flip_persist` 1.0 s, the module flips (old window until the swing is done, so it cannot bounce back).
    `flip_clamp_mode`:
      - `project` (default): the body twist sent to the modules is projected (W = diag(1, 1, L^2), L = 0.277 m,
        pseudo-inverse for several clamped modules) so every clamped module moves exactly along its stop heading. No
        wheel scrubs; the robot does the nearest feasible twist for up to flip_persist and MPPI corrects. Why: a wheel
        with a side-slip angle of a few degrees already saturates its lateral tyre force (~mu Fz ~ 30 N) while one
        JGB37-520 wheel can push ~2.6 N (0.105 N m / 0.04 m): pure cos scaling of the clamped wheel would leave the
        other three motors stalled against it (the 11 Dec "fight", heating).
      - `cos`: the task's literal variant: only the clamped wheel is scaled by max(0, cos(clamp error)).
    Remaining clamp error (several clamped modules, projection residual) is cos-scaled on that wheel; 0 beyond 90 deg.
    A clamp error is NOT a steering error: the common gate only sees |target - measured|, so a clamped module never
    zeroes the other wheels.
(c) `steer_gate_soft` 0.61 rad (35 deg): with the common gate, a largest steering error e in (0.3, 0.61] scales EVERY
    wheel by cos(e) (0.61 - e) / (0.61 - 0.3) instead of 0 (continuous with cos(e) below the gate, 0 at 35 deg); the
    body ramp still waits and the 1.5 s common_gate_timeout / per-module fallback is unchanged. e > 35 deg (a real
    swing, e.g. 30-150 deg at a spin start, the 11 Dec case) = every wheel 0 as before. The 11 Dec guarantee
    "no wheel drives while a module is far off" is kept, with "far" = 35 deg instead of 17 deg; between 17 and
    35 deg all wheels drive at one reduced factor (rigid-body ratios kept).
Safety behaviour kept: hard stop / collision-monitor stop / speed-scale dead man (before any of this), max wheel speed
normalisation, fault-aware mode (projection falls back to `cos` with a failed wheel), rate scaling, width feed-forward
(in the projection constraint), common-gate fallback.
Switches: `steer_hysteresis` (bool, runtime-settable), `steer_hold_speed`, `flip_margin`, `flip_persist`,
`flip_clamp_mode`, `steer_gate_soft`; env `MASQ_DRIVER_STEER_HYSTERESIS=1/0` overrides the built-in default (used for
the A/B gate runs without touching launch files; an explicit parameter wins).

## 4. Offline (fastsim lite)
Port: `fastsim/lite/masq_lite.py` `driver_rev='drvA'` (helpers `_drvA_pick`, `_drvA`; soft gate in `_driver_cg`);
`'common_gate'` (today) and `'legacy'` unchanged and selectable; knobs `hold_speed flip_H flip_T flip_mode gate_soft`
(scalars or per-env (N,1) arrays, defaults = the driver's). Tool: `fastsim/lite/driver_flip_replay.py`
(`--mode main` -> `lite/results/driver_flip_main.md`, `--mode sweep` -> `driver_flip_sweep.md`). Flat ground, open
loop (the gz command stream is replayed, the planner does not react), 50 Hz driver, gz steering servo model
(P 10/s, 3 rad/s), motors `ideal` (gz velocity servo) and `dc330` (JGB37-520 330 rpm, eta 0.297 physical model).
The gz traces' /cmd_vel_nav is decimated to 2 Hz by trace_rec.py (MPPI runs at 10 Hz): the replays see slower
jitter than the robot did, so they understate today's problem. Unit-test equivalence: lite drvA and the ROS node
give identical wheel and steering commands tick by tick (test_lite_port_matches_node).

Metrics over driver ticks with a moving command: zero = all wheel requests 0; zero_side = same with some module
within 20 deg of sideways; swings/min = steering-target jumps > 90 deg; fallback = common-gate fallbacks (the
"per-module gating" warning); lin_eff / yaw_eff = achieved / commanded translation along the command / yaw rate;
I_mot = mean motor current per wheel (dc330).

| stream | motor | driver | zero | zero_side | swings/min | fallback | lin_eff | yaw_eff | I_mot A |
|---|---|---|---|---|---|---|---|---|---|
| gz real p4trace (463 s) | ideal | today | 0.31 | 0.39 | 37.0 | 10 | 0.70 | 0.67 | - |
| | ideal | drvA | 0.11 | 0.08 | 21.8 | 2 | 0.82 | 0.89 | - |
| | dc330 | today | 0.31 | 0.39 | 37.0 | 10 | 0.66 | 0.59 | 0.37 |
| | dc330 | drvA | 0.11 | 0.08 | 21.8 | 2 | 0.80 | 0.85 | 0.34 |
| gz real p6 | ideal | today | 0.19 | 0.40 | 24.6 | 1 | 0.74 | 0.78 | - |
| | ideal | drvA | 0.10 | 0.28 | 13.2 | 0 | 0.78 | 0.77 | - |
| | dc330 | today / drvA | 0.19 / 0.10 | 0.40 / 0.28 | 24.6 / 13.2 | 1 / 0 | 0.71 / 0.77 | 0.76 / 0.72 | 0.28 / 0.27 |
| gz ideal p7 (667 s) | ideal | today | 0.48 | 0.59 | 68.9 | 34 | 0.63 | 0.70 | - |
| | ideal | drvA | 0.25 | 0.22 | 36.3 | 11 | 0.72 | 0.68 | - |
| | dc330 | today / drvA | 0.48 / 0.25 | 0.59 / 0.22 | 68.9 / 36.3 | 34 / 11 | 0.59 / 0.69 | 0.64 / 0.62 | 0.35 / 0.41 |
| gz ideal p9 | ideal | today / drvA | 0.24 / 0.10 | 0.29 / 0.10 | 57.1 / 28.6 | 3 / 2 | 0.82 / 0.87 | 0.81 / 0.81 | - |
| | dc330 | today / drvA | 0.24 / 0.10 | 0.29 / 0.10 | 57.1 / 28.6 | 3 / 2 | 0.80 / 0.86 | 0.76 / 0.78 | 0.26 / 0.23 |
| syn mppi_jitter (10 Hz) | ideal | today / drvA | 0.61 / 0.01 | 0.61 / 0.01 | 164.8 / 0 | 0 / 0 | 0.25 / 0.66 | 0.31 / 0.73 | - |
| | dc330 | today / drvA | 0.61 / 0.01 | 0.61 / 0.01 | 164.8 / 0 | 0 / 0 | 0.09 / 0.64 | 0.11 / 0.71 | 0.58 / 0.48 |
| syn side_noise | dc330 | today / drvA | 0.30 / 0.01 | 0.30 / 0.01 | 1068 / 0 | 0 / 0 | 0.57 / 0.95 | - | 0.60 / 0.09 |
| syn turn_cross (real crossing) | dc330 | today / drvA | 0.22 / 0.13 | - | 37.6 / 37.6 | 0 / 0 | 0.70 / 0.75 | - | 0.17 / 0.15 |
| syn creep (through zero) | dc330 | today / drvA | 0.07 / 0.01 | - | 41.1 / 0 | 0 / 0 | 0.96 / 0.98 | 0.18 / 0.18 | 0.12 / 0.11 |

Phase-1 steady moves (lite, both motors): forward V (0.30, 0, 0) steer 0; sideways (0, 0.30, 0) steer 90; spin
0.80 rad/s steer -30.5/30.5/30.5/-30.5: identical for today and drvA. turn_cross: a persistent crossing 56 deg past
the stop still flips at once (same swing count): drvA does not delay real direction changes beyond flip_margin.
Notes: on ideal p7 / dc330 the mean motor current is higher with drvA (0.41 vs 0.35 A): the wheels drive more of the
time (lin_eff 0.59 -> 0.69), not a stall. yaw_eff on ideal p7 0.70 -> 0.68 and p6 dc330 0.76 -> 0.72: the projection
trades a little rotation for consistency while a module is clamped.

Ablation (p4trace / ideal p7, ideal motor; zero, zero_side, swings/min, fallback):
| config | p4trace | ideal p7 |
|---|---|---|
| today | 0.31 0.39 37.0 10 | 0.48 0.59 68.9 34 |
| (a) hold only | 0.31 0.39 36.5 8 | 0.45 0.58 53.9 19 |
| (b) hysteresis, cos | 0.23 0.24 21.4 7 | 0.45 0.45 44.4 23 |
| (b) hysteresis, project | 0.22 0.20 23.3 1 | 0.43 0.43 45.2 20 |
| (c) soft gate only | 0.21 0.28 37.0 10 | 0.34 0.45 68.9 34 |
| a+b+c, cos | 0.13 0.13 19.5 8 | 0.26 0.23 32.6 15 |
| a+b+c, project (drvA) | 0.11 0.08 21.8 2 | 0.25 0.22 36.3 11 |
Each part helps; they are complementary; project beats cos on fallbacks and (dc330) motor current
(p4trace 0.34 vs 0.40 A, ideal p7 0.41 vs 0.46 A).

Parameter sweep (p4trace, dc330; zero, zero_side, swings/min, fallback, lin_eff, yaw_eff, I_mot):
default 0.11 0.08 21.8 2 0.80 0.85 0.34; flip_margin 20/30/60/80 deg: 0.12/0.11/0.08/0.07 zero, 27.6/24.0/13.0/9.3
swings; flip_persist 0.5/2.0 s: 0.11/0.11 (23.1/21.3 swings); steer_gate_soft 25/45/60 deg: 0.14/0.09/0.08;
hold_speed 0.005/0.02: 0.12/0.10; cos mode 0.13 0.13 19.5 8 0.77 0.80 0.40. Low sensitivity around the defaults.
Larger flip_margin / gate_soft help a little more offline, but their cost (a larger twist distortion while clamped,
more scrub-tolerant gating) is not visible in an open-loop replay, so the conservative values (40 deg, 35 deg) are
kept. Synthetic sweeps (mppi_jitter, dc330): zero 0.00-0.01 for every setting except gate_soft 25 deg (0.07); flip_margin 20 deg
still swings (23/min, 0 for >= 30 deg) -> 40 deg leaves margin;
full table `fastsim/lite/results/driver_flip_sweep.md`.

Unit tests: `masqiller_tests/driver_flip/test_driver_flip.py` (12 tests, rclpy node driven directly, no sim):
pure helpers (pick_solution, project_twist, soft_gate_factor), steer_hysteresis false == pre-change file
bit-identical (jitter + random commands), runtime switch back off, jitter (wheels-zero 0.67 -> 0.03, steering travel
76 -> 64 rad), near-sideways vx noise sd 0.06 (steering range 180 -> 29 deg, wheels-zero 0.53 -> 0.00), hold at near
zero (steering unchanged, |wheel| < hold), persistent crossing 20 deg past the stop flips after 1.0-1.3 s and 45 deg
past flips at once, gate guarantee (module 69 deg off -> every wheel 0 and ramp frozen; 26 deg off -> one soft factor
and ramp frozen), phase-1 steady outputs identical, lite port == node tick by tick (both modes). Result: 12/12 OK.

## 5. Gazebo gates (domain 39 / plan2)
(filled in below)

## 6. Regress quick
(filled in below)

## 7. Files, backups
(filled in below)

## 8. Default decision
(filled in below)
