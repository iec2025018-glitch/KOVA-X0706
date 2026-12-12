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
(filled in below)

## 5. Gazebo gates (domain 39 / plan2)
(filled in below)

## 6. Regress quick
(filled in below)

## 7. Files, backups
(filled in below)

## 8. Default decision
(filled in below)
