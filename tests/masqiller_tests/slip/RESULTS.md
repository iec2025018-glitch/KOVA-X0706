# B5 / D3 — wheel slip and stuck-wheel detection: results

Node: `~/ros2_ws/src/masqiller_recovery/scripts/terrain_proprioception.py` (package `masqiller_recovery`,
launch `terrain_proprioception.launch.py`, parameters `config/terrain_proprioception.yaml` = the script's DEFAULTS).
Tests: this directory (`slip_test.py` sim runner, `gt_logger.py`, `analyze.py` replay/metrics, `test_detector.py`
9 synthetic unit tests, all PASS). Raw data `data/*.jsonl` (+ `_gt.jsonl`), harness logs `results/*.txt`,
replay matrices `results/matrix_v330.json|txt` (v330 + v330s), `results/matrix_v330L.*`, `results/matrix_v06.*`,
per-scenario ideal replay `results/ideal_v330.json`, live-vs-replay `results/v330L_live.json|v330L_replay.json`,
`results/v06_live.json|v06_replay.json`, and IMU/arc ground-truth diagnostics (`diag_imu_arc.py`,
`results/diag_v330L_flat.json`, `results/diag_v06_flat.json`, `results/imu_trace_*.csv`).

All runs: validation_courses, headless, `motor_model:=true motor_variant:=jgb37_520_12v_330rpm` (the robot's motor;
spawn log shows driver `vnh5019`), domain 87, one sim at a time through `sim_gate.sh`. The v06 band run used
`motor_variant:=jgb37_520_12v_330rpm_eta06`. Runs v330 and v330s used the old motor_model; v330L and v06 used the
version with `ratio_preserving_limit`.

## Gate (ROADMAP B5): stuck wheel flagged in < 0.5 s in sim — PASS

| | ideal inputs | degraded (Teensy + VNH5019 CS + 827-count encoders, seeds 1-3) | L298N (no current) ideal / degraded |
|---|---|---|---|
| stuck / stall events detected | 10/10 with a GT event | 10/10 | 10/10 / 10/10 |
| max latency vs GT | 0.345 s (pit_drive_in, HANGING); stuck/blocked max 0.24 s | 0.345 s; stuck/blocked max 0.22 s | 0.345 s; stuck max 0.25 / 0.27 s |
| false stuck/blocked/hanging alarms in normal driving | **0** (117 s) | **0** | **0** / **0** |
| v330L + v06 (new motor model; live node + replay, 147 s normal driving) | max 0.24 s live, 0.225 replay; 0 false | max 0.245 s; 0 false | max 0.245 s; 0 false (ditch_250 as BLOCKED, +0.09-0.11 s) |

Latency = first detector alarm on `/terrain/wheel_states` (STUCK/BLOCKED/HANGING; /terrain/stuck for STUCK/HANGING)
minus the ground-truth event (gz `dynamic_pose`: robot commanded but < 0.02 m/s for >= 1 s, or the FL wheel
dropping 15 mm for the pit). "Normal driving" = flat (straight, strafe, spin, arc), 5/10/15 deg slopes, 15 deg
side slope, mu 0.4 patch, mu 0.1 pad; alarms during GT-confirmed real stalls in those runs are not false (below).

## Per scenario (replay of the recorded sim inputs through the final detector)

Latency columns: vs the GT event (stuck scenarios) or vs the GT stall (normal scenarios in which the robot really
stalled); negative = flagged before GT's 1-s-stopped criterion fires.

| scenario (file) | expect | GT event / stall [s] | first detector states (ideal) | latency ideal | degraded (seeds 1-3) | L298N ideal | L298N degraded | false alarms (ideal/deg) |
|---|---|---|---|---|---|---|---|---|
| pit_wheel_in (v330) | HANGING | 0.0 | HANGING -0.50, SLIPPING +0.70, BLOCKED +1.14 | -0.50 | -0.50 | -0.50 | -0.50 | 0/0 |
| ditch_250 (v330) | STUCK | 5.581 | STUCK +5.73, BLOCKED +5.73 | 0.15 | 0.17 | 0.25 | 0.27 | 0/0 |
| low_mu (v330) | SLIPPING | - | none | - | - | - | - | 0/0 |
| low_mu_centre (v330) | SLIPPING | - | none | - | - | - | - | 0/0 |
| flat (v330) | none | 22.436 | BLOCKED +22.18 | -0.26 | 0.10 | -0.26 | 0.12 | 0/0 |
| slope_5 (v330) | none | 6.837 | BLOCKED +6.96 | 0.12 | 0.12 | 0.12 | 0.12 | 0/0 |
| slope_10 (v330) | none | 5.672 | BLOCKED +5.79 | 0.12 | 0.12 | 0.12 | 0.12 | 0/0 |
| slope_15 (v330) | none | 5.143 | STUCK +5.02, BLOCKED +5.28 | -0.12 | -0.12 | 0.14 | 0.14 | 0/0 |
| side_15 (v330) | none | - | none | - | - | - | - | 0/0 |
| mu05_flat (v330s) | SLIPPING | - | SLIPPING +10.83 | - | - | - | - | 0/0 |
| mu10_flat (v330s) | none | - | none | - | - | - | - | 0/0 |
| mu05_spin (v330s) | SLIPPING | - | SLIPPING +2.79 | - | - | - | - | 0/0 |
| split_mu (v330s) | SLIPPING | - | none | - | - | - | - | 0/0 |
| mu06_slope3 (v330s) | SLIPPING | - | BLOCKED +0.19, SLIPPING +9.33 | - | - | - | - | 0/0 |
| mu10_slope5 (v330s) | BLOCKED | 0.309 | BLOCKED +0.18 | -0.13 | -0.13 | -0.13 | -0.13 | 0/0 |
| pit_drive_in (v330s) | HANGING | 4.156 | HANGING +4.50, SLIPPING +5.02, BLOCKED +5.22 | 0.34 | 0.34 | 0.34 | 0.34 | 0/0 |
| ditch_axle_in (v330s) | STUCK | 0.841 | STUCK +0.97, BLOCKED +0.97 | 0.13 | 0.15 | 0.25 | 0.27 | 0/0 |
| step_60 (v330s) | BLOCKED | 4.375 | BLOCKED +4.55 | 0.18 | 0.20 | 0.18 | 0.20 | 0/0 |
| step_75 (v330s) | BLOCKED | 4.367 | BLOCKED +4.60 | 0.24 | 0.22 | 0.24 | 0.22 | 0/0 |

| config | seeds | stuck/stall scenarios detected | max stall latency | normal-driving false alarms (stuck/blocked/hanging) | GT slip episodes detected | slip latency median / max | false slip alarms |
|---|---|---|---|---|---|---|---|
| ideal | 1 | 10/13 | 0.345 | 0 (0 s of 117.2 s) | 20/52 | 0.177 / 0.214 | 5 |
| degraded | 1 | 10/13 | 0.345 | 0 (0 s of 117.2 s) | 16/52 | 0.208 / 0.234 | 7 |
| degraded | 2 | 10/13 | 0.345 | 0 (0 s of 117.2 s) | 16/52 | 0.208 / 0.234 | 7 |
| degraded | 3 | 10/13 | 0.345 | 0 (0 s of 117.2 s) | 16/52 | 0.208 / 0.214 | 7 |
| L298N_ideal | 1 | 10/13 | 0.345 | 0 (0 s of 117.2 s) | 20/52 | 0.208 / 0.269 | 1 |
| L298N_degraded | 1 | 10/13 | 0.345 | 0 (0 s of 117.2 s) | 16/52 | 0.214 / 0.289 | 1 |
| L298N_degraded | 2 | 10/13 | 0.345 | 0 (0 s of 117.2 s) | 16/52 | 0.234 / 0.289 | 1 |
| L298N_degraded | 3 | 10/13 | 0.345 | 0 (0 s of 117.2 s) | 16/52 | 0.214 / 0.289 | 1 |

Notes per row:
- ditch_250 / ditch_axle_in: rear wheels spin in the ditch (GT spin, body still) -> STUCK on the rear pair, front
  pair BLOCKED against the far edge. Slip-vs-stall classification correct (GT: rear spin, front stall).
- step_60 / step_75 (kerb head-on): BLOCKED on all four (GT: wheels stalled, no spin).
- pit_drive_in: RR lifts on the diagonal when FL drops (HANGING 0.34 s after the FL drop), then BLOCKED.
- pit_wheel_in (v330): the robot starts with FL in the pit, so HANGING is up before the drive (-0.50 s). The v330
  ground truth only starts 1.8 s after this drive (gt_logger started late), so its other numbers are not valid;
  re-run in v330L (section "Live node validation").
- flat / slope_5 / slope_10 / slope_15: the robot really stalls (GT) — in the 0.2 m/s + 0.3 rad/s arc and on
  every slope (see "Motor-limited" and "Arc stall" below); flagged BLOCKED 0.26 s before to 0.12 s after GT's stall.
  slope_15 is labelled STUCK for 0.26 s before BLOCKED (wheels still creeping at 0.14-0.17 slip while the robot
  stops): the alarm is right, the first label is not.
- mu10_slope5 (mu 0.10, 5 deg): friction (3.6 N per wheel) above the motor's 2.7 N: stalls uphill without
  slipping -> BLOCKED (GT: no slip). The slip-vs-stall check for a low-mu stall.
- low_mu, low_mu_centre, split_mu, mu10_flat: no alarm; GT shows no slip episode >= 0.3 s except the short skids
  listed below.

## True wheel slip (330 rpm, VNH5019)

The course only has mu 0.4 (C7), where this motor cannot break traction, so low-mu pads are created at runtime
(`gz create` from slip_test.py PADS; the world file is unchanged): mu 0.05 flat, mu 0.10 flat, split mu (0.05 under
the left wheels only), 3 deg mu 0.06 slope, 5 deg mu 0.10 slope. Ground-truth slip per wheel = true rim speed
(joint velocity x r) vs the wheel link's own gz velocity along its rolling direction (0.1 s mean); a GT slip
episode = |slip| > 0.3 for >= 0.15 s.

| case (GT slip episode) | duration | ideal | degraded (3 seeds) | L298N |
|---|---|---|---|---|
| mu 0.05 flat, hard stop at 0.3 m/s: all-wheel skid | 0.53 s | SLIPPING, 0.21 s | 0.21-0.23 s | 0.21-0.27 s |
| mu 0.05 spin in place 1 rad/s, hard stop: skid | 0.45 s | SLIPPING, 0.18 s | 0.20 s | 0.18-0.21 s |
| 3 deg mu 0.06 slope, downhill hard stop: slide on locked wheels | 1.09 s | SLIPPING, 0.21 s | 0.21-0.23 s | 0.21-0.27 s |
| ditch: rear wheels spinning, body still | 0.4-0.8 s | STUCK, 0.15-0.16 s | 0.17-0.18 s | 0.25-0.29 s |
| mu 0.05 flat, skid at the end of an ordinary 0.6 m/s^2 ramp stop | 0.25-0.33 s | missed | missed | missed |
| mu 0.10 flat, hard stop (body decel 1 m/s^2) | 0.24 s | missed | missed | missed |
| mu 0.10 5 deg, end-of-ramp skid downhill | 0.29 s | missed | missed | missed |
| 3 deg mu 0.06, slide after an ordinary ramp stop | 1.91 s | **missed** | missed | missed |
| flat mu 1, spin start / arc entry transients | 0.17-0.34 s | missed (shorter than t_on) | missed | missed |

False slip alarms (detector SLIPPING/STUCK with GT |slip| < 0.2 throughout), all configurations: slope_15 STUCK
0.26 s (inside a real stall, see above); pit_drive_in RL SLIPPING 0.20 s (GT peak 0.20, borderline);
degraded only: flat FR/RR SLIPPING 0.98 s in the arc, 0.9 s before the real stall (encoder quantisation at
0.07-0.13 m/s wheel speeds). None of these reach `/terrain/stuck` except the slope_15 STUCK (a real stall).

How the skids are seen: the wheel-derived reference (EKF / wheel odometry) stops with locked wheels, so an
all-wheel skid is invisible to it. Skid reference: when the wheel command steps down (hard stop, ramp bypassed)
and the wheel speed falls faster than the motors can brake the body (`a_body_max` 0.8 m/s^2 + uphill gravity) while
the IMU shows no impact (> 1 m/s^2 raw: a real hard stop, e.g. on mu >= 0.4 or a kerb), the reference becomes the
body speed decayed by the IMU-measured deceleration (accurate while sliding: no wheel torque), clamped to
[0.3 m/s^2 - downhill gravity, a_lim], until the wheels catch up, an impact, or 3 s. Slips at ramp rates are not
seen: in this sim the IMU samples the 50 Hz actuation impulses phase-locked, so it under-reads (v330) or
over-reads (v330L) the body deceleration (IMU section below). Nothing reliable then separates an ordinary ramp stop
from a slide. Closing that needs an absolute speed source (VIO from the D435i,
or a correctly reading IMU on the real robot: then decaying by the IMU at every braking would work).

## Finding: this motor is torque-limited — on most surfaces it stalls before it slips

JGB37-520 12 V 330 rpm (1:18.8), default variant eta 0.297 (vendor stall label 1.1 kg.cm): stall 0.108 N m at the
wheel = 2.7 N per wheel against ~37 N normal load, i.e. it can only break traction where mu < ~0.074.
- It never broke traction while driving, on any surface tested (mu 1, 0.4, 0.10, 0.05, split): GT shows no drive
  slip >= 0.3 s. Real slip appeared only when braking (hard stops brake at 2-3 m/s^2 through the driver's reverse
  drive, far above the stall torque) and in the ditch/pit (wheel unloaded).
- It cannot climb 5, 10 or 15 deg at mu 1 (12.8 N needed at 5 deg vs 10.8 N) and stalls in the flat
  0.2 m/s + 0.3 rad/s arc in v330 (GT stalls). The arc load was a motor-model artefact, now fixed; see "Arc stall".
- Consequence for the detector: on this robot the important class is BLOCKED (stall), not SLIPPING; BLOCKED needs
  the torque/current signal (load > 0.45 of tau_avail) to separate a stall from a stop, which the VNH5019 current
  sense gives; with an L298N (no current) it falls back to slip-only rules (latency +0.1 s).

### Band: gear efficiency 0.297 (default) vs 0.6 (`jgb37_520_12v_330rpm_eta06`)

The vendor 1.1 kg.cm stall label implies eta 0.297. A physically plausible gearbox efficiency of 0.6 doubles the
wheel torque (tau_avail at rest 0.117 -> 0.236 N m, about 5.4 N per wheel). v06 ran flat, slope_5/10/15 and mu05_flat
with that variant. v330L is the 0.297 comparison; both ran with the ratio-preserving motor model.

| | eta 0.297: 2.7 N/wheel, 10.8 N total | eta 0.6: 5.4 N/wheel, 21.8 N total |
|---|---|---|
| steepest climbable at mu 1 (14.96 kg; 5 deg needs 12.8 N, 10 deg 25.5 N, 15 deg 38.0 N) | ~4.2 deg | ~8.5 deg |
| slope_5 | stalls (GT 6.84 s), BLOCKED +0.11 s | **climbs**, no alarm |
| slope_10 | stalls (v330 GT 5.67 s), BLOCKED +0.12 s | stalls (GT 6.85 s), BLOCKED +0.12 s (live +0.13; degraded +0.14) |
| slope_15 | stalls (v330 GT 5.14 s), BLOCKED (STUCK first) -0.12 s | stalls (GT 6.36 s), BLOCKED +0.12 s (live +0.14; degraded +0.14) |
| flat arc 0.2 m/s + 0.3 rad/s | holds: 0.195 m/s / 0.294 rad/s, limited 5 %, tau_load 0.016 vs tau_avail 0.083-0.094 | holds: 0.198 / 0.296, limited 0 %, tau_load 0.006 vs 0.17-0.19 |
| spin 0.6 rad/s, steady | 0.596 rad/s, not limited | 0.591 rad/s, not limited |
| spin start (modules swinging, servos fighting) | all wheels capped to 0 for ~0.3 s | same, ~0.3 s |
| traction-break mu (stall force / ~37 N wheel load) | < ~0.074 | < ~0.147 |
| mu 0.05 flat: hard-stop skid | SLIPPING 0.19 s | SLIPPING 0.19 s (degraded 0.21 s) |
| mu 0.05 flat: drive slip | none | none: the driver's 0.6 m/s^2 ramp is only slightly above mu g = 0.49 (GT slip < 0.3) |
| false alarms (ideal / degraded x3 / L298N) | 0 | 0 |

At either efficiency the robot is torque-limited. At 0.297 it stalls on anything steeper than ~4 deg; at 0.6, on
anything steeper than ~8.5 deg. Slipping needs mu < 0.07 or < 0.15. BLOCKED, with the current sense, is the state
that matters most on this robot.

Spin-start fix in the detector (`steer_moving` 0.5 rad/s, `steer_settle` 0.3 s):
- Before the fix: at spin start the swerve driver drives the aligned modules while the others are still swinging
  through up to 120 deg. The servos fight, the common-load motor model caps all four wheels to 0, and the detector
  raised BLOCKED for 0.44-0.82 s (v330L, v06).
- STUCK and BLOCKED are now raised only after every module has been steering-settled for 0.3 s.
- Effect: removes those alarms in all configurations. Every other replay result is bit-identical
  (`results/matrix_v330.*` re-run: no change).
- The live v330L/v06 runs predate the change; the replay includes it.

## IMU "under-read" (sim) — it is aliasing of 50 Hz actuation impulses, not attenuation

`diag_imu_arc.py` (v330L flat; `results/diag_v330L_flat.json`; traces `results/imu_trace_v330L_flat.csv` and
`results/imu_trace_v330_flat.csv`), ordinary 0.6 m/s^2 ramp stops on flat mu 1. Each window runs from GT speed 90 % to
10 %; values are mean specific-force change vs the 0.5 s before the stop, projected on GT:

| source | stop from 0.3 m/s (x), ratio to GT | stop from 0.2 m/s (y), ratio |
|---|---|---|
| GT (gz pose, R^T(a + g), incl. the 0.9 deg nose-down pitch) | 0.74 m/s^2 (body decel 0.59) = 1 | 0.63 (0.58) = 1 |
| wheel joint deceleration x r | 0.60 = 0.82 | 0.60 = 0.95 |
| /imu/data (100 Hz), v330 (earlier run) | 0.28 = **0.38** | 0.14 = 0.22 |
| /imu/data (100 Hz), v330L | 4.91 = **6.7** | 5.17 = 8.2 |
| BMI088 imu_a (200 Hz; b and c read the same in their rotated frames) | 2.05 = 2.8 | 2.28 = 3.6 |
| /imu/data_fused | 1.17 = 1.6 (mostly 0.5-0.7, a few 6 m/s^2 spikes) | 1.31 = 2.1 |

Cause:
- `/wheel_controller/commands` changes value every 20 ms (50 Hz, measured).
- The velocity-servo wheel joints reach each new command within one 1 ms physics step, so the body's deceleration
  arrives as one impulsive step every 20 ms.
- A gz IMU sample is the instantaneous link acceleration of one physics step, with no integration over the sample
  period. 100 Hz and 200 Hz are integer multiples of 50 Hz, so the sample phase is fixed for the whole run.
- In v330L, /imu/data samples alternate -8.1 / -1.4 m/s^2 (it lands on the impulse step). imu_a/b/c repeat
  [5.7, 0.2, 1.1, 0.2] per 20-ms cycle.
- In v330 the phase fell between impulses: a smooth -0.30, the "under-read".
- Re-weighting the impulse to 1 step in 20 (not 1 sample in 4) gives about 0.29 + 0.48 = 0.77 vs GT 0.74. The physics
  is right; the sampling is wrong.
- Cruise is clean (fx -0.01), and static gravity is right (slope_10 f_x 1.145 vs 1.146; side_15 f_y 2.661 vs 2.663).

Traces were handed to the sensor agent for a fix (average the acceleration over each sample period, like the
BMI088's own filter, or decouple the rates).

Detector impact: hard-stop skid detection is unchanged across both phases (v330 vs v330L: mu 0.05 flat 0.21 vs
0.19 s, spin 0.18 vs 0.18 s, 3 deg slide 0.21 vs 0.22 s). On low mu the impulses are friction-limited, and the impact
gate only suppresses the skid reference on high-mu stops, where a skid is not possible. Ramp-rate skids stay
invisible: in neither phase is the IMU a usable speed reference.

## Arc stall: a motor-model artefact, fixed (`ratio_preserving_limit`)

Flat, 0.2 m/s + 0.3 rad/s arc (default eta 0.297), GT and motor state per wheel, from `diag_imu_arc.py`:

| | v330 (old `load_sharing: common` clip) | v330L (coordinator's ratio-preserving limit) |
|---|---|---|
| body speed / yaw rate (cmd 0.2 / 0.3) | 0.061 m/s / 0.081 rad/s: stalls | **0.195 / 0.294** |
| steer cmd = actual = ideal (FL, RL / FR, RR) | 18.1 / 8.8 deg (all equal) | 18.1 / 8.8 deg (all equal) |
| inner/outer wheel speed ratio (ideal 0.493) | 0.54-0.57 (clipped toward equal) | 0.489-0.493 |
| per-wheel joint effort FL / FR / RL / RR [N m] | +0.39 / -0.04 / +0.33 / -0.30 (servos fight) | -0.19 / -0.22 / +0.12 / +0.36 |
| tau_load (common) vs tau_avail | 0.090 > 0.077-0.080: all limited 100 % | 0.015-0.017 vs 0.083-0.094: limited 5 % |
| GT lateral wheel slip | <= 0.014 m/s | <= 0.0016 m/s |

The steering control is right; this is not a controller bug. It was the motor model: `load_sharing: common`
gives every wheel the mean wheel joint effort, and with the rigid velocity servos fighting in an arc, that mean
exceeded tau_avail. Clipping each wheel to w_max then broke the inner/outer ratio. The fight got worse, and the robot
stalled. With the ratio-preserving limit the arc holds.

Spin in place (0.6 rad/s) in v330L:
- Steady state (15.2-17.0 s) is clean: 0.596 rad/s, wheel speed = request, not limited.
- At spin start (13.6-15.0 s), while the modules swing to +-30.5 deg, the servos saturate at +-1.5 N m and fight.
  Efforts at 14.23 s: FL +1.51, FR -0.01, RL +0.08, RR +1.51.
- tau_load reached 0.15-0.19 > tau_avail 0.10-0.11, so all four were capped (cmd 0 at 14.2 s) for about 1 s.
- The live detector flagged FR/RR BLOCKED for 0.82 s there. That is correct for what the sim does (commanded, not
  turning) but is an artefact of the fight-in-the-mean load. It is now suppressed by the steering-settle gate (see the
  "Band" section).
- The steady-state efforts also swing +-1.5 N m but cancel in the mean. A tau_load from only the wheels whose effort
  opposes their request would remove this (reported to the coordinator).

Slopes are not affected by the arc fix. They have equal requests, and v330L slope_5 still stalls at 6.84 s, flagged
BLOCKED +0.12 s. That stall is the motor's real torque limit (next section, eta band).

## Input degradation (offline, `analyze.py --matrix 330`)

`degrade: true` in the node (sim-only layer, default off) and in replay: wheel speed from 11 PPR x 4 x 18.8 = 827
counts/rev over 20 ms windows (1 count = 0.015 m/s at the rim); VNH5019 current sense 0.14 V/A into a 3.3 V 10-bit
ADC (~23 mA), +-10 % gain error per channel, 30 mA RMS noise, 1 ms RC; Teensy -> Jetson 100 Hz packets with
U(2,5) ms latency and 1 % drops; the EKF input is shifted by the degraded-minus-ideal wheel odometry. Effect:
+0 to +0.04 s on stuck latency, +0.02-0.03 s on slip latency, one extra false SLIPPING (0.98 s, arc, before a real
stall; it does not occur in v330L, where degraded adds +0.02 s on stuck and +0.02 s on slip latency). L298N =
`torque_source: none` (no current): STUCK needs slip > 0.6 held 0.25 s instead of slip > 0.6 + load for 0.12 s, so
the ditch cases are +0.1 s. In v330L the rear wheels spun only ~0.2 s before stalling too: with L298N, ditch_250 is
flagged at +0.09 s as BLOCKED (not STUCK), and /terrain/stuck stays false unless `stuck_states` includes BLOCKED.
BLOCKED is unchanged (rim-speed rule only; load check skipped).

## Thresholds (final; all in DEFAULTS / config yaml)

| state | raw condition | t_on / t_off |
|---|---|---|
| SLIPPING | low-passed slip (tau 0.04 s) \|s\| > 0.30, released below 0.15 | 0.20 / 0.30 s |
| STUCK | driven (>= 3 modules, steering settled 0.3 s), body/corner still (< 0.03 m/s, \|wz\| < 0.06), spin > 0.60 and load > 0.25 (or saturated); slip-only fallback: spin > 0.60 with no torque signal (L298N) or > 0.85 with low torque, held 0.25 s | 0.12 s (0.25 s slip-only) / 0.30 s |
| BLOCKED | driven (>= 3 modules, steering settled 0.3 s), rim < max(0.25 x requested, 0.012 m/s), still, load > 0.45 (if known) | 0.12 / 0.30 s |
| HANGING | spring within 3 mm (6 mm release) of full droop AND cliff ToF > expected + 30 mm, and per-wheel load < 0.25 if known | 0.12 / 0.30 s |

slip = (rim - ground)/max(\|rim\|, \|ground\|), 0 below 0.03 m/s (robust near zero speed); ground = contact-point
speed along the steering direction from the body twist (EKF twist x min over driven gripping wheels of
rim/predicted when that ratio < 0.5, the IMU observer when it says "stopped", the skid reference above) plus the
gyro yaw rate x wheel lever arm (TF wheel positions). Torque: current (VNH5019) -> (\|I\| - 0.08 A) x 0.0963 N m/A,
ratio to tau_avail (motor model) or the 0.108 N m stall torque; motor-model `tau_load` in sim; joint effort fallback;
none (L298N).

## Limits / caveats

- Sim IMU: samples the 50 Hz wheel-command impulses phase-locked (no integration over the sample period), so it
  reads gripping decelerations at 0.4x or 3-7x GT depending on the run (IMU section). The IMU observer may therefore
  only say "stopped", and ramp-rate skids are invisible. The sensor agent has the traces.
- motor_model `load_sharing: common` gives every wheel the same load (mean joint effort) and its state comes at
  10 Hz: per-wheel load does not separate wheels in sim (the real VNH5019 per-channel current will). v330/v330s ran
  before the coordinator's `ratio_preserving_limit` fix (arc stall artefact); v330L and v06 ran after it.
- No rolling resistance in sim (straight driving at 0.3 m/s shows tau_load = 0).
- Ground truth was missing for pit_drive_in and the first 1.8 s of pit_wheel_in in v330 (gt_logger started late;
  slip_test now waits for GT before the first scenario); pit_drive_in re-run in v330s.
- Odometry crash (`get_logger().warn` in swerve_odometry.py) during v330: /odom dead from 65.1 to 105.2 s sim
  (ditch_axle_in from 2.7 s into its drive, all of step_60 and step_75); from low_mu on a patched copy ran. Those
  three were re-run in v330s with the fixed swerve_odometry (coordinator's .warning fix): ditch_axle_in 0.13 s,
  step_60 0.18 s, step_75 0.24 s (ideal). The detector keeps a stale-/odom guard (EKF used only while /odom is
  fresh; else wheel least squares). Earlier scenarios in v330 (pit_*, ditch_250) ran with the original
  odometry while it was alive; low_mu .. side_15 with the patched copy.
- Live node crashes found and fixed: `.warn` (v330, coordinator fix) and one logger call site used with two
  severities (rclpy refuses; v330s, crashed at mu06_slope3). v330/v330s numbers are therefore from replay of the
  recorded inputs (same code path, `Core`); the live validation run is below.
- v330L and v06 ran with the fixed swerve_odometry: /odom was alive throughout. The only gaps are 0.6-0.8 s at each
  scenario teleport, before the drive.
- No scenario hit the 600 s wall guard (max 167 s wall) in the 01:27-01:29 window or later.

## Live node validation (v330L, 02:3x, new motor_model)

v330L ran the node live (`ros2 run masqiller_recovery terrain_proprioception.py`, default config, ideal inputs) next
to the recorder, on 11 scenarios: flat, mu05_flat, mu10_flat, mu05_spin, split_mu, mu06_slope3, mu10_slope5, step_60,
ditch_250, pit_wheel_in, slope_5.
- No crash: 9888 `/terrain/wheel_states` messages over the run. The log has only state-change lines, plus one
  traceback at teardown: a second SIGINT inside `rclpy.try_shutdown()`. That is now caught; the source is edited, and
  it takes effect on the next build/launch through the symlink install.
- swerve_odometry was the fixed one throughout (/odom alive).
- Live vs replay of the same recording (`results/v330L_live.json`, `results/v330L_replay.json`):

| scenario | expect | GT event / stall [s] | live first states | live latency | replay latency | slip episodes detected (live), latency |
|---|---|---|---|---|---|---|
| flat | none | - | BLOCKED +14.16 for 0.82 s (spin-start motor cap, see Arc; gone with `steer_settle`, replay) | - | - | 0/4 GT skids (0.2-0.4 s, spin start/stop) |
| mu05_flat | SLIPPING | - | SLIPPING +10.81 | - | - | 4/16 (hard-stop skid 0.18 s; ramp-stop skids missed) |
| mu10_flat | none | - | none | - | - | 0/4 (0.24 s hard-stop skid, missed) |
| mu05_spin | SLIPPING | - | SLIPPING +2.83 | - | - | 4/6, 0.19 s |
| split_mu | SLIPPING | - | none | - | - | GT: no slip episode |
| mu06_slope3 | SLIPPING | - | BLOCKED +0.20, SLIPPING +9.32 | - | - | 8/12, slide 0.19 s; 1.97 s ramp-stop slide missed |
| mu10_slope5 | BLOCKED | 0.307 | BLOCKED +0.18 | -0.12 | -0.13 | - |
| step_60 | BLOCKED | 4.354 | BLOCKED +4.59 | 0.24 | 0.23 | - |
| ditch_250 | STUCK | 5.607 | STUCK +5.75 (/terrain/stuck), BLOCKED +5.79 | 0.14 | 0.17 | 2/2, 0.16 s |
| pit_wheel_in | HANGING | 0.0 (starts in pit) | HANGING -0.50 (/terrain/stuck), BLOCKED +0.78 | -0.50 | -0.49 | - |
| slope_5 | none | stall 6.839 | BLOCKED +6.96 | stall +0.12 | +0.11 | - |

Replay matrix on v330L (`results/matrix_v330L.*`): GT slip episodes detected 18/48 ideal (median 0.19 s, max
0.22 s) and 14/48 degraded (0.21 / 0.24 s). The misses are the ramp-rate skids and the 0.2-0.4 s skids at
spin start/stop. 0 false slip and 0 false stuck alarms in every configuration.

Live and replay agree within 0.03 s; the differences come from the live node's 50 Hz timer phase and message
arrival. Zero false alarms live. pit_wheel_in now has full GT (logger running before the drive): FL is already in the
pit at the start (HANGING 0.5 s before the drive), and the robot stalls against the pit edge at 0.65 s. BLOCKED
follows at 0.78 s, +0.13 s after the GT stall.

## Realistic timing (timing model, 11 Dec ~05:00, offline): 4-8 false alarms -> 0

Spec (PROGRESS_LOG 11 Dec ~03:30): replaying the slip data through the timing layer (research/timing_model,
`slip_timing_replay.shift_rows`: /joint_states read() lateness U(0, 10 ms) + 1 ms jitter, IMU frame wait U(0, 10 ms)
+ link U(2, 5) ms + 3 ms filter + 1 % loss, EKF +20 ms; on top of the Teensy/encoder/VNH5019 `degrade` layer) gave
false STUCK / SLIPPING in normal driving. Gates: 0 false alarms with ideal and realistic timing, stuck/stall
latency < 0.5 s, timing-off matrix bit-identical, regress offline all PASS.

Tool: `timing_check.py` (every data set, per file = per sim clock; configs ideal / degraded / ideal_timing /
timing / timing_x2 = every delay doubled + 40 ms encoder window + 2 % drops, seeds 1-3; `--nostamp` = the detector
as before, `--keep js,imu,ekf` = which sample stamps the replay passes). Outputs `results/timing/` (tc_<set>_<tag>,
`table.py`, `dump_timing.py`, `run_all.sh`, identity checks `final_identity.txt`).

**Root causes** (per-tick dumps, `dump_timing.py`; attribution by stamp source):
1. Encoder windows on jittered times (v330 / v06 slope_5: all 4 wheels STUCK for 0.4-0.5 s at 0.2 m/s uphill). The
   replay fed the Teensy emulation (`Degrader`) the Jetson receipt times, so each 20 ms count window was really
   10-30 ms long: single-window wheel speed 0.14-0.29 m/s for a true 0.2 (+-45 %; unit test: 0.084 m/s worst error vs
   < 0.016 on the sample clock). The degraded wheel odometry (and the EKF built from it) jumped; with load > 0.25 on
   the slope the jumps tripped STUCK. The real Teensy counts on its own clock (firmware: speed = counts / window,
   computed on the Teensy, as teensy_emulator.py does), so this was a replay/emulation error, not a robot problem.
   Fix: `Core.on_js(..., stamp, sample_t)`: the Degrader closes windows on the sample clock; the detector itself
   still sees only the read() time (the robot's /joint_states header stamp), as on the robot.
2. IMU observer integrated over receipt intervals (v06 slope_10 / slope_15: all 4 wheels SLIPPING 0.34-0.4 s while
   driving at 0.2 m/s). The receipt intervals jitter 0-20 ms (frame wait + link, two samples can share one frame);
   the gz IMU carries large 50 Hz-phase accel impulses, so accel x jittered dt random-walks the observer away from
   the EKF (innovation 0.07-0.16 m/s within 0.3 s). It then decoupled as "stopped" (|v_obs| < 0.06) and the ground
   reference fell to ~0 at full wheel speed -> slip -0.7. Fix: `Core.on_imu(..., stamp)` / `Observer.imu(..., ts)`
   integrate over the sample stamps (the robot's IMU messages are Teensy-stamped); gates and holds stay on receipt
   time; an older-than-last sample is ignored. Unit test: innovation 0.019 m/s stamped vs 0.061-0.071 receipt-timed.
   Neither fix alone is enough: js only leaves 2 false alarms (v06 seed 3), imu only 4-8.
3. Found on the way: the previous slip agent's partial work (`w_for_ekf`: rims held d_ekf = EKF receipt - header
   older to match the EKF twist) is net harmful. Its fresh gyro yaw rate then leads the older rims on spin ramps
   (slip -0.4 -> false SLIPPING in the flat / mu05_spin spins with 2x delays). It also adds +0.01-0.04 s stall
   latency, and the robot's EKF stamp semantics are unverified. Aligning the gyro too fixed the spin ramps but not
   the rest (extra gyro delay 15 / 35 ms gave 2-4 false alarms in v330L). It is now opt-in `ekf_time_align: false`
   (code kept, documented); the default uses the newest rims and gyro, as before.

No threshold was changed. New parameter `ekf_time_align` (default false, yaml added). With timing off every change is
a no-op: matrices v330 / v330L / v06 (all 4 configs x 3 seeds) are bit-identical to the 03:23 baselines (json and
txt).

False alarms in normal driving per seed (1, 2, 3), and max latency (stuck: vs the GT stuck event; stall: vs the GT
stall, any scenario):

| config | data | before: FA | before: stuck / stall max [s] | after: FA | after: stuck / stall max [s] |
|---|---|---|---|---|---|
| ideal (timing off) | v330+v330s / v330L / v06 | 0 / 0 / 0 | 0.345 / 0.236; 0.225 / 0.225; - / 0.124 | 0 / 0 / 0 (identical) | same |
| degraded (Teensy, no timing) | all | 0 | 0.345 / 0.216; 0.245 / 0.245; - / 0.144 | 0 (identical) | same |
| ideal_timing (sim inputs + timing) | all | 0 | 0.347 / 0.198; 0.245 / 0.245; - / 0.144 | 0 | 0.347 / 0.198; 0.245 / 0.245; - / 0.144 |
| **timing (realistic)** | v330+v330s | **4, 4, 0** | 0.347 / 0.258 | **0, 0, 0** | 0.347 / 0.218 |
| **timing (realistic)** | v330L | 0, 0, 0 | 0.265 / 0.265 | 0, 0, 0 | 0.245 / 0.245 |
| **timing (realistic)** | v06 | **8, 4, 0** | - / 0.164 | **0, 0, 0** | - / 0.144 |
| timing_x2 (stress) | v330+v330s | 5, 4, 0 | 0.347 / 0.298 | 0, 0, 0 | 0.347 / 0.261 |
| timing_x2 (stress) | v330L | 0, 4, 0 | 0.285 / 0.285 | 0, 0, 0 | 0.265 / 0.265 |
| timing_x2 (stress) | v06 | 4, 11, 0 | - / 0.204 | 0, 0, 0 | - / 0.197 |

(The 0.345-0.347 s max is pit_drive_in, the same in every config.) False alarms before the event in the stuck
scenarios: 0 everywhere after. True-slip detection under realistic timing is now that of the degraded inputs
(v330 20/52, v330L 14-16/48 vs 14/48 degraded, v06 4/20, latency median 0.20-0.21 s). Before, the jitter noise both
added "detections" and false slip alarms (7-12 per seed in v330, 8 in v06). The ideal_timing row (sim-truth inputs
with only the delays) was already 0 before. The false alarms needed the encoder emulation on jittered times or
the IMU path.

Intermediate state for reference (partial work as found, stamps on every input): realistic 1 false alarm (v06
seed 3, the observer drift of cause 2); timing_x2 2-4 per seed in v06 (spin ramps, cause 3).

Checks: `test_detector.py` 11/11 PASS, including two new tests (`test_degrader_encoder_windows_on_sample_clock`,
`test_observer_imu_stamps_under_link_jitter`). Regress offline (final code): 152 PASS, 0 FAIL / WARN
(regress/reports/20261211_055943.md). The timing agent's own `research/timing_model/slip_timing_replay.py` (v330)
re-run: 0 false alarms in every config incl. timing_x2 (was 4 / 4-5); its old json is backed up.
Firmware / robot requirements from this: the Teensy computes wheel speed from counts over its own window (never the
Jetson from position deltas at read() time); IMU messages carry the Teensy sample stamp (header), not the receipt
time. Live node: the IMU header stamp is now used (stamps up to 50 ms ahead of the node clock accepted, as only
differences are used); no rebuild needed (symlink install).
Backups: results/terrain_proprioception.py.pre_slipTiming (partial work as found), .pre_slipTiming_gyroalign,
.pre_slipTiming_ekfalign (intermediate), analyze.py / test_detector.py / terrain_proprioception.yaml /
slip_RESULTS.md / slip_timing.json `.pre_slipTiming`.
