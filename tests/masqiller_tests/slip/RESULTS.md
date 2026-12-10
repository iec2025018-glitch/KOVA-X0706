# B5 / D3 — wheel slip and stuck-wheel detection: results

Node: `~/ros2_ws/src/masqiller_recovery/scripts/terrain_proprioception.py` (package `masqiller_recovery`,
launch `terrain_proprioception.launch.py`, parameters `config/terrain_proprioception.yaml` = the script's DEFAULTS).
Tests: this directory (`slip_test.py` sim runner, `gt_logger.py`, `analyze.py` replay/metrics, `test_detector.py`
9 synthetic unit tests, all PASS). Raw data `data/*.jsonl` (+ `_gt.jsonl`), harness logs `results/*.txt`,
replay matrices `results/matrix_v330.json|txt`, per-scenario ideal replay `results/ideal_v330.json`.

All runs: validation_courses, headless, `motor_model:=true motor_variant:=jgb37_520_12v_330rpm` (the robot's motor;
spawn log shows driver `vnh5019`), domain 87, one sim at a time through `sim_gate.sh`.

## Gate (ROADMAP B5): stuck wheel flagged in < 0.5 s in sim — PASS

| | ideal inputs | degraded (Teensy + VNH5019 CS + 827-count encoders, seeds 1-3) | L298N (no current) ideal / degraded |
|---|---|---|---|
| stuck / stall events detected | 10/10 with a GT event | 10/10 | 10/10 / 10/10 |
| max latency vs GT | 0.345 s (pit_drive_in, HANGING); stuck/blocked max 0.24 s | 0.345 s; stuck/blocked max 0.22 s | 0.345 s; stuck max 0.25 / 0.27 s |
| false stuck/blocked/hanging alarms in normal driving | **0** (117 s) | **0** | **0** / **0** |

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
seen: in this sim the IMU under-reads the body deceleration while the wheels grip (next section), so nothing
separates an ordinary ramp stop from a slide. Closing that needs an absolute speed source (VIO from the D435i,
or a correctly reading IMU on the real robot: then decaying by the IMU at every braking would work).

## Finding: this motor is torque-limited — on most surfaces it stalls before it slips

JGB37-520 12 V 330 rpm (1:18.8), default variant eta 0.297 (vendor stall label 1.1 kg.cm): stall 0.108 N m at the
wheel = 2.7 N per wheel against ~37 N normal load, i.e. it can only break traction where mu < ~0.074.
- It never broke traction while driving, on any surface tested (mu 1, 0.4, 0.10, 0.05, split): GT shows no drive
  slip >= 0.3 s. Real slip appeared only when braking (hard stops brake at 2-3 m/s^2 through the driver's reverse
  drive, far above the stall torque) and in the ditch/pit (wheel unloaded).
- It cannot climb 5, 10 or 15 deg at mu 1 (12.8 N needed at 5 deg vs 10.8 N) and stalls in the flat
  0.2 m/s + 0.3 rad/s arc (GT stalls; but see "Arc stall" — the arc load is a sim artefact).
- Consequence for the detector: on this robot the important class is BLOCKED (stall), not SLIPPING; BLOCKED needs
  the torque/current signal (load > 0.45 of tau_avail) to separate a stall from a stop, which the VNH5019 current
  sense gives; with an L298N (no current) it falls back to slip-only rules (latency +0.1 s).

ETA06_PLACEHOLDER

## IMU under-read (sim) — IMU_PLACEHOLDER

## Arc stall — ARC_PLACEHOLDER

## Input degradation (offline, `analyze.py --matrix 330`)

`degrade: true` in the node (sim-only layer, default off) and in replay: wheel speed from 11 PPR x 4 x 18.8 = 827
counts/rev over 20 ms windows (1 count = 0.015 m/s at the rim); VNH5019 current sense 0.14 V/A into a 3.3 V 10-bit
ADC (~23 mA), +-10 % gain error per channel, 30 mA RMS noise, 1 ms RC; Teensy -> Jetson 100 Hz packets with
U(2,5) ms latency and 1 % drops; the EKF input is shifted by the degraded-minus-ideal wheel odometry. Effect:
+0 to +0.04 s on stuck latency, +0.02-0.03 s on slip latency, one extra false SLIPPING (0.98 s, arc, before a real
stall). L298N = `torque_source: none` (no current): STUCK needs slip > 0.85 for 0.25 s instead of slip > 0.6 +
load: +0.1 s on the ditch cases; BLOCKED unchanged (rim-speed rule only; load check skipped).

## Thresholds (final; all in DEFAULTS / config yaml)

| state | raw condition | t_on / t_off |
|---|---|---|
| SLIPPING | low-passed slip (tau 0.04 s) \|s\| > 0.30, released below 0.15 | 0.20 / 0.30 s |
| STUCK | driven (>= 3 modules), body/corner still (< 0.03 m/s, \|wz\| < 0.06), spin > 0.60 and load > 0.25 (or saturated); or spin > 0.85 without torque | 0.12 s (0.25 s slip-only) / 0.30 s |
| BLOCKED | driven (>= 3 modules), rim < max(0.25 x requested, 0.012 m/s), still, load > 0.45 (if known) | 0.12 / 0.30 s |
| HANGING | spring within 3 mm (6 mm release) of full droop AND cliff ToF > expected + 30 mm, and per-wheel load < 0.25 if known | 0.12 / 0.30 s |

slip = (rim - ground)/max(\|rim\|, \|ground\|), 0 below 0.03 m/s (robust near zero speed); ground = contact-point
speed along the steering direction from the body twist (EKF twist x min over driven gripping wheels of
rim/predicted when that ratio < 0.5, the IMU observer when it says "stopped", the skid reference above) plus the
gyro yaw rate x wheel lever arm (TF wheel positions). Torque: current (VNH5019) -> (\|I\| - 0.08 A) x 0.0963 N m/A,
ratio to tau_avail (motor model) or the 0.108 N m stall torque; motor-model `tau_load` in sim; joint effort fallback;
none (L298N).

## Limits / caveats

- Sim IMU: under-reads gripping decelerations (section above) and aliases contact impulses (100 Hz, no
  anti-alias); the IMU observer may therefore only say "stopped", and ramp-rate skids are invisible.
- motor_model `load_sharing: common` gives every wheel the same load (mean joint effort) and its state comes at
  10 Hz: per-wheel load does not separate wheels in sim (the real VNH5019 per-channel current will).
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
- No scenario hit the 600 s wall guard (max 167 s wall) in the 01:27-01:29 window or later.

LIVE_PLACEHOLDER
