# Active load balancing and slope leaning with per-corner lifts (masqiller)

Status: the static model, the dynamic model and model-in-the-loop (the real ROS node driving the model) are complete. The Gazebo sim comparison is queued: `sim/chain.sh` writes `sim/tilt_results.json` and `sim/drive_results.json`. This extends RQ1 (`rq1_analysis/RQ1_ANALYSIS.md`).

(Written by the load-balancing agent and saved by the coordinator on 11 Dec 2026.)

## 1. Question

Masqiller has:
- four swerve modules on sprung 4-bar suspensions;
- a 0-80 mm lift on each corner (NEMA17, 12 mm/s);
- a telescopic track (236-692 mm).

The questions are whether the lifts can:
- (a) equalise wheel loads on uneven ground;
- (b) lean the body into slopes to raise tip margin and climb capacity;
- (c) shift load onto a slipping wheel;

and what each costs in transient and dynamic margin.

The drive motor is fixed: JGB37-520 12 V 330 rpm. Its stall torque is 1.1 kg·cm, which gives 2.70 N per wheel.

## 2. Model (`lb_model.py`, numpy only)

- **Body:** rigid, 15.38 kg (URDF with electronics and the small battery). The CoG comes from the TipModel forward kinematics and is affine in lift and spring stroke (dz_CoG/dlift = 0.141 per corner).
- **Each corner:**
  - spring force N = k (s − s_ref), with k = 1910 N/m and preload s_ref = −19.2 mm;
  - bump stop at +9.5 mm (k_stop 50 kN/m);
  - N = 0 when the wheel is unloaded;
  - contact at the wheel mid-plane, r = 0.040 m.
- **Solver:** the unknowns are the ground-plane tilt (a, b) and the body's offset d from the ground. There are three equations: normal-force balance and two moments about in-plane axes (friction drops out). They are solved by damped Newton, starting from a plane fit and continuing in slope angle.
- **Stability:** the force-angle measure (Papadopoulos & Rey 1996) on each edge of the loaded-contact polygon. "Safe" means 10° of reserve. Lateral or longitudinal acceleration enters as an effective gravity vector g − a.
- **Check against tip_model (RQ1):** within 0.5°. Narrow side tip at lift 0/40/80 mm is 27.7/25.1/22.7°; fore-aft tip is 34.8°.
- **Load modes:**
  - twist e_d = (N_FL + N_RR − N_FR − N_RL) / ΣN;
  - e_x = front-rear;
  - e_y = left-right.

## 3. Controller (extension of `corner_leveler.py`; all opt-in, defaults bit-identical)

| Parameter | Default | Load-balance profile | What it does |
|---|---|---|---|
| load_mode | spring | load | Runs the twist loop on e_d of the wheel loads instead of the spring-deflection diagonal. The load is the spring force, or the lift effort when a spring is on its stop. |
| lean_mode | level | margin | `level`: IMU levelling. `centre`: adds a slow trim of the attitude targets so e_x, e_y → 0, only below 8° of ground tilt. `margin`: centre, plus when the lift travel is used up, the lean goes to the axis with the smaller tip margin. |
| traction_mode | false | true | When a wheel slips or is stuck (from terrain_proprioception `/terrain/wheel_states`), shifts 25 % of the load onto it diagonally and holds for 3 s. |
| yaw_feedforward | false | true | Rotates the lean with the measured yaw rate and shrinks it to fit the travel. |
| width_hint / width_command | false | hint only | From the RQ1 table: the narrowest track whose safe slope is at least the slope + 2°. The command only widens. |
| tilt_source | orientation | orientation | `accel` / `auto` use the low-passed accelerometer (for `/imu/data_fused`). |

- **Launch:** `spawn_masqiller.launch.py leveler:=true leveler_profile:=load_balance [leveler_imu:=/imu/data_fused]`.
- **Gain schedule (unchanged):** full gains at rest, ×0.4 at or below 0.15 m/s, hold above that.

## 4. Static results (`lb_analysis.py`, `lb_results.json`)

### 4.1 Side slope: tip angle / safe slope (10° reserve)

| Track | Lifts 0 | Level | Optimal | Roll travel |
|---|---|---|---|---|
| 236 mm | 27.7 / 19.2° | 39.2 / 31.2° | 39.5 / 31.5° | 18.7° |
| 356 mm | 41.7 / 32.5° | 46.8 / 39.5° | 46.8 / 39.5° | 12.7° |
| 476 mm | 50.9 / 41.5° | 54.4 / 44.1° | 54.4 / 44.1° | 9.5° |
| 584 mm | 56.8 / 47.3° | 58.9 / 48.6° | 58.9 / 48.6° | 7.8° |
| 692 mm | 61.1 / 51.6° | 62.0 / 51.9° | 62.0 / 51.9° | 6.6° |

- **Leaning on the narrow track** adds 12° of safe slope.
  - At 20° on the narrow track, the margin goes from 9.1° to 24.6° and the minimum wheel load from 10.3 N to 33 N.
  - Leaning on the narrow track gives about what the 356 mm track gives without lifts (`fig_safe_vs_track`).
- **Levelling vs optimal:** levelling is within 0.3° of optimal on pure side slopes.
- **Base height:** keep the lowest corner at 0. Raising the base to 40 mm costs 5-11°.
- **Slide limits (atan μ) cap most cases.** With leaning, the narrow track reaches 31° (packed dirt), and the 356 mm track reaches the granite/asphalt slide limit (40.4/38.7°).
- **Wording:** "lower the downhill corners" in the brief is implemented as *extending the downhill legs*, which raises the downhill side of the body and moves the CoG uphill.

### 4.2 Uphill

- **Tip and load balance:** pitch tip goes from 34.7° to 40.8° with lean, and front/rear loads even out (476 mm at 10°: 27/47 N → 39.6/34.5 N).
- **Climb limit:** 2.75° with C_rr 0.02, or about 4.1° holding without rolling resistance. Lifts 0 is optimal on every surface.
  - Climbing is motor-limited: 2.70 N per wheel is far below μN.
  - This matches the regression suite's 4.19° hold slope.
- Load balancing does not raise climb capacity with this motor; it raises tip margin and evens out traction.

### 4.3 Diagonal slope 20° (downhill towards rear-right)

| Track | Lifts 0 | Level | Optimal | Margin mode (MIL) |
|---|---|---|---|---|
| 236 mm | 16.1° | 21.7° | 24.1° | - |
| 476 mm | 22.4° | 23.6° | 30.1° (all travel to pitch) | 29.4° |

### 4.4 Twisted ground (flat)

With the lifts fixed, a wheel unloads at 30 mm of ground twist. Twist compensation keeps the minimum wheel load at about 37 N up to 60 mm (`fig_twist`).

## 5. Dynamic results (`lb_dynamic.py`, `lb_dynamic.json`)

### 5.1 Turning or crabbing on a side slope: safe slope, lifts 0 / level

| Case | a_y (m/s²) | 236 mm | 476 mm | 692 mm |
|---|---|---|---|---|
| Static | 0 | 19.2 / 31.5° | 41.6 / 43.1° | 51.6 / 51.2° |
| 0.3 m/s, R 0.5 m | 0.18 | 18.2 / 30.6° | 40.8 / 42.3° | 51.0 / 50.5° |
| 0.3 m/s, R 0.25 m | 0.36 | 17.2 / 29.7° | 40.0 / 41.6° | 50.3 / 49.9° |
| Crab at 0.6 m/s² | 0.6 | 15.9 / 28.5° | 39.0 / 40.5° | 49.5 / 49.0° |
| 0.6 m/s (driver cap), R 0.5 m | 0.72 | 15.3 / 27.9° | 38.5 / 40.0° | 49.1 / 48.6° |
| 1.38 m/s (330 rpm free speed), R 1.0 m | 1.9 | 8.7 / 21.8° | 33.4 / 35.0° | 44.9 / 44.3° |
| 1.38 m/s, R 0.5 m | 3.8 | 0 / 0° | 24.9 / 26.7° | 38.0 / 37.4° |

Typical speeds cost about 1°. Turning at free speed is unsafe on the narrow track even on flat ground.

### 5.2 Spin in place with the lifts frozen in the levelled posture (`fig_spin`)

| Track, slope | Min margin, lifts 0 | Min margin, frozen lean (at yaw) |
|---|---|---|
| 236 mm, 10° | 20.9° | 12.1° (180°) |
| 236 mm, 15° | 14.9° | 2.4° (180°) |
| 236 mm, 20° | 9.1° | tips (135°) |
| 476 mm, 20° | 16.2° | 13.8° (90°) |

During a spin, a frozen lean ends up pointing the wrong way. Either forbid spins while leaning, or spin no faster than 12 mm/s ÷ (r·tan lean), about 0.19 rad/s on the narrow track, with yaw_feedforward.

### 5.3 Entry from flat onto a 20° side slope, narrow track (`fig_entry`)

| Speed | Worst margin, 0.28 m edge | Worst margin, 1 m ramp |
|---|---|---|
| 0.30 m/s, default (holds above 0.15) | 9.08°, indefinitely | 9.08° |
| 0.30 m/s, adapting | 9.66° (0.22 s below reserve) | 12.8° |
| 0.15 m/s | 10.8° | 17.6° |
| 0.10 m/s | 12.0° | 20.2° |
| 0.05 m/s | 16.3° | 23.0° |

- The final margin is 24.6°. The 476 mm track never drops below 32.5°.
- **Recommendation:** limit slope-entry speed to 0.15 m/s or less (0.10 preferred) when the track is below about 300 mm and the side slope is 15° or more, or while the lifts are more than 10 mm from their target. The stability guard can enforce this.

## 6. Model-in-the-loop (`lb_mil.py`, `lb_mil.json`)

The real CornerLeveler node runs on a fake clock against the model plant, with a 12 mm/s lift slew.

| Case | Default leveller | Load balance (margin) |
|---|---|---|
| 236 mm, side 20° | margin 24.6°, min load 33.1 N | 24.6°, 33.1 N |
| 476 mm, diagonal 20° | 23.9° | 29.4° (lifts 0 / 2.6 / 73.9 / 77.4 mm) |
| 476 mm, 20 mm ground twist | load spread 4.2 N | 0.8 N (min load 37.4 N) |
| 476 mm, side 10°, CoG +15 mm | 36.4° | 36.4° (spread 4.2 N) |
| 236 mm, side 10°, CoG +15 mm | 31.9° (spread 9.7 N) | 31.9° |
| 476 mm flat, FL slipping 10-40 s | FL 37 → 43 N, 2 mm residual afterwards | FL 37 → 47 N, back to balanced |

- **No oscillation:** 0 lift reversals in every case. The accelerometer tilt source gives the same final postures as orientation at rest.
- **Centring is not the margin optimum** with an off-centre CoG on a slope: centring gave 30.4° against 31.9°. So the centre trim only acts below 8° of ground tilt.
- **Comparison with REPORT.md section 11** (Rubicon 11°, Gazebo):
  - There, the default leveller cut the spring spread from 32.4 to 9.7 mm and the pitch from 11.2° to 1.2°.
  - The extension keeps that behaviour (defaults are bit-identical) and adds load-space twist, margin allocation and traction shift.
  - The Gazebo comparison against section 11b is pending (section 7).

## 7. Simulation (pending; `sim/chain.sh`)

- **Tilting table** (`lb_tilt.sdf`: hinged boards under a joint position controller):
  - setups: roll on narrow and mid track, and pitch; leveller off, level, and lb (plus the fused IMU on the narrow track);
  - profile: 5° steps to 25° with 10 s holds, then 0.3°/s until it tips (uphill spring loads below 2 N for 0.3 s) or slides (more than 0.08 m);
  - metrics: guard-formula margin, spring loads, lift reversals.
- **validation_courses with motor_model:**
  - courses: side 15° and 20° (narrow and mid track), uphill 5° and 10°, pit C8, rocks C9, and a synthetic FL slip on flat ground and on 15°;
  - each run with the leveller off, level and lb.

## 8. Related work (verify every citation before submission)

- **Force-angle stability measure:** Papadopoulos & Rey, ICRA 1996.
- **Posture control of reconfigurable rovers for stability:**
  - Iagnemma, Rzepniewski, Dubowsky, Schenker, Autonomous Robots 2003 (JPL Sample Return Rover, SRR) [verify authors/venue];
  - Iagnemma & Dubowsky, Springer STAR 2004 [verify].
- **Tip-over stability with articulated suspension:** Sreenivasan & Waldron, 1996 [verify]; Moosavian & Alipour [verify]; Mann & Shiller, ICRA 2006 [verify].
- **Wheel-on-leg rovers:** Wilcox et al., ATHLETE, JFR 2007; Cordes et al., SherpaTT, JFR 2018 [verify]; Reid et al., MAMMOTH, ICRA 2016 [verify]; Grand et al., Hylos, IJRR 2004 [verify venue].
- **Wheel-legged balancing and locomotion:** Bjelonic et al., RA-L 2019; Klemm et al., Ascento, ICRA 2019.
- **Traction- and slip-aware load distribution:** Freitas et al., JFR 2010 [verify].

Novelty to claim carefully:
- a low-cost sprung swerve platform;
- load estimation from spring stroke instead of force sensors;
- margin-based travel allocation under a hard lift-stroke limit;
- quantified entry and spin limits tied to the lift slew rate.

## 9. Limitations

- **Quasi-static:** no suspension dynamics and no tyre compliance. Wheel contact is at the mid-plane; a rounded tyre moves the contact edge inward on steep slopes.
- **Friction** comes from literature values, and slide limits dominate on most surfaces.
- **No lift force sensing on the real robot.** The spring-based estimate saturates at 54.9 N (bump stop). Using stepper StallGuard as a load cue is only an idea [verify driver support].
- **Climb is motor-limited** (330 rpm motor), and leaning does not raise it.
- **IMU:** the gz IMU currently under-reads dynamic accelerations (about 30 %). Accelerometer-based tilt (tilt_source accel/auto, `/imu/data_fused`) must be re-validated after the IMU fix, so the profile uses orientation tilt.
- **Margin estimate inside the node** uses a small-angle per-axis approximation: atan(d/h) − |tilt|.
- **Wording:** "lower the downhill corners" is implemented as extending the downhill legs.

## 10. Recommendations

- **Stability guard limits:**
  - slope-entry speed ≤ 0.15 m/s (0.10 preferred) onto side slopes of 15° or more when the track is below about 300 mm;
  - no spins while leaning, or at most 0.19 rad/s on the narrow track;
  - keep a_y ≤ 0.36 m/s² on slopes (0.3 m/s at R ≥ 0.25 m).
- **Use the width hint:** widening is still the biggest single gain; leaning closes the gap on the narrow track.
- **Default leveller:** it holds above 0.15 m/s, so crossing onto a 20° slope on the narrow track at 0.3 m/s stays at 9° of margin.
