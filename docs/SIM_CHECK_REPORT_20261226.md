# Masqiller sim check, night of 25-26 December 2026

## The one thing to check first
The CAD meshes of all four wheel forks have a side plate **13 mm above the ground**, running from 2 cm behind the wheel axis to 11 cm
ahead of it (7 cm ahead of the tyre). It had **no collision shape**, so the sim let it pass through kerbs.

| Same test, new random seeds | Plate not solid (as before) | Plate solid |
|---|---|---|
| 40 mm kerb, one-wheel-at-a-time climb | 5 of 5 | **0 of 5** |
| 80 mm kerb, 160 mm lifts | 4 of 5 | **0 of 3** |
| Our ROS stack, drive over a 20 mm kerb | passes (1.42 m travelled) | **stops at the kerb (0.38 m)** |

If the real fork matches the CAD, **every kerb result so far is too good**: ours (including the RL 40 and 60 mm climbs) and the partner's.
Those RL and scripted kerb runs were not repeated with the plate. The MuJoCo training model has the same gap.

**To check on the real part:** the height of the lowest point of the fork ahead of the wheel, and whether it sits beside the tyre.
The plate is now an opt-in switch (`fork_collision:=true` / `MASQILLER_FORK_COLLISION=true`), **off by default**.

## Checklist

| # | Item | Result | Measured |
|---|---|---|---|
| 1 | Real-time factor | **PARTIAL** | flat, no sensors: 1.00 at rest, 0.97 driving. All sensors: 0.56. Yosemite: 0.17-0.18. Other tests were running (load about 15) |
| 1 | Drop 5 and 10 cm | **PARTIAL** | no jitter, returns to the same height, tilt 0.02 deg. Springs **hit the upper stop (9.5 mm) even from 5 cm** |
| 1 | Collision shapes | **FAIL** | body, 4 lift carriages, 4 wheels only. Telescopic stages and arms (0.15-0.43 m high) have none. Fork plate: opt-in now. No STL used as collision |
| 1 | Mass and centre of mass | PASS | 16.31 kg with electronics, 15.68 without; CoM about 0.17 m up, centred; all inertias physically valid |
| 1 | Friction surfaces | **PARTIAL** | low-friction push test passes. Slip detector sees mu 0.5, but calls very low mu, ditch and hanging "blocked", misses split mu; 4 false alarms on 15 deg in replay (0 live) |
| 1 | Belly contact, force/torque, PlotJuggler | **NOT DONE** | these sensors exist only on the old test rig, not on masqiller |
| 2 | Materials | NOT VERIFIED | per-link masses, wheel friction 1.0; never compared with real parts |
| 2 | Motors and weight | PARTIAL | 0.3 m/s tracked 100 %; 0.8 m/s gives 0.60 (driver limit 15 rad/s); slopes 5-20 deg climbed at 0.30 m/s, 2.9-4.2 A. 25 deg and a payload sweep not run |
| 3 | Width change | PASS | track 0.236 / 0.476 / 0.692 m, all stages move; odometry error at most 1.1 % at every width |
| 3 | Self-collision during travel | NOT TESTED | cannot be: the arms have no collision shapes |
| 3 | Tipping on a 25 deg side slope (standing) | PASS | narrow: 6.7 deg roll, springs at both stops; wide: 0.9 deg; no tip |
| 3 | Suspension | PARTIAL | 1910 N/m, 67 Ns/m (not 2200); travel -25 to +9.5 mm; little room upward |
| 4 | Forward, reverse, crab, diagonal, spin | PASS | 99-100 % of command |
| 4 | Steering limit and angle flip | PASS | limit is +-90 deg with wheel reversal (not +-135); heading error at most 1.6 deg, body twist at most 1 deg |
| 4 | ros2_control / teleop / twist_mux | PARTIAL | ros2_control and keyboard teleop work; there is **no twist_mux** |
| 4 | Rough terrain | PARTIAL | 5-20 deg ramps and Yosemite load test pass; 15-25 deg bumps by hand not done |
| 5 | Soft ground | PARTIAL | sinking at most 0.3 mm on Yosemite soil, so compliance is barely visible |
| 5 | Wind | PASS | 83 N side force: ~~0.3 mm drift~~ **[Corrected 1 Jan: 0.1 mm drift in the logged run (night25/regress_full.log)]**, 3 deg roll. The sim tyres have no sideways give, so real drift will be larger |
| 5 | Temperature (computed from the motor model) | PARTIAL | peak wheel torque 1.55 N m at 25 C, 1.49 at 45 C, 1.10 with a 120 C winding. 3.5 A held reaches 120 C in 82 s (datasheet rating 1.4 A). Thermal constants are placeholders. **[Checked 1 Jan: 82 s and the 120 C torque (1.10) reproduce from the model. 1.55 / 1.49 N m do NOT: no script was saved, and the model's datasheet stall torque is 1.89 N m at 25 C and 1.68 at 45 C. Since 1 Jan the sim also limits current to 5.5 A for 0.5 s, then 3.7 A, which lowers the usable peak.]** |
| 6 | IMU | - | already in the sim. Base physics is good enough for flat ground; do not rely on kerb or obstacle results until the fork is settled |

Not this robot: NEMA 17 steering, JGB37-520 drive, `/chassis_width_cmd` (ours is `/track_width_offset`).

## Partner's claims

| Claim | What I found |
|---|---|
| Training went to 60 mm kerbs, not 30 | **Confirmed** from logs and code. Report corrected |
| 40 mm climb with own sensors | **Reproduced** on new seeds: 5 of 5, two steps 3 of 3, driving straight 0 of 3. But see the fork plate |
| 80 mm with 160 mm lifts | 4 of 5 on new seeds. Same warning |
| Gazebo jammed wheel | **Reproduced**: 12 of 12 found in 0.56-0.6 s, 0 false alarms |
| Our 60 % rule misses jams uphill | **Not reproduced** in our ROS stack: the healthy wheels kept 100 % speed up to 15 deg, and 0.6 and 0.3 gave identical results. Unchanged |
| MuJoCo numbers (91 of 100, grip) | not re-run |

## Fixed tonight
1. `fault_detector.py` **crashed on startup** (`self.timers` is reserved in ROS 2 Lyrical), so it never ran on this ROS version. Renamed.
   After the fix, jam on 5-15 deg: front wheel found in 0.23-0.27 s, rear wheel in 0.7-2.6 s, 0 false alarms.
2. Fork plate collision added as an opt-in switch. Default model is unchanged.
3. Report line "training used kerbs <= 30 mm" corrected to 20-60 mm.
4. `tests/masqiller_tests/drive_manual.sh` added for hand driving.

## Not fixed
| Problem | Why |
|---|---|
| Jammed wheel on flat ground keeps turning (found 1 of 3, late) | the sim holds a jam with at most 1.5 N m (the URDF wheel effort limit); skidding a loaded wheel needs about 1.6 N m |
| Arms and telescopic stages pass through objects | need CAD-based shapes; adding them changes behaviour, so decide after the fork |
| Springs bottom out on small drops | a spring choice (9 mm of upward travel); needs a hardware decision |
| Slip detector confuses cases | needs tuning on recorded data |
| Yosemite runs at about 0.2 x real time | terrain size and soil plugin on this laptop |
| Regression: 28 fails | 19 are old expectations (old motor, 2D lidar now off, wind roll), 9 are the slip detector's latency rows. Baselines not rewritten |

## Can you drive it now?
**Yes, on flat ground:** `~/swerve_metrics/masqiller_tests/drive_manual.sh` (add `FORK=1` for the solid plate).
It opens one Gazebo window and takes keys in the same terminal. It was checked headless, not with the window.
**Not yet for judging kerbs or obstacles.**

## Later the same night
- The fork side plate is now solid by default (`fork_collision:=false` for the old model).
- Sensors were checked against known geometry: see `SENSOR_AUDIT_20261226.md`.
