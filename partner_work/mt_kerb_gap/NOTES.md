# Why `mt` gets past 40 / 60 mm kerbs in the full Gazebo runs but not in our MuJoCo kerb test

**Read this first (26 December):** the CAD wheel fork has a side plate 13 mm above the ground that none of these tests had
(found in `docs/SIM_CHECK_REPORT_20261226.md`). With it solid, the final climb code got **0 of 6 on a 40 mm kerb in Gazebo** (`wheel 1 not high enough`), but 35 of 40
in MuJoCo (37 of 40 without it). Why the two differ is not known yet. Until the real part is measured, do not rely on the kerb results below.

26 Dec 2026. Policies unchanged. Nothing in the kit was changed.

## Finding
The two tests ask different questions, and the test setup explains most of the gap.
1. **40 mm: the climb is real.** Our test starts at rest 0.45-0.70 m before an 8 m wide kerb, on random grip. The full runs start the
   skill with the wheels at a 1.6 m wide, 1.0 m deep slab with grip 0.8. With that setup `mt` passes 57 of 200 in MuJoCo instead of
   11 of 200, and 11 of 20 in Gazebo. No single change does it; the start at the kerb matters most, once the grip is good.
2. **60 mm: "climbed" is not the right word.** The run score is distance along the lane only (`max u`), so cutting a corner or driving round
   the end of the slab also counts. In MuJoCo 20 of 200 pass and none ever had all four wheels on the slab. In Gazebo 6 of 20 pass:
   5 without a wheel on top, 1 over it.
3. **`mt` better than `mt_fixtip` was not reproduced.** In the partner's setup at 40 mm: MuJoCo 57 against 74 of 200 (p 0.09), Gazebo 11
   against 11 of 20. The full runs are few, and one `mt_fixtip` run also got past 40 mm (progress log: RL ok, u 26.8).

How sure: setup effect in MuJoCo, very (p < 1e-8, two seeds). Same direction in Gazebo, fairly (11/20 against 4/20, p about 0.05).
Not settled: why the full runs get past 40 mm every time when one try succeeds about half the time. Up to five tries per run would fit, untested.

## MuJoCo, passed of 100 (30 s, 555 motor, `gap_test.py`)
"over" = passed and every wheel was on top at some moment. Seed 777 unless said.

| Arm | mt 40 | over | fixtip 40 | over | mt 60 | fixtip 60 |
|---|---|---|---|---|---|---|
| A our test, 555 motor only | 5 | 5 | 1 | 1 | 0 | 0 |
| B = A + slab shape | 13 | 4 | 12 | 2 | 1 | 0 |
| C = A + start at the kerb | 7 | 7 | 10 | 10 | 0 | 0 |
| F = A + grip 0.8 | 8 | 8 | 3 | 3 | 0 | 0 |
| M = A + velocity-servo wheels, 1.5 N m | 3 | 3 | 3 | 3 | 0 | 1 |
| N = A + no height map | 7 | 7 | - | - | - | - |
| **Y = B + C + F + M** | **34** | 24 | **34** | 25 | **13** (0 over) | **10** (0 over) |
| Y without the slab shape | 29 | 29 | 27 | 27 | - | - |
| Y without the start at the kerb | 10 | 9 | 22 | 7 | - | - |
| Y without grip 0.8 | 20 | 11 | 17 | 10 | - | - |
| Y without the servo wheels | 55 | 36 | 47 | 35 | - | - |
| A, fresh seed 4242 | 6 | 6 | 4 | 4 | 0 | 0 |
| **Y, fresh seed 4242** | **23** | 18 | **40** | 30 | **7** (0 over) | **16** (0 over) |

The motor drive is not the reason: servo wheels alone do nothing, and taking them out of Y raises the rate.

## Gazebo Sim (DART), 20 seeds each, one 30 s try (`gz_kerb.py`)
Robot URDF without the ROS stack, mission logic, real terrain or grass. Observation noise and delays as in MuJoCo.

| Setup | Policy | Kerb | Passed | over | part | around |
|---|---|---|---|---|---|---|
| ours: wide kerb, start back, 555 motor | mt | 40 | 4 | 4 | 0 | 0 |
| partner's: slab, start at it, servo wheels | mt | 40 | 11 | 9 | 2 | 0 |
| partner's | mt_fixtip | 40 | 11 | 6 | 4 | 1 |
| partner's | mt | 60 | 6 | 1 | 0 | 5 |

Grip is 0.8 in all of these, so the "ours" row is not the random-grip arm A.

## The four recorded `mt` runs (judged by eye from the videos)
| Run | max u | 40 mm slab (u 25.6-26.6) | 60 mm slab (u 27.8-28.8) |
|---|---|---|---|
| steps_cpu_final_rec | 31.25 | drives up at an angle, leaves over the side (t 20-24 s) | driven past in the dirt beside it |
| steps_cpu_final_rec2 | 29.82 | up at an angle, off the side (t 14-19 s) | up at an angle, off the side (t 46-51 s) |
| steps_cpu_fix_rec | 28.12 | round the end, through the grass (t 16-35 s) | ends at its corner; never past it |
| steps_cpu_fix_rec2 | 28.38 | up at an angle, off the side (t 16-20 s) | some wheels on it, off the side; not past it in the part viewed (to t 124 s) |

So: 40 mm driven onto in 3 of 4 and round in 1; 60 mm mounted clearly in 1 of 4. The fifth run (steps_handover_mt) has no video or trace in the repo.

## Differences
| Item | Full Gazebo runs | Our kerb test | Tested |
|---|---|---|---|
| Kerb | separate slabs 1.6 m wide, 1.0 m deep | 8 m wide, stays high | B |
| Start | wheels at the kerb, after the scripted drive | at rest, 0.45-0.70 m before | C |
| Grip | 0.8 | random per surface | F |
| Wheel drive | velocity servo, 1.5 N m; motor model limits the speed | 555 DC motor with gear losses | M (without the speed limit) |
| Motor mix | 555 | 67 of 100 are 555 | all arms use 555 |
| Height map | from the sensors, can be missing | exact + noise | N |
| Engine | DART | MuJoCo | `gz_kerb.py` |
| Tries | up to 5 x 30 s, scripted moves between | one of 30 s | no |
| Score | distance along the lane | goal line, kerb cannot be passed at the side | wheels tracked in all arms |
| Lift speed, lift range, steering limit | 12 mm/s, 80 mm, 3 rad/s | same | - |
| Policy file | not in the repo | md5 61526fce... (mt), 6fd81579... (mt_fixtip) | cannot compare |

## Not tested
Several tries in a row (arms T, X in the script) and a wide 1 m deep kerb (W); the approach at speed; start lift / width left by the
scripted controller; the full ROS stack and terrain; 80 mm. MuJoCo and Gazebo starts at the kerb are at rest.

## Mistake corrected on the way
The first version of the "start at the kerb" arms could place a turned front wheel up to about 4 cm inside the kerb. Those results were
dropped and rerun with a clear gap; only the rerun is shown.

## Questions for the partner
1. Is your `mt/best_policy.npz` md5 61526fced82c481cd952fd8baf45be1d?
2. Can you share `reconf_trace.csv` for the five mt runs, or the sideways position while u is 25.6-28.8?
3. Can the kerbs be made as wide as the drivable area, or the pass rule also need the wheels on the kerb?
