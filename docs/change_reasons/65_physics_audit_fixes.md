# 65. Physics audit fixes (1 Jan 2027)

Sim only; nothing built. One switch restores the behaviour before: env `MASQ_PHYS_FIX=0` (default 1).

## Why
Independent audit: the reconf course failed (DC lifts 0/4, slewing with noise) mainly because the solid fork side plate
collision, 13 mm above ground, dragged on the twisted ramp and 20 deg side slope. Change 62's "lifts too slow" was wrong.

## Changes (superseded values kept here)
| Item | Before (superseded) | Now |
|---|---|---|
| Fork plate collision | `fork_shape:=plate`, 13 mm clearance | `trim`, 27 mm (motor body 26 mm). `fork_shape:=plate` still selectable |
| Carrier friction | not set (about 1) | mu 0.5 (ASSUMED, plastic / aluminium on rock, wood). The fork collisions lost their names: sdformat drops link friction on named ones |
| Suspension free position | -0.016426 m (14.957 kg robot) | -0.017236 m (16.307 kg, 0.7214 kg unsprung per corner) |
| Leveller spring_ref / mass_below_lift | -0.0192053 / 2.17 kg | -0.020941 / 2.347 kg |
| Leveller | commands could outrun the lifts | rate-limited to lift speed (8 mm/s; 12 with env MASQ_LIFT_MOTOR=stepper); stops integrating 6 mm ahead of the measured lift |
| Sim drive current limit | 12 A (driver) | 5.5 A for 0.5 s then 3.7 A, as the firmware |
| urdf/masqiller.urdf | unmarked | marked STALE |

## CAD work needed
`ros2_ws/src/masqiller_description/meshes/cad_new/README.md`, "Fork side plate cut". **Collision-only change: the CAD and
visual meshes are not edited; the cut's strength is not analysed.**

## Results (reconf course out and back; DC lifts; all runs of this change)
| Run | Setup | Result | Max yaw | Sim time |
|---|---|---|---|---|
| dc1 | fixes on | all checks PASS (log-spam WARN) | 2.4 deg | 161 s |
| dc2 | fixes on | all checks PASS (log-spam WARN) | 10.8 deg | 162 s |
| dc3 | fixes on | all checks PASS | 2.6 deg | 166 s |
| real1 | datasheet noise + vibration | all checks PASS (IMU fusion confirmed) | 2.1 deg | 203 s |
| dc4_default | no env set (installed defaults) | all checks PASS | 9.1 deg | 164 s |

Kerb drive-over, scripted 0.25 m/s, lift 0, one run each (moved 1.4 m = over):

| Kerb | before (MASQ_PHYS_FIX=0) | fixed |
|---|---|---|
| 10 mm | over (1.42) | over (1.42) |
| 20 mm | stops (0.35) | over (1.41) |
| 25 mm | stops (0.35) | over (1.40) |

Nav2 with fixes on: narrow gap there and back reached (end error 0.08 / 0.37 m, min clearance 6-7 cm; first leg path
21.7 m against 18-19 m in earlier runs); open goals 2/2 reached (0.14 / 0.16 m).

## Not done / limits
- Small samples. 40 mm kerb, lifting climbs, RL skills, Yosemite, maze, 0.40 m gap refusal: not rerun with these changes.
- Stepper lifts with the fixes: not tested.
- The motor model still uses vehicle_mass_kg 14.96 for wheel inertia (16.31 kg spawned). MuJoCo / RL models unchanged.
- The data-claims rerun job's sims (ditch / stuck with height map, 1 Jan) used the OLD physics.
