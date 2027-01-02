# 71. Retests with the current defaults, and claim checks (1-2 Jan 2027)

Sim only. Scripts, per-run verdicts and `done.txt` (one line per run, with the git hash it ran on):
`tests/masqiller_tests/retest91/`. Other jobs were committing code during these runs; check the hash per run.

## Why
Change 65 altered the physics (fork plate cut, friction, current limit) and many tests had not been rerun. Several
older claims had also never been rechecked.

## Claim checks (corrected in place, old text struck through; commit f504de37)
| Claim | Result |
|---|---|
| RTF invariance R4/R5 "PASS" | not shown: R4 failed no_false_stop, and the two ran different code |
| F2b "2.3 m blind instead of 5.3 m" | unlike periods; 3.0 vs 5.3 m (whole freeze) or 2.3 vs 4.6 m (from the cap) |
| Wind "0.3 mm drift" | logged value 0.1 mm |
| Temperature torque 1.55 / 1.49 N m | not reproducible (1.10 at 120 C and 82 s do reproduce) |
| 300 N width "cannot widen back" | one arm of two |
| Pipes "5 of 7" | one is a museum photo of smoking pipes; 4 of 6 relevant |
| 0.40 m "clean refusal at once" | refused after 61 s and 11.4 m of driving |

Reproduced: steering torque table; width course table; path planning tables (changes 50, 54, and 55 apart from the
refusal row); rock false stops 36 -> 2 (rerun with the pre-change core); grass 17 -> 4 (from the saved replay CSVs, not
regenerated); R11/R12 profile (the commits between them touch only RL skill files); detections of people, chairs, dog,
bicycle, car, and about 200 ms per frame.

## Retests (first stage)
| Run | Setup | Result |
|---|---|---|
| kerb40 fix on / off | 40 mm kerb, scripted drive-over, lift 0 | stops / stops (0.35 m) |
| real1 | noise + vibration | killed part way by a session end: no result |
| real1b, real2b, real3 | datasheet noise + vibration, DC lifts | 3/3 all checks PASS, IMU fusion confirmed; max yaw deviation 9.9 / 2.3 / 2.6 deg |
| step1, step2, step3 | stepper lifts, noise off | 3/3 all checks PASS (log-spam WARN in each). step1/2 at d3e0aee4 (front post, no side guard), step3 at 662c8106 (rear post). Lift load in sim changed with b37375ee, so all three include it |

A reboot at 07:08 killed the queue during the maze run; the remaining runs restarted with `queue3.sh` (rear LiDAR post, side drop guard default on).
