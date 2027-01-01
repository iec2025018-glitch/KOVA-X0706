# 62. New motor defaults in the simulation (1 Jan 2027)

> **Note added 1 Jan (audit): all Gazebo driving results on the reconfiguration course, combined Yosemite and meadow courses use the simulator's true position** (`demo_reconf.py` publishes `/odom_gt` and TF from the sim pose; the height map uses it). There is no position estimation in these runs. They also drop sensors: the three IMUs, all ToF (so **no cliff sensing**), the 2D lidar and, except in the meadow runs, the rear camera; the leveller is off. Read every pass/fail below with that in mind.


**Why:** the user asked for the motors to be replaced for real, not only offered as options.

## What changed (simulation only)
| Motor | Before (SUPERSEDED, still available) | Now (default) | Switch back |
|---|---|---|---|
| Drive | ideal wheels unless `motor_model:=true` | GM37-555 motor + battery model on (`motor_model` default true; variant was already the 555) | `motor_model:=false` or `MASQ_MOTOR_MODEL=false`; old 520: `motor_variant:=jgb37_520_12v_330rpm` |
| Lifts | NEMA17 stepper, 12 mm/s | 25GA-370 DC + encoder, 8 mm/s (`lift_dc.py`; motor numbers ASSUMED) | `lift_motor:=stepper` or `MASQ_LIFT_MOTOR=stepper` |
| Steering | 3:1 | 5:1 (already changed in 60) | `steer_gear:=3` |
| Width | unchanged | unchanged | |

Follow-on changes: `stepper_axes` default is now steer only (steer,lift with the stepper lift); `reconfig.launch.py` and the
test stacks use `h_rate` 0.008; stuck-escape lift timeout 9 -> 13 s; calibration lift wait 12 -> 8 mm/s; stuck detector
launch gives the 555 values in sim (these are not read by the normal sim torque path, so they change nothing there);
shutdown traceback in `lift_dc.py` fixed.

## Tests
Tracking (flat full, flat lift, 10 deg slope; one run each, new vs old): wheel, body, steering and width results match.
Lifts: 7.8 vs 11.8 mm/s; 80 mm takes about 10 s instead of 6.6 s.

**Reconf course, out and back, 300 s limit: the new default is clearly worse.**
| Run | Lifts | Outbound leg done at | Result |
|---|---|---|---|
| C1_clean_reg (31 Dec) | stepper | 85 s | full PASS |
| M62_old | stepper | 83 s | FAIL (stall on return, wild motion) |
| M62_old_p520 | stepper | 85 s | full PASS |
| M62_new | DC | never | FAIL (stall x 15.9) |
| M62_new2 | DC | 181 s | FAIL (wild motion, not back in time) |
| M62_new_p520 | DC | 235 s | FAIL (false stop, wild motion, not back) |
| M62_new_p520b | DC | never | FAIL (stall, wild motion) |

(`_p520` runs used the old stuck-detector values; those are unused in this path, so they count as ordinary repeats.)
DC lifts: 0 of 4 passed. ~~Likely cause, NOT proven: at 8 mm/s the leveller and width/height rules cannot keep up on the twisted ramp and side slope. Options: a 600 rpm lift motor (12 mm/s), slower driving there, or stepper lifts. The stepper runs also vary (one of two failed this session), and the sample is small.~~

**[Corrected 1 Jan, change 65: that cause is wrong. The failures were mainly the fork side plate (13 mm clearance) dragging on the ramp and side slope; 8 mm/s made it worse. With the plate cut the DC lifts pass the course 3 of 3.]**

Not tested: kerbs, noise + vibration, Nav2, Yosemite with the new defaults. The RL policy was trained with faster lifts
and was not retrained. Scripts that build their own nodes outside the patched stacks may still assume 12 mm/s.

## What a real build needs (robot defaults NOT changed)
555: `pio run -e teensy41_555`, `drive_motor:=555`, measured counts/rev. DC lifts: 4 motors with encoders, 4 DRV8871,
the ESP32 lift board (skeleton only: not compiled, not linked to the ROS plugin), limit switches. 5:1 steering: scale
2546.479 in `hardware.yaml` and firmware.
