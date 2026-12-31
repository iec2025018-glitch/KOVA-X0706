# 60. Motion: 5:1 steering default, one-leg motor profile, 555 protections (31 Dec 2026)

Nothing here has been run on hardware.

## Changed default: steering 3:1 -> 5:1 (user approved, after test)
Why: the steering torque check (change 45) found too little margin at 3:1. Test with the stepper model on, same
sequence, module turns at standstill included (`cmd_tracking/track.py` suite `steer`):

| | 3:1, 1.2 A | 5:1, 1.4 A |
|---|---|---|
| flat: average error | 1.61 deg | 1.46 deg |
| 20 deg slope: average error | 1.90 deg | 1.48 deg |
| lost steps (slip events) flat / slope | 351 / 263 | 0 / 0 |
| worst error at the end of the slope run | 49.4 deg | 24.3 deg (normal rate-limited turn) |

The 3:1 lost steps come from the model (assumed pull-out curve), not from a bench test.
What changed: `masq_motor_profile.DEFAULT_STEER_GEAR='5'` (stepper model config and steering joint torque limit
1.2 -> 1.72 N m). **3:1 is superseded, not removed**: `steer_gear:=3` or `MASQ_STEER_GEAR=3`.
Not changed: the real-robot values (hardware.yaml steer scale 1527.887 and firmware `STEER_USTEPS_PER_RAD` are still
3:1; for a 5:1 build they become 2546.479).

## Opt-in: `motor_profile:=oneleg`
Steering 5:1, lift 25GA-370 DC motor + encoder (`lift_dc.py`), width 3:1 (45 N per arm, estimate), drive GM37-555.
- Lift PID (`masqiller_tests/pid/lift_tune.py`): kp 1.0, ki 2.0, kd 0.12, kv 0.076; worst phase margin 51.7 deg, gain
  margin 16.8 dB. PROVISIONAL: the motor numbers are assumed (no datasheet). Target ramp added because a sudden stop
  drew 2.2 A in the model (stall 1.5 A).
- Speed is 8 mm/s, not 12: 400 rpm on a 2 mm screw cannot hold 12 mm/s under load. About 40 of 162 loaded
  uncertainty corners miss at 8 mm/s (weak motor, low battery); all reach within 0.16 mm at 4 mm/s.
- Sim: lift 80 / 40 / 0 mm exact, overshoot 0.1 mm, 7.8 mm/s, 16.9 N per leg, peak 0.58 A. Full drive sequence: wheels
  exact to 15 rad/s, width reaches +108 / -120 mm at 37-44 mm/s, no lost steering steps.
- First run subtracted the sim's 150 N friction from the lift load and so saw 0 N; fixed and re-run.
  `stepper_model.py` has the same subtraction for stepper lifts (not changed here).

## 555 drive motor in the control code (all opt-in)
Firmware build `teensy41_555`: 836 counts/rev, 6.5 A per-motor limit, over-current values equal to the existing
`masqiller_safety` gm37_555 profile. Host tests 74 + 7 + 3 pass. Real robot bring-up `drive_motor:=555` (wheel scale
133.0535, supervisor profile); `terrain_proprioception.launch.py drive_motor:=555`. stuck_escape on the 555 needs
`escape_params '{"stall_current": 4.5}'` (assumed). Calibration tools need `--counts-per-rev 836`.

## One-leg rig current guard
`firmware/oneleg_esp32_bts7960/`: ESP32 + BTS7960 drive current limit and stall cutoff; logic host-tested (10/10),
sketch not compiled for ESP32. Lift load calculation and bench test: `docs/LIFT_MOTOR_LOAD.md`.

## Regression with the new default
Full flat sequence, default launch (ideal servo, `motor_model:=true`), against the change-51 run: body speeds the same
(0.6 m/s, 0.3 strafe, 1.0 rad/s spin), largest steering error per segment the same or smaller, peak pack current
similar. No step got worse in a way that matters (width_max peak current 6.1 -> 11.7 A, one segment, not explained).
