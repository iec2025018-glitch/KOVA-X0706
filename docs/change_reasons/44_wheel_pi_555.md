# 44: Provisional wheel-speed PI gains for the 555 motor (31 Dec)

**UNTESTED ON HARDWARE.** Datasheet constants only; re-tune after one motor is bench-tested.

## Why
The firmware had PI gains only for the JGB37-520 motors. The chosen motor is the GM37-555PM 1:19.

## What changed
- `masqiller_tests/pid/`: `tune.py` lists the 555 variant; `wheelsim.py` uses 16.31 kg for it (520 variants keep 14.96 kg);
  `gen_gains.py` skips untuned combinations (555 + L298N); new `tune555.py` tunes only the 555 and adds it to
  `results/summary.json`. Backups in `~/swerve_metrics/pid_backup_pre555/` (local only).
- `gains.h` (tuner and firmware copy): new `MOTOR_VARIANT 4` (555, VNH5019 only). The default stays 0 and the 520 numbers are identical.
- `tune555.py` uses its own gain search: the shared one stopped at a single borderline point (phase margin 44.9 deg at
  wn 4.2) and returned a low-speed proportional gain of 0.

## Result (simulated wheel model, VNH5019, 1000 Hz loop)
- Low-speed set Kp 1.236, Ki 13.593; high-speed set Kp 1.962, Ki 27.882.
- Worst-case margins over R, Kt, efficiency +-30 %: phase 47.8 deg or more, gain 6.0 dB or more (targets 45 deg, 6 dB).
- Nominal: ramp overshoot 2.7 %, 5 deg slope speed dip 7.6 % (recovers in 0.13 s), speed ripple at 0.05 m/s 0.2 %.
- Worst of 27 corner/battery cases: overshoot 6.8 %, uphill dip 16 %, downhill dip 25 %.
- Host tests: 74 passed; gains.h identical to the tuner copy; variant 4 compiles.

## NOT done: must be fixed before selecting MOTOR_VARIANT 4 on a real robot
1. `fw_config.h` `WHEEL_COUNTS_PER_REV` is 44 x 18.8 = 827; the 555 1:19 needs 836 (assuming an 11 PPR encoder).
   `hardware.yaml` wheel `scale` likewise.
2. **The 6.5 A current limit is not enforced anywhere in the firmware.** Simulated peaks: 7.9 A on a full speed reversal
   (no slew limit), 8.0 A at stall with full duty; 1.5 A on a ramp, 3.3 A on a kerb.
3. The firmware over-current protection is still set for the 520 (`SafetyConfig` i_cont 0.8 A, i_peak 5 A for 20 ms,
   winding thermal model). A 555 at its 1.4 A rating would latch OVERCURRENT in about 1.5 s.
4. The load observer gain (DOB_GAIN 0.5) was only checked for robustness on the 520.
5. No Gazebo run: the sim does not execute this PI loop, so sim behaviour is unchanged.
