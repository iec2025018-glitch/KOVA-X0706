# 63. Fixes for the hardware/firmware audit (1 Jan 2027)

An independent audit listed 19 findings. Host tests and documents only: nothing is built, no sketch or Teensy build was compiled with a real toolchain.

| # | Change | Why |
|---|--------|-----|
| 1 | Motor current = CS / 0.14, no longer divided by duty; SIL model corrected | The VNH5019 high side stays on all period, so CS is the motor current; dividing over-read it by 1/duty. **Bench confirm with a meter.** |
| 2 | Battery sag compensation uses the shunt current, else sum of duty x motor current | Summing motor currents made a low pack look healthy |
| 3 | GM37-555 is the default firmware, hardware.yaml scale and bring-up motor (520: `teensy41_520`, `drive_motor:=520`) | The default build was for the superseded motor |
| 4 | Steering 5:1 in firmware and hardware.yaml (`MASQ_STEER_GEAR=3.0` for old) | Parts list says 5:1; 3:1 code would move 0.6x |
| 5, 16 | Belts, pulleys, axles, bearings, cables, contact block, tubes added to the parts lists | Missing |
| 6, 7 | Motor limit 3.7 A sustained, 5.5 A for 0.5 s (was 6.5 A), also in the one-leg guard | 6.5 A = 14.6 kg.cm against 8 rated / 15 momentary; belt over its rating |
| 8 | Uncalibrated steering ignores targets; no velocity driving until all four are calibrated | Raw encoder 0 was taken as straight ahead |
| 9 | Lift seek needs fresh samples, backs off 3 mm, checks the calibrated zero, never saves an unverified zero | A dead motor or encoder was saved as "bottom" |
| 10 | CALIB on a lift invalidates the saved height and writes EEPROM at once | Old height restored against the new zero |
| 11 | Polarity fault brakes, stays latched until CLEAR with zero command | Coasted on a slope; cleared by any command |
| 12 | Contactor coil behind the master switch; divider moved (document) | Switch off left the motor rail live |
| 13 | One-leg sketch: parse once; NC stop button (GPIO4); 10 s command timeout | Motor could never run; then had no stop |
| 14 | Lift board: 10 ms switch debounce, fault on early switch; non-blocking serial | A glitch re-zeroed the leg |
| 15 | New split LiDAR clamps with pinch bolt (`lidar_*_v2`) | 0.9 mm wall, nothing held the tubes |
| 17, 18 | BRINGUP, model README, power document updated | Stale |
| 19 | motor555_strap_v2; motor_board sketch marked obsolete; divider moved | |

Host tests after: core 85/0, motor protections 9/0 and 3/0, drive safety 44/0, link 223/0, stepper encoder 38/0 (vectors regenerated at 5:1), lift_core pass, current guard 12/0, battery watch 2/0. The core tests built for the 555 give 1 failure (wheel speed 4.84 for 5.0 rad/s, because the test plant is the 520 motor); the unchanged firmware failed the same check (4.64).

**Not fixed**
- No hardware watchdog on the Teensy. PONG does not report the motor variant.
- The URDF LiDAR default is still the front post (no printable part): not changed here, sim audits were running.
- The sim still limits drive motors at 6.5 A, so its climbing and kerb results use more torque than the firmware now allows. Sim `stuck_escape` still uses 4.5 A; a real robot needs 2.8 or less.
- The Jetson supervisor's fallback battery estimate (used only without a pack reading) still adds motor currents. `teensy_sim.py` still models the 520 and the old battery estimate.
- 5:1 has no CAD pulley, bracket or belt length. A jam can still pass as the lift bottom (no bottom switch in the stepper design).
