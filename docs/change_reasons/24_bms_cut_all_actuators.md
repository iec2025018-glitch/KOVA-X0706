# 24 — BMS / LV pack cut: every actuator loses power, and the stack holds

**When:** 25 Dec 2026, staged 06:55 (test lead). **Status:** INSTALLED by main 25 Dec 07:24:28 (`results/final_staged/fixes/install.sh`).
**Files:** `swerve_sim_env/scripts/roboterrain/lift_actuator.py` (base a8411c65), `masqiller_description/scripts/swerve_driver.py`
(base 6890dbb0), `masqiller_reconfig/scripts/mission_bt.py` (base 110f5e31). **motor_model.py: unchanged**, so it
does not conflict with codefix. **Test:** new `masqiller_reconfig/test/test_pack_cut.py`. **Backups:** `results/*.pre_stalecut`.

## Symptom
Risk test G3 (`risk_suite/runs/G3_bms_cut03`, initial SoC 3 %): the BMS latched at t 58.25 s (SoC 1.63 %, 9.77 V) at
the side-slope exit. The wheels stopped cleanly. But **after the cut the lifts rose 0–28 → 80 mm on all four corners
and the width narrowed 393 → 249 mm**. mission_bt kept cycling recovery/navigate with ±0.2 m/s commands for 180 s.
On the real robot every load is at 0 V.

## Root cause
- `motor_model.py` owns only the wheel motors. On the cut it sets their voltage to 0 (line 980) and zeroes the
  lift/servo/electronics power **accounting** (line 1033).
- The lift (lift_actuator.py → lift_controller), steering and width (swerve_driver → ros2_control position
  controllers) never heard of the cut and kept tracking their targets.
- The stack had no battery input: safety_supervisor is not in the reconf demo.

## Change
The signal is the **existing** `sensor_msgs/BatteryState` `/battery_state`. motor_model already publishes it at
10 Hz, with `power_supply_health = DEAD` exactly when its BMS latch is set. A real battery node can publish the same.
- `lift_actuator.py`: on DEAD the lead screws hold: no more slewing, new targets ignored, the old target dropped, so
  nothing moves when power returns. `slew()` is a pure helper.
- `swerve_driver.py`: on DEAD it captures the steering joint positions and the width arms. Its steering / width /
  wheel publishers (`_CutGate`) then send those holds and wheel speed 0 until the health is no longer DEAD.
- `mission_bt.py`: DEAD enters the existing **safety branch** (EStopHold): zero cmd_vel, `/hard_stop`, policy `hold`.
  So there are no recovery attempts against unpowered motors, and the cut is logged once.

## Why this way
- The cut is enforced where each actuator is modelled: lift_actuator is the lift plant model, and the driver is the
  only writer of the steering / width commands. motor_model would have to publish competing commands to the same
  controllers, and the last writer wins.
- BatteryState DEAD is a standard field, the same in sim and on hardware. No new topic, and motor_model is not edited.
- The safety branch already exists and is tested (E-stop). The cut reuses it.

## Evidence
- `test_pack_cut.py`, 5 tests: `slew` holds when cut; the driver gate passes when powered and holds when cut;
  `battery_dead`; an in-process LiftActuator moves, then holds after DEAD, ignores new targets and makes no jump at
  power-back; an in-process SwerveDriver captures the steering / width at the cut and releases it.
- Existing description tests 7/7; reconfig tests 50/50.
- Sim after install: G3b (`runs/G3b_bms_cut03_fix`). Cut at t 51.05 s on the 20° side slope. Within 50 ms, all three
  nodes logged the hold. For 95 s: lifts frozen at 0/54/20/47 mm, width frozen at 692 mm, x constant, BT in the safety
  branch, 0 non-zero cmd_vel. G3 before: lifts → 80 mm, width 393 → 249 mm, recovery cycling for 180 s.

## Risks
- A real battery driver that reports DEAD for a sensor glitch would now stop the robot. That is the conservative choice.
- Stepper-model lifts (`lift_steppers`) are not gated; the reconf demo does not use them.

## Rollback
`./install.sh --rollback`, or set the param `battery_topic: ''` on lift_actuator / swerve_driver / mission_bt.
