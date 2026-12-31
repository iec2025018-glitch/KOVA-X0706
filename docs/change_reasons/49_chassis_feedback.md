# 49: Chassis feedback (measured width + correction, leg height sensors, stuck reports), opt-in

One switch: `chassis_feedback:=true` on spawn_masqiller.launch.py **and** reconfig.launch.py, or env
`MASQ_CHASSIS_FEEDBACK=true`. Off by default: no node, no remap, no behaviour change.

## Why
The real width stepper has no feedback; a blocked or slipping arm went unnoticed. The user asked for measured width,
automatic correction, leg heights and a report (with a proposed action) whenever an actuator does not follow.

## What
- `chassis_supervisor.py` is the last filter before the driver for width and cmd_vel.
- Width: the policy reads `/chassis/width_measured`. Blocked: hold, back off 10 mm, retry, 3 times, then latched fault
  holding where it is. Slip (motor there, sensor not): trim up to 30 mm, 3 times, then fault. Sensor fault: hold.
- Leg height: `leg_height_sim.py` -> `/chassis/leg_height` (no URDF change, no mass). Cross-checked against the joint.
- Lift / steer / wheel not following: rover held. Reports on `/chassis/report` (commanded, measured, why, action).
- Commander answers on `/chassis/ack`: `ignore <part>`, `hold <part>` (default), `reset`. Suspension is passive: no command.

## Tests
- Offline: `test_chassis_feedback.py` 7 pass (blocked, slip, sensor faults, ack), width sensor tests pass.
- Sim (flat world, `tests/masqiller_tests/chassis_feedback/`, run3.log): widen / narrow measured within 0.6 mm, lifts
  60 mm read 59.1-60.5 mm, no false reports. Two walls: arms stopped at 0.541 m of 0.676 m commanded, 3 retries, latched
  FAULT, `ignore width` released the rover with width held, `reset` + home worked.
- Found and fixed in sim: sensor fault latched at startup (zero clock stamp); false wheel reports during blocked width.

## Limits
- Not tested in sim: a jammed lift, steering or wheel, belt slip (offline only for width slip; lift/steer only the
  stuck timer). Never on hardware; firmware does not do any of this yet.
- Detection takes 1.5 s; the sim arms can push at up to 300 N in that time. The supervisor cannot limit force: the real
  stepper needs a driver current limit.
- Sim sensors are derived from joint states, so they can only disagree through injected faults. Leg sensor accuracy
  (+-0.5 mm) is assumed, no part chosen.
- A held rover stays held until the commander answers; with the mission tree this can conflict with its own recovery.
