# G3 BMS cutoff (25 Dec 05:10, test lead; no live code changed)
Run: risk_suite/runs/G3_bms_cut03 (initial_soc 0.03). Cut latched at t 58.25 s, x 18.23 (side-slope exit), SoC 1.63 %, 9.77 V.
OK: the wheel drive stops cleanly (V = 0 to the wheel motor model), no roll-back, robot upright, 0.6 mm/s creep.
BUG (sim fidelity): swerve_sim_env/scripts/roboterrain/motor_model.py
  :980  V = 0.0 if self.bat.cut else self.bat.v        -> wheels only
  :1033 if self.bat.cut: p_w = p_servo = p_lift = p_el = 0.0   -> only the power accounting
The lift (lift_actuator.py + lift_controller), width (width_controller) and steering controllers keep tracking their targets,
so after the cut the lifts went to 80 mm on all 4 corners and the width narrowed 393 -> 249 mm. On the real robot all of
these are at 0 V (and so is the compute).
Proposed fix (opt-in param bms_cut_all, default true for exhibition sims):
 - motor_model publishes the latch (it already has bms_cut in /motor_model/state); lift_actuator.py and the width/steer
   command path (the driver or a relay) hold the current position (zero-velocity command) once bms_cut is seen;
 - optionally end the stack (simulated brown-out) or flag it to mission_bt as 'power_lost' -> IDLE, no recovery loop.
Stack gap: the reconf demo stack has no battery input (safety_supervisor not launched), so it drove 0.75 m/s at 3 % SoC
and kept running recovery after the cut. Add safety_supervisor (battery stage warn/limit/stop) to the demo, or a
low-SoC derate in mission_bt.
Validation: rerun the G3 recipe (queue_final.sh): expected lifts/width frozen after the cut, BT idle, no cmd rocking.
