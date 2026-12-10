# A5 bench procedure: one wheel corner (JGB37-520 gear motor)

Goal: measure R, Ko = Kt·N, I0, gearbox efficiency eta, output-side inertia J (gives the rotor inertia and the
mechanical time constant), and the thermal R_th / C_th. Then run `fit_motor.py` and paste its `bench_fit` block
into `config/masqiller_models/motor_model.yaml`.

## Setup
- One corner module: motor + gearbox + wheel, wheel **off the ground** (corner clamped to the bench).
- Bench supply 0-12 V (current limit 2 A), or the real motor driver plus battery. Log **at the motor terminals**:
  - voltage (a divider into an ADC, or a USB DMM with logging);
  - current (INA219/INA226 shunt in series, at least 100 Hz);
  - wheel speed (the motor's Hall encoder; convert counts to rad/s at the output shaft);
  - all at >= 100 Hz, with one common time base (e.g. one microcontroller sampling all of them).
- Torque (needed for eta): a drum on the wheel shaft (or use the wheel itself, r = 0.040 m) winding up a string
  with a hanging mass m. Load torque = m · 9.81 · r_drum. A load cell on a lever arm also works and is needed
  for the stall rows.
- Temperature: a thermocouple taped to the motor can (a winding temperature is better if you can get one).
- Write the CSV with these columns: `time, voltage, current, wheel_speed, torque, temp`. Use SI units; torque is
  + when it opposes the motor. Leave out the torque or temp columns if you did not measure them.

## Sequence (one CSV, ~5 min)
1. 1 s at 0 V. This gives the sensor offsets; zero them before logging.
2. No-load voltage steps, 1.5 s each: 3, 6, 9, 12, 6, 0, -6, -12, 0 V.
   - These fit Ko and I0, and their step responses give the no-load time constant.
   - Use a fast supply or the driver at a fixed PWM duty. Log the duty times the battery voltage as `voltage`.
3. Load steps at 12 V: drum masses giving 0.04, 0.08 and 0.12 N·m.
   - Run 1 s with no load, then 1.5 s with the load. Stop before the string runs out.
   - These fit eta and give the slope of the torque-speed line.
4. Stall, short (rotor locked by hand or by the lever on the load cell): 0.6 s at 2 V, then 0.6 s at 4 V.
   - Never stall at 12 V for more than 1 s: 1.2 A × 12 V is about 14 W into a small can.
   - This pins R and checks the stall torque. Read the stall torque on the load cell.
5. Thermal, optional: stall at 4 V for 60-120 s with the can thermocouple, then 0 V for 120 s.
   - This fits R_th and C_th. Stop if the can goes over 80 °C.
6. Repeat for one more corner if you can. Production spread between motors is typically ±10 %.

## Fit
```
python3 fit_motor.py bench.csv --ratio 30          # ratio of the fitted variant (30 = 200 rpm)
python3 fit_motor.py --selftest                    # synthetic check of the fitter itself
```
The output reports:
- R, Ko, the brush drop Vb, I0 and the viscous term, eta, J and the derived rotor inertia;
- no-load tau_mech, from the model and from the direct step fits (these two should agree within ~20 %);
- R_th and C_th;
- a `bench_fit:` YAML block.

Paste that block under `variants:` and set `variant: bench_fit`. Add the printed Vb to `driver_drop_v`.

Separately, record these motor_model.yaml placeholders:
- `driver_resistance_ohm`: the voltage across the driver at a known current;
- `current_limit_a`: the firmware or driver limit;
- the battery `capacity_ah`, `r0_ohm` (the voltage step when a 2 A load is switched on) and `initial_soc`;
- `electronics_w`: measure the idle power of the whole robot.
