# Is the 25GA-370 strong enough for a lift? (31 Dec 2026)

Short answer: **strong enough on paper for the robot's own weight, not proven, and short of margin in the worst
case.** The cheap 25GA-370 has no datasheet, so its strength has to be measured (bench test below) before buying four.

## Load on one lift screw
Masses from the URDF (`masqiller.urdf`, 15.68 kg) plus 0.63 kg of electronics = 16.31 kg with GM37-555 drive motors.
Everything below the four lift joints is 4 x 2.35 kg, so the screws carry 16.31 - 9.38 = **6.9 kg**.

| Case | Force on one screw |
|---|---|
| Shared by 4 legs | 17 N |
| Uneven ground, 2 diagonal legs carry it | 34 N |
| Worst case, 1 leg carries it all | 68 N |
| Worst case + 6 kg payload | 127 N |
| Partner's one-leg load test (8 kg) | 78 N |

Not included: guide friction from side loads, and shock loads from bumps.

## Torque needed
T = F x 0.002 m / (2 pi x eta) + 0.01 N m (bearing drag, assumed).
T8 screw, 2 mm lead, about 7 mm pitch diameter, 30 degree thread: eta = tan(lambda) / tan(lambda + phi).
Friction 0.10 / 0.15 / 0.20 / 0.25 gives eta 0.46 / 0.36 / 0.30 / 0.25. Friction values are textbook ranges for a
brass nut on a steel screw, not measured. Below eta 0.5 the screw holds by itself with the motor off.

Torque at the pessimistic eta 0.25, against three motors:

| Case | Needed (kg·cm) | 25GA-370, assumed 2.8 kg·cm stall | same, 1.2 A seller version (about 2.2) | Pololu 25D 20.4:1 continuous (1.85) |
|---|---|---|---|---|
| 17 N | 0.32 | 8.7 x | 6.8 x | 5.7 x |
| 34 N | 0.54 | 5.2 x | 4.0 x | 3.4 x |
| 68 N | 0.98 | 2.8 x | 2.2 x | 1.9 x |
| 78 N | 1.12 | 2.5 x | 2.0 x | 1.7 x |
| 127 N | 1.75 | 1.6 x | 1.3 x | 1.1 x |

Margins in the first two motor columns are against **stall** torque. A small gear motor should run continuously at
only about a quarter of stall (about 0.7 kg·cm here): that is met up to 34 N, **not** at 68 N and above. Lifting is
short (80 mm takes 10 s), so brief overload is likely survivable, but it is not shown.

## Speed
400 rpm x 2 mm = 13.3 mm/s with no load. In the model it keeps **8 mm/s** under load on a low battery, not the
stepper lift's 12 mm/s; some worst-case corners (80 N, 9.9 V, weak motor) manage only about 4 to 5 mm/s.
About 600 rpm would be needed for 12 mm/s, with less torque.

## Sources
- Pololu 25D 20.4:1 HP 12 V: 500 rpm, 7.4 kg·cm and 5 A stall, advised continuous at most 25 % of stall:
  https://www.pololu.com/product/4843/specs
- Cheap 25GA-370: seller listings only (stall current 1.2 to 2 A, about 90 to 100 g). The 2.8 kg·cm figure is our
  estimate from 12 V, 400 rpm, 1.5 A stall and 70 % gearbox efficiency: an assumption, not a specification.
- Partner's one-leg build manual: asks for a rated torque of at least 2 kg·cm and a 6 to 8 kg load test.

## Bench load test (do this with one motor before ordering four)
Needs: the one-leg stand, 8 kg of known weights, a multimeter (10 A range), a ruler and a stopwatch. Keep hands out
from under the leg and put a block under the carriage.
1. No load: stall nothing, run up and down at full PWM. Note current, voltage and time for 60 mm. Gives no-load speed.
2. Add 2, 4, 6, 8 kg in turn. For each: time a 60 mm lift and note the steady current. **Pass at 8 kg:** it lifts
   smoothly, at 6 mm/s or more, current under 0.6 A (about 40 % of a 1.5 A stall).
3. Stall current: hold the shaft briefly (under 2 s) and read the current. Replace the assumed 1.5 A with it.
4. Self-lock: with 8 kg raised, cut the power. It must not creep more than 0.5 mm in 1 minute.
5. Heat: 50 up/down cycles at 6 kg, one every 30 s. **Pass:** motor case under 60 C (touchable for a few seconds) and
   the position returns within 1 mm.
6. Battery low: repeat the 8 kg lift at 10 V. It must still move.
Fail at any step: use a Pololu 25D-class motor (or a higher gear ratio and accept a slower lift).
Then put the measured numbers into `lift_dc.py` `MOTOR` and re-run `masqiller_tests/pid/lift_tune.py`.
