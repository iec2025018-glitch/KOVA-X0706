# Steering torque check, 31 Dec 2026: PR42HS40-1504 with 3:1

## Verdict

**Not enough margin. Do not buy parts for 3:1 yet.** At the planned 1.0 A RMS the motor cannot reliably turn a stationary wheel on a grippy floor, on rough ground, or when a wheel carries extra load. Use **5:1 or higher and about 1.2-1.4 A RMS**, then confirm on a bench.

This is a calculation from the URDF, a reseller's torque figure and assumed friction. Nothing is measured.

## Geometry

- The tyre (80 mm, 30 mm wide) is centred on the steering axis (URDF and CAD mesh): no scrub radius. Steering at standstill only twists the contact patch.
- Steered assembly: 0.96 kg, centre of mass 37 mm off the axis (small effect, on slopes).
- Static wheel load 40-41 N on flat ground at every width and lift; up to 61 N on a 20 degree side slope at minimum width and full lift.

## Available torque

- Holding torque 4.2 kg.cm = 0.41 N m: from reseller listings ([Innow8](https://www.innow8.in/products/nema17-pr42hs40-1504-4-2-kg-cm-stepper-motor--d-type-shaft/1773827000003147963), [Robu](https://stg.robu.in/product/42hs40-1504-nema17-4-2-kg-cm-stepper-motor-d-type-shaft/)). **No manufacturer datasheet was found.**
- Torque scales with current: 1.0 A RMS gives about 2/3 of the 1.5 A figure. Running derate 0.9, reduction efficiency 0.70-0.95 (type of reduction not chosen).

| Current | At the wheel axis, 3:1 |
|---|---|
| 1.0 A RMS (firmware guide) | 0.52-0.70 N m |
| 1.4 A RMS (needs cooling) | 0.73-0.99 N m |

## Need and margin (available / needed; below 1.0 = stalls, aim for 1.5 or more)

Need = friction x load x patch radius (9-15 mm) + 0.27 N m (bearing 0.05 assumed, acceleration at 30 rad/s2 0.11, gravity on 20 degrees 0.12). The last three do not all peak together, so this leans cautious.

| Case (standing still) | Friction, load | Need N m | 3:1, 1.0 A | 3:1, 1.4 A | 5:1, 1.4 A |
|---|---|---|---|---|---|
| Flat, dirt | 0.5, 40 N | 0.45 | 1.14-1.55 | 1.60-2.17 | 2.7-3.6 |
| Flat, concrete | 0.8, 40 N | 0.56 | 0.92-1.25 | 1.29-1.76 | 2.2-2.9 |
| Flat, grippy floor | 1.0, 40 N | 0.71 | 0.74-1.00 | 1.03-1.40 | 1.7-2.3 |
| Rough, tread-edge contact | 0.8, 40 N | 0.75 | 0.69-0.93 | 0.96-1.31 | 1.6-2.2 |
| 20 degree side slope, narrow | 0.8, 66 N | 0.75 | 0.69-0.94 | 0.97-1.32 | 1.6-2.2 |
| Two wheels carry it (bump) | 0.8, 80 N | 0.85 | 0.61-0.83 | 0.86-1.16 | 1.4-1.9 |
| 6 kg payload, flat | 0.8, 55 N | 0.67 | 0.78-1.05 | 1.09-1.47 | 1.8-2.5 |
| Worst: grippy, edge, double load | 1.2, 80 N | 1.71 | 0.30-0.41 | 0.42-0.58 | 0.7-1.0 |

The 5:1 column is the 3:1 figure x 5/3 (3 rad/s then needs 143 motor rpm, still in the flat part of the torque curve). Even 5:1 does not cover the combined worst case.

## Cross-check

MuJoCo: a 30 mm wide patch of contact points pressed with 40 N and twisted. Torque 0.30-0.33 N m at friction 0.8, against 0.26-0.34 by calculation (-1 to +18 %). It checks the geometry formula, not the friction value or the motor.

## The sim is optimistic

- Default sim: steering joint effort limit **1.2 N m**, about the motor's holding torque x 3 with no current or efficiency loss. That is 1.2-2.3 times what the planned 3:1, 1.0-1.4 A setup should give. ~~**Not changed.**~~ **[Updated 1 Jan: 5:1 steering became the sim default (change 60), because the margins below are too small at 3:1. The table itself was rerun on 1 Jan and reproduces.]**
- The opt-in `stepper_model:=true` (pull-out curve, lost steps) assumes 1.2 A and efficiency 0.90, about 0.73 N m. It is closer, but its current differs from the firmware guide's 1.0 A.

## Not covered

- Steering while rolling needs clearly less torque; not quantified.
- A wheel wedged against a rock can need far more than any case here.
- If the built wheel is off the steering axis by 5 / 10 / 20 mm, add up to 0.16 / 0.32 / 0.64 N m.
- The AS5600 encoder should report a stall (lost steps), so it shows up instead of going unnoticed; untested on hardware.

## Bench tests needed

1. Torque of one motor at the chosen current (lever and kitchen scale).
2. One loaded wheel (4 kg, then 8 kg) pivoting on concrete and on a grippy mat, measured with a spring scale.
3. Motor and driver temperature after 10 minutes at 1.2-1.4 A.

Reproduce: `~/.venvs/masq_rl/bin/python masqiller_tests/steer_torque/steer_torque.py`
