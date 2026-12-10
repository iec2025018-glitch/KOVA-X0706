# RQ1 first analysis: when is changing width or height worth it? (11 Dec 2026)

Inputs: A7 tilt table (CoG height 174.9 / 191.7 / 208.5 mm at lift 0 / 40 / 80 mm; spring losses 5.3 / 1.9 / 1.4° narrow / mid / wide),
A6 grip presets (literature μ, not yet measured on the robot), the motor model's 4 W width and lift actuators.
The tip formula reproduces the A7 sim table within 0.7°. A 10° safety reserve is kept (the stability guard warns at 15° and stops at 5° of margin).
Script: `rq1_envelope.py` → `rq1_envelope.json`, `rq1_envelope.png`.

## Findings

1. **Narrow is always tip-limited:** 18.7° / 16.3° / 14.2° safe side slope at lift 0 / 40 / 80 mm, on every surface except wet grass (which slides at 12.4° first).
2. **Past about 0.35–0.54 m track, widening buys nothing:** the wheels slide sideways before the robot could tip. The crossover track is 458 mm on granite and 436 mm on asphalt (just under mid, 476 mm), 348 mm on packed dirt, 262 mm on grass and 242 mm on sand (lift 0). **The wide setting (692 mm) never raises the side-slope limit on any surface we model**; it only adds margin against bumps and dynamic loads.
3. **Height costs about 2.3° per 40 mm on a narrow track** and only matters while the robot is tip-limited (narrow, or high μ below mid).
4. **Reconfiguring is cheap in energy:** widening narrow → mid takes about 2.4 s and about 10 J, roughly the energy of driving 0.36 m on grass (estimate 27 J/m). Raising all four lifts by 80 mm takes about 6.7 s and about 107 J (about 4 m of driving). So the real cost of being wide is **footprint** (narrow passages), not energy.
5. **The drive motors are the tighter limit for climbing, not tipping:** with the robot's JGB37-520 330 rpm motors (datasheet torque) the sim robot stalls on a 5° climb (after the motor-model fix: 330 rpm holds about 4.2° with vendor torque and 8.5° with η 0.6; see PROGRESS_LOG 11 Dec). Side slopes are crossed along the contour, so they need little torque, but any climbing does.

## What this means for RQ1

- The research question narrows to: **"how narrow can the robot safely be, given the surface?"** The useful range is narrow → the grip-crossover track, which depends on μ. So the controller needs a surface/μ estimate, not just the slope.
- A simple rule follows: track ≥ max(passage-limited minimum, crossover(μ, lift)), and keep lift low while the robot is tip-limited.
- Baseline comparison for the paper: fixed narrow (tip-limited at 14–19°), fixed mid (grip-limited on all surfaces), and adaptive (narrow in passages, crossover width on slopes).

## Limits

- μ values are literature values (A6), not measured. Real tyres lose μ under side load, and soil can shear before tipping.
- Static analysis only: no bumps, no dynamic load transfer. The 10° reserve is meant to cover these, and the sim C2 side-slope runs should confirm it.
- The width actuator speed (0.05 m/s per side) is an assumption; measure it on the robot.
