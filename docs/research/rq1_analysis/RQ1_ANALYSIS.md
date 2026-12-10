# RQ1 first analysis: when is changing width or height worth it? (11 Dec 2026)

> ## 11 Dec 2026 ELECTRONICS UPDATE (supersedes the numbers below where they differ)
>
> The robot now carries its real electronics (`electronics:=true`, MOUNT_STUDY.md section 8): Jetson Orin Nano (deck rear),
> 2 x VNH5019 (deck front corners), Teensy 4.1, 3 x BMI088, 3S LiPo. Mass 14.96 -> **15.38 kg** (2200 mAh, centre pocket) or
> 15.59 kg (5000 mAh, side pocket at y -98 mm). CoG at lift 0, base_footprint (x, y, height): (+0.9, -1.4, 174.9) mm ->
> **(-0.2, -1.3, 177.6) mm** (2200) / (-0.2, -3.8, 176.2) mm (5000); +2.8 to +4.0 mm higher over the lift range.
>
> Method change: `rq1_envelope.py` now takes the tip limits straight from the spawned URDF through
> `masqiller_description/scripts/tip_model.py` (the A7-validated spring model, also used by the stability guard at
> start-up), uses min(left, right) for the side slope (the 5000 mAh pack makes the robot lopsided) and a 5 mm width grid
> instead of a linear interpolation between three widths. On the 10 Dec robot it reproduces the A7 table within 0.05 deg.
> The 10 Dec script and outputs are frozen as `rq1_envelope_10dec.py/.json/.png`.
>
> | Safe side slope (tip - 10 deg reserve) | lift 0 | lift 40 mm | lift 80 mm |
> |---|---|---|---|
> | narrow, 10 Dec (old linear fit) | 18.7 | 16.3 | 14.2 |
> | narrow, 10 Dec robot, new method | 18.4 | 15.8 | 13.5 |
> | **narrow, with electronics, 2200 mAh** | **17.9** | **15.3** | **13.0** |
> | narrow, with electronics, 5000 mAh (right side, toward the pack) | 17.5 | 14.8 | 12.5 |
> | mid, 2200 mAh (tip itself 51.1 / 48.4 / 45.9) | grip-limited | grip-limited | 35.9 on granite |
>
> Grip-crossover track (where widening stops helping), 2200 mAh vs 10 Dec, lift 0 / 40 / 80 mm: granite 466 / 516 / 556 mm
> (was 458 / 496 / 538), asphalt 446 / 486 / 526 (436 / 468 / 506), packed dirt 356 / 386 / 416 (348 / 376 / 402),
> grass 266 / 296 / 316 (262 / 284 / 306), sand 256 / 276 / 296 (242 / 262 / 282). The 5000 mAh pack adds 0-10 mm more.
>
> What changes in the findings: **nothing qualitative.** (1) Narrow stays tip-limited, now at 17.9 / 15.3 / 13.0 deg
> (-0.5 deg for the mass, -0.3 to -0.7 deg more from the refined method at higher lift). (2) The crossover moves
> 8-20 mm wider; on granite at lift 40-80 mm it is now above mid (516 / 556 mm > 476 mm), so on high-grip ground mid
> track at raised lift is very slightly tip-limited (38.4 / 35.9 deg instead of the 39.2 / 36.9 deg of 10 Dec) and the
> wide setting still never raises the side-slope limit. (3) The height cost is unchanged (about 2.5 deg per 40 mm narrow).
> (4) Energy: driving estimate unchanged at 27 J/m (15.38 kg). (5) The climbing / motor limit is unaffected by this update.
> The 5000 mAh side pack costs another 0.4-0.5 deg when the slope falls toward it; mount it on the uphill side or prefer the
> centre 2200 mAh pack. Details and the full width x lift x battery table: `~/swerve_metrics/masqiller_tests/a7/elec_update/`.
>
> ---
> *Original 10 Dec analysis follows (CAD robot, 14.96 kg).*

Inputs: A7 tilt table (CoG height 174.9 / 191.7 / 208.5 mm at lift 0 / 40 / 80 mm; spring losses 5.3 / 1.9 / 1.4° narrow / mid / wide),
A6 grip presets (literature μ, not yet measured on the robot), the motor model's 4 W width and lift actuators.
The tip formula reproduces the A7 sim table within 0.7°. A 10° safety reserve is kept (the stability guard warns at 15° and stops at 5° of margin).
Script (10 Dec, frozen): `rq1_envelope_10dec.py` → `rq1_envelope_10dec.json`, `rq1_envelope_10dec.png`.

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
