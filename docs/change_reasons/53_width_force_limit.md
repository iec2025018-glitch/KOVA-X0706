# Width motor force test (31 Dec 2026)

## Question
Can one PR42HS40-1504 stepper with a GT2 20-tooth belt (40 mm per turn) move both width arms?

## Motor force (calculated, not measured)
Retailer listings only (no maker datasheet or torque curve found): 4.2 kg-cm holding at 1.5 A/phase, 2.4 ohm, 3.7 mH
([Robu](https://stg.robu.in/product/42hs40-1504-nema17-4-2-kg-cm-stepper-motor-d-type-shaft/),
[Elecsynergy](https://elecsynergy.in/products/nema17-stepper-motor)).
- 4.2 kg-cm = 0.41 Nm with both phases at 1.5 A (vector 2.12 A).
- TMC2209 at 1.0 A RMS microstepping = 1.41 A peak, so 0.41 x 1.41 / 2.12 = 0.27 Nm.
- Pulley radius 6.37 mm: 43 N total at standstill, about 22 N per arm (one belt drives both arms).
- Derated for motion, microstepping and belt losses (x0.7, a judgement): **about 30 N total, 15 N per arm.**
- At the full 1.5 A RMS the standstill figure would be about 32 N per arm.

## Sim change (opt-in, default unchanged)
`width_effort:=<N>` (env `MASQILLER_WIDTH_EFFORT`): force-mode drive for the two width joints, clamped to N
(`masq_width_force.py`). `width_assist:=false` (test only): wheels do not roll with the arms.
Empty = as before: position drive with the URDF limit of 300 N per joint.

## Static test (flat floor, `tests/masqiller_tests/width_force/`)
| Limit per arm | Wheel assist | Result |
|---|---|---|
| 15 N | on | full range, within 0.2 mm |
| 0.5 N | on | full range: **the wheels do the work** |
| 0.5, 15, 40, 80 N | off | arms do not move |
| 300 N (default) | off | ~~narrows, **cannot widen back**~~ **[Corrected 1 Jan from out_default_false.txt: narrows both arms; on widening only the right arm reached 0.108 m, the left stayed at -0.12 m; both then returned to home.]** |
| 0.5 N on the normal position drive | off | arms do not move (so that drive obeys URDF limits too) |

With `chassis_feedback:=true`, 15 N and assist off: the supervisor reported "the arms stopped short of the target",
held and retried. It detected the stall.

An earlier note during this work said the position drive ignores force limits. That was wrong: the wheels had moved
the arms.

## Reconfiguration course (one world, stack unchanged, 220 s of sim time)
| Run | Out 24 m | Back to start | Time with width >30 mm off target |
|---|---|---|---|
| default (300 N) | yes | yes | 27 s |
| 15 N, run 1 | yes | no: stopped at x 16.8, path blocked, height conflict | 46 s |
| 15 N, run 2 | yes | no: still driving back at x 21.3 when time ran out | 66 s |

All three runs fail the `no_wild_motion` check, including the default. One run of the default and two limited runs
are too few to say the limit alone caused the failures, but width tracking was clearly worse with it.

## Conclusion and gearing
- The design **depends on the wheels rolling the arms in and out**. Without that, no realistic stepper does it: even
  300 N per arm could not widen ~~on flat floor~~ **[Corrected 1 Jan: one of the two arms; the other did widen]**.
- With wheel help, 15 N is enough on flat floor but marginal on the course.
- Recommendation (estimate): add about **3:1 reduction** (second belt stage or geared NEMA17), giving about 45 N per
  arm. The motor then turns 3x faster (about 225 rpm at 0.05 m/s); not checked against a torque curve, and **not
  tested in the sim** (`width_effort:=45` would do it).
- Measure the real sliding friction of the telescopic arms before buying: the sim's value (2 N, 20 N s/m) is assumed.

## Limits
The force-mode drive does not lose steps the way a stalled stepper does. Arm friction, belt stretch and slopes are not
measured. Nothing here is tested on hardware.
