# 17: Sigma-discounted obstacle stop test (rocks margin): staged for after the exhibition

| | |
|---|---|
| Component | `masqiller_reconfig/scripts/reconfig_core.py`, path_clearance stop test (new `obstacle_noise_k`) |
| When | Staged 25 Dec 04:23–04:24 by the test lead (`~/swerve_metrics/masqiller_tests/results/final_staged/`) |
| Status | **Staged, not live, and not part of the 07:17 install.** The note says "After the exhibition". |
| Files | `final_staged/reconfig_core_rocks_sigma.py`, `.diff`, `rocks_sigma_eval.py`, `ROCKS_MARGIN_NOTE.md`; base = `final_staged/reconfig_core.py.live_ref` (the live file with change 08) |

## Symptom
Risk suite open item: **rocks 90 mm vs `obstacle_stop_h` 0.11 = 20 mm margin.** Offline with the live path_clearance
(60 noisy maps per cell, `ROCKS_MARGIN_NOTE.md`):

| rock | σ 0 | 5 mm | 10 mm | 15 mm |
|---|---|---|---|---|
| 90 mm | 0/60 | 0/60 | 4/60 | 33/60 |
| 100 mm | 0 | 1 | 36 | 56 |
| 105 mm | 0 | 26 | 55 | 60 |
| 110 mm | 60 | 60 | 60 | 60 |

## Root cause
The lift plan discounts a rock's protrusion by the map sigma (√2·σ), but the stop test does not. The stop test acts on
the max of the noisy rock cells in **one** map, with no temporal confirm. So the stop sees about h + 1.5–2σ, while the
lift plan sees a discounted value. A rock the lift can clear (≤ 111 mm) stops the robot on noise.

## What was changed (staged only)
Stop-test inputs are discounted by the map sigma: `step −= √2·k·σ`, `above −= k·σ`, with `obstacle_noise_k`.
**Note: the code's default is `P.get('obstacle_noise_k', 1.0)`, so installing the file as is turns the discount on.**
The note's "0 = live behaviour" refers to the parameter value, not the default.

## Why this way
- **Consistency:** the lift and stop rules should agree on what the same map says.
- **Never unsafe in the current form:** the failure mode is "stop 0.2 m before the rock", not "drive into it". The
  discount trades some of that safety margin for fewer false stops, which is why it waits for a proper test.
- **Not raising `obstacle_stop_h`:** 0.11 is the clearance limit at full lift.
- Required before install (from the note): a 2-of-3-maps temporal confirm in reconfig_policy before path_blocked
  latches; a unit test (100/105 mm pass, ≥ 120 mm stop); a reconf run with one rock raised to 100 mm.

## Evidence
Offline (`rocks_sigma_eval.py`) at σ 10 mm: 100 mm blocks 5/60 (live 36/60), 105 mm 18/60 (55), 110 mm 36/60 (60),
120 mm+ 60/60. No live run.

## Side effects and risks
At σ 10 mm a 110 mm rock, the physical limit, passes in 24/60 maps. That is what the planned temporal confirm and the
≥ 120 mm test must bound. Exhibition guidance meanwhile: keep belly rocks ≤ 90–95 mm.

## How to roll back
Not installed. If installed later, set `obstacle_noise_k: 0` or restore the `live_ref` copy.
