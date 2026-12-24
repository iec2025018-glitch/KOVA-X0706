# Rocks margin (rocks 90 mm vs obstacle_stop_h 0.11): analysis, 25 Dec 04:30 (test lead; NO live code changed)

## Code path (live reconfig_core.py, md5 in reconfig_core.py.live_ref)
- `obstacle_stop_h=0.11` (line 171) = belly 66 mm + H_MAX 80 mm - clearance 35 mm. That is the policy's own design limit
  for what the belly can clear at full lift.
- Lift plan (features/decide, l. 816-819): a belly-band rock needs lift = protrude + 0.035 - 0.066, so 90 mm -> 59 mm,
  100 -> 69, 110 -> 79 (H_MAX 80). **The protrude value is sigma-discounted** (sqrt(2) x map sigma, l. 295-298, 360).
- Stop test (path_clearance, l. 480-590): cells with `above >= 0.11` and steep, or step layer `>= 0.13`
  (obstacle_step_tol 0.02), with >= 2 cells -> clear_m finite -> v cap gain x (clear - 0.20) -> 0 -> path_blocked.
  **This is NOT sigma-discounted**, and it acts on the max of the noisy rock cells in ONE map (no temporal confirm).
  So the stop sees a noisy max (about h + 1.5-2 sigma) while the lift plan sees a discounted value.

## Offline numbers (risk_suite/rocks_margin_offline.py, live path_clearance, 60 noisy maps per cell, 160 x 80 box)
| rock | sigma 0 | 5 mm | 10 mm | 15 mm |
|---|---|---|---|---|
| 90 mm (course) | 0/60 | 0/60 | 4/60 | 33/60 |
| 100 mm | 0 | 1 | 36 | 56 |
| 105 mm | 0 | 26 | 55 | 60 |
| 110 mm | 60 | 60 | 60 | 60 |
Live logs agree: before lift comp / zanchor / zbase, ground-plane errors of 4-5 cm (e1_soak ground_z -0.12..-0.14,
L1 -0.116) blocked the 90 mm rocks; after them (R8-R10, Y6) reverse rocks have 0 path_blocked, so the
sim's effective sigma at the rocks is about 5 mm or less.

## What a 100-110 mm rock does
- 100 mm: passes with sigma <= 5 mm (lift 69 mm). Any plane error >= 10 mm or noisier depth (sun, dust, real D435i at
  1-1.5 cm) gives intermittent path_blocked. The robot stops 0.2 m before the rock: safe, but the lap stalls.
  mission_bt goes impassable -> attempt/recovery; if the map does not settle, mission_failed (path_blocked).
- 105 mm: blocked in 26/60 maps even at 5 mm; one blocked map is enough to stop. Expect a stall at the rocks.
- 110 mm: always blocked (deterministic stop), even though the belly would physically clear it by 36 mm at lift 80.
- Never unsafe: the failure mode is always "stop before the rock", not "drive into it".

## Safe fix
1. Exhibition (now, zero risk): keep course rocks <= 90-95 mm between the wheel tracks; state the envelope as
   "belly rocks <= 95 mm". Do not raise obstacle_stop_h: 0.11 is already the clearance limit at full lift.
2. After the exhibition: staged `reconfig_core_rocks_sigma.py` (diff `reconfig_core_rocks_sigma.diff`). It
   discounts the stop test by the map sigma like the lift plan (`obstacle_noise_k`, 0 = live behaviour).
   Offline (`rocks_sigma_eval.py`) at 10 mm sigma it blocks 100 mm 5/60 (live 36/60), 105 mm 18/60 (55),
   110 mm 36/60 (60) and 120 mm+ 60/60, so real obstacles still stop. Add a 2-of-3-maps temporal confirm in
   reconfig_policy before path_blocked latches, and a unit test (100/105 pass, >= 120 stop) before installing.
   Validate with a reconf run with one rock raised to 100 mm (SDF copy). Not run tonight (no time, no live edits).
