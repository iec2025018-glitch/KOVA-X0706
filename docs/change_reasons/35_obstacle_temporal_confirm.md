# 35: Obstacle stop confirmed over maps (2 of 3) + sigma-discounted stop test (change 17)

| | |
|---|---|
| Component | `masqiller_reconfig/scripts/reconfig_policy.py` (new `ObstacleConfirm`, wired into `tick()`), `masqiller_reconfig/scripts/reconfig_core.py` (change 17's discount + new DEFAULTS) |
| When | Staged 25 Dec 2026, 14:38–18:30 (mapfix helper) |
| Status | **Staged, not live.** `~/swerve_metrics/masqiller_tests/results/fix6h/mapfix/` (`install.sh`, md5-guarded). |
| Base md5 | reconfig_core `97d961a9` (= `final_staged/reconfig_core.py.live_ref`), reconfig_policy `d23f6f72` |
| Tests | new `masqiller_reconfig/test/test_mapfix.py` (18 tests + 1 strict xfail are confirm / rocks; the rest are 36) |
| Backups (install.sh) | `fix6h/mapfix/reconfig_core.py.pre_mapfix`, `reconfig_policy.py.pre_mapfix` |

## Symptom
- Rocks margin (change 17, `ROCKS_MARGIN_NOTE.md`): a 90–105 mm rock, which the lift can clear (≤ 111 mm), stopped the
  robot on map noise. At σ 10 mm, a 100 mm rock was blocked in 36 of 60 maps and a 105 mm rock in 55 of 60.
- Risk test F3 (`risk_suite/runs/F3_noise_x2`, depth noise ×2): `path_blocked` at x 2.72 from t 26.9 s to the end of
  the run (173 s). The robot was stuck on phantom steps.

## Root cause
- `path_clearance()` acts on the max of the noisy cells in **one** map. Any one map with ≥ 2 cells over the limit is
  enough: the stop sees about h + 1.5–2σ.
- The lift plan discounts the protrusion by the map σ, but the stop test does not (change 17).
- No temporal check: a single bad map gives `clear_m` finite, then `v_cap` 0, then `path_blocked`. mission_bt then stops
  and fails after `blocked_wait_s`.

## What was changed
1. **Temporal confirm (`reconfig_policy.ObstacleConfirm`).** One entry per map: a map is a *hit* if any policy tick on
   it saw an obstacle. The policy ticks at 5 Hz, the map arrives at 4 Hz, and ticks on the same map count once.
   - A new obstacle counts for the stop logic only when it is seen in `obstacle_confirm_n` of the last
     `obstacle_confirm_m` maps. These maps must fall within `obstacle_confirm_window_s` and share the travel heading
     (`obstacle_confirm_heading_tol`).
   - Unconfirmed: `clear_m` is set to inf and `v_cap` is dropped (`mission_bt.obstacle_cap()` reads it). The raw value
     is kept as `clear_raw_m`, with the flag `obstacle_unconfirmed`. `status.clear.confirm` = `"k/m"`.
   - Confirmed, but the newest map missed it: the nearest remembered hit is used, shortened by the travel since
     (`clear_from: memory`), so the result is never optimistic. The obstacle releases once fewer than n of the last m
     maps see it.
   - The no_map / map_stale stop (change 23), the margin / tilt rules and every other requirement stay immediate. Only
     path_clearance's obstacle goes through the confirm.
2. **Change 17, rebased.** The live file still equalled `live_ref`, so the staged hunk applies unchanged:
   `step −= √2·k·σ`, `above −= k·σ`. `obstacle_noise_k` is now in `DEFAULTS`, so it is a real ROS parameter
   (before, it was only `P.get(..., 1.0)`).

| parameter | default | meaning |
|---|---|---|
| `obstacle_noise_k` | 1.0 | σ discount of the stop test (0 = the old test) |
| `obstacle_confirm_n` / `_m` | 2 / 3 | hits needed among the last m maps (n ≤ 1 = off, pass-through) |
| `obstacle_confirm_window_s` | 1.0 | s; older map entries are dropped |
| `obstacle_confirm_heading_tol` | 0.5 | rad; entries from another travel direction are dropped |

## Why this way
- **2 of 3 maps** bounds the delay. An obstacle seen in every map latches at its 2nd map (1 period, 0.25 s, 9 cm at
  0.35 m/s). One seen in 2 of 3 maps latches by the 3rd (2 periods). The stop margin is `obstacle_stop_m` 0.20 m, and
  the speed cap starts at 0.64 m, so a real obstacle first seen at 1.2 m is unaffected.
- **In the policy, per map:** the noise is per map, not per tick, and `mission_bt` (being edited elsewhere) needs no
  change. It still reads `path_blocked` and `clear.v_cap` from the status.
- **Memory minus travel** keeps a confirmed obstacle that one map misses from "disappearing", and stays conservative.
- **k kept at 1.0** as change 17 designed it (instruction). See the open item below.

## Evidence
Offline: `fix6h/mapfix/eval/rocks_confirm_eval.py`. It uses the rocks_margin_offline course with the rock 0.6 m ahead
and 60 consecutive maps, and counts maps where the stop logic sees an obstacle. Columns:
- live: today's test;
- k1: change 17 alone;
- conf: k1 + 2-of-3 with independent noise per map;
- r8: the same with noise correlated between maps (ρ 0.8, as a Kalman-fused map really is).

The first map can never confirm, hence 59.

| rock | σ 0 | 5 mm (live/k1/conf/r8) | 10 mm (live/k1/conf/r8) | 15 mm (live/k1/conf/r8) |
|---|---|---|---|---|
| 90 mm | 0 | 0/0/0/0 | 4/0/0/0 | 33/2/0/2 |
| 100 mm | 0 | 1/0/0/0 | 36/5/**2**/2 | 56/18/14/16 |
| 105 mm | 0 | 26/1/0/0 | 55/18/**14**/7 | 60/35/34/33 |
| 110 mm | 59 | 60/26/20/25 | 60/36/38/43 | 60/46/52/55 |
| 120 mm | 59 | 59 | 60/60/59/59 | 60/60/59/59 |

Unit tests at σ 10 mm:
- 100 mm: 2/60 (pass);
- ≥ 120 mm (and 130 mm, at σ 0/5/10/15): stopped in every map from the 2nd on;
- a single phantom 0.15 m map (2 ticks on it) never gives `path_blocked`, while the same map with the confirm off does;
- a node-level test confirms the same through `ReconfigPolicy.tick()`;
- 105 mm: 14/60 instead of 55/60. It does **not** pass. This is recorded as a strict xfail.

Suites on a staged overlay: navigation 16/16, reconfig 71 passed + 1 xfailed, `test_reconfig_core.py` ALL OK.

## Side effects and risks
- **Open item, 105 mm at σ 10 mm:** with k 1.0 the 105 mm rock is still detected in 14 of 60 maps (7 of 60 with
  correlated noise). The 2-of-3 confirm only helps when a single map's hit chance is below 50 %.
  - k 1.5 gives 105 mm 2/60, and still stops 120 mm in 58/60 maps (σ 10 and 15).
  - That is a tuning step for after the sim reruns, not a default change made here.
- The 110 mm rock (the physical limit) passes in about a third of the maps at σ 10. 120 mm and up always stop.
- A sudden obstacle (person) gets ≤ 1–2 map periods of delay: ≤ 0.18 m at 0.35 m/s, inside the 0.20 m stop margin.
- A phantom that the Kalman map keeps for several maps still confirms. That is a map fault, not a noise flicker
  (see F3 below).

## Sim checks to run after install
- **Reconf lap, one rock raised to 100 mm:** 0 `path_blocked` at the rock, a lift of about 69 mm over it, and no stall.
- **F3 noise ×2:** fewer `path_blocked` episodes, and `obstacle_unconfirmed` flags in the status instead. No 173 s stall
  at x 2.7. If it still stalls, the phantom is persistent in the map (mapper side), not single-map noise.
- **F2b camera freeze:** see 36. There should be no new `path_blocked` from this change.

## How to roll back
`fix6h/mapfix/install.sh --rollback`. Or by parameter, in `masqiller_reconfig/config/reconfig.yaml` (or the launch
overrides), then restart reconfig_policy. The node has no parameter callback, so `ros2 param set` on a running node
changes nothing.
- `obstacle_confirm_n: 1` turns the confirm off;
- `obstacle_noise_k: 0.0` gives the old stop test.
