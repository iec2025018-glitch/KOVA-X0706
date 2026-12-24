# 07: Passage exit while reversing: gap_memory, blind_width, and narrowing for a gap passes the width gate

| | |
|---|---|
| Component | `masqiller_reconfig/scripts/reconfig_core.py` (new `Policy.gap_memory()`, `blind_width` requirement, params `gap_mem*`); `masqiller_reconfig/scripts/reconfig_policy.py` (width gate) |
| When | Installed 25 Dec 02:36:11, cmp OK (`risk_suite/runs/passage_install.txt`) |
| Status | **Live** |
| Backups | `results/reconfig_core.py.pre_passage`, `results/reconfig_policy.py.pre_passage` |
| Test | `masqiller_reconfig/test/test_passage_exit.py`: 3 tests at install ("3 passed in 1.14 s"); a 4th was added with change 08 |

## Symptom
**R6_live_lean_rep3** (reconf, lean, 01:58–02:15): lap 1 PASS. On the reverse leg of lap 2 the robot stuck at x 20.98
for 182 s to the end, just out of passage 2 (walls x 21.0–22.2, 560 mm apart). The width target went back home
(−113 → 0 mm) while the footprint was still in the passage. It then logged config_stalled, hold|gap|lift_memory,
command rocking ±0.2, v 0 and 2–5 A of motor current.

## Root cause
(PROGRESS_LOG 02:30, test docstring)
1. Reversing out, the walls beside and behind the body were in the lidar's self-filter zone, and the map timed out
   (`no_map`). The gap requirement disappeared while the trailing end was still between the walls, so the width target
   went home 250 → 476 mm.
2. When the gap requirement came back, with the wheels already against the wall, the **stationary width gate** refused
   the re-narrowing. Its reversal hold kept 476 mm, because a reversal of direction needs movement and the robot was
   wedged.
3. The BT hold then froze the target, so the robot was wedged for good.

## What was changed
- `reconfig_core.py` (`.pre_passage` → `.pre_gapveg`, +41):
  - `gap_mem` (default True), `gap_mem_res` 0.10 m, `gap_mem_keep_s` 900 s.
  - `gap_memory()`: every confirmed `gap` requirement's `w_max` is stored at its odom grid spot. Within 5 s the minimum
    is kept. While any stored spot lies under the current footprint (± along, ± across, in the current travel
    direction), its `w_max` is a requirement again (`kind='gap_memory'`, `no_wait`), **map or not**.
  - `blind_width`: with no map bins at all, the current width target becomes a `w_max`. Never widen on no information.
- `reconfig_policy.py` (`.pre_passage` → live, +4/−1): `narrow_gap = w < w0 and ('gap' or 'gap_memory' in reasons)`.
  When true, the width gate is called with `critical=True`, so a narrowing a passage asks for is never held.

## Why this way
- **Remember the obstacle in the world frame, not the robot frame.** The passage does not move. Once confirmed, it is
  valid until the whole footprint, including the trailing end, has left it. The footprint test uses `footprint_extent()`
  at the current travel direction, so it works both ways.
- **Never widen blind.** Widening means the wheels move outward. With no map, the safe default is to keep the current
  width. Narrowing is not blocked.
- **Narrowing for a gap is exempt from the stationary gate.** The gate exists to stop a parked 250 ↔ 500 mm limit cycle
  (risk suite f0b: 22 A of tyre scrub while parked). A narrowing toward a known passage is not a limit cycle, and holding
  it is what wedged R6.
- **Alternatives** *(reasoning for this document)*:
  - Use the body centre plus a fixed margin. That fails for any course where the passage length differs.
  - Extend the map timeout. That keeps stale cells everywhere, not only at passages, and blocks the self-filter fix.
  - Rear-lidar coverage of the walls beside the body. Not possible: they are inside the self-filter box by design.

## Evidence
- Unit tests at install: 3 passed. They cover: the reverse exit keeps narrow until the trailing end is out; the old
  behaviour is reproduced with `gap_mem=False`; blind_width never widens without a map.
- **R7_passage_lean** (src 13ecebf408af, 02:36–02:47): **PASS for the passage**. gap_memory active in 14 rows, width
  narrow in the passage, home only at x 20.17 (< 20.6), reverse rocks 25 rows 0 path_blocked. The lap-2 start failed for
  an unrelated reason (the z-align phantom, change 05).
- **R8_zanchor_lean**: gap_memory 11/16 rows; width home at x 20.09 / 12.55; ALL PASS.
- **R10_zbase_rep**: passage-2 reverse ×2, width home at x 20.24 / 20.17, gap_memory 8 / 11 rows; ALL PASS.

## Side effects and risks
- **The memory is in odom coordinates for up to 900 s.** With drifting odometry on a long mission the remembered spot
  moves relative to the real passage. The demo stack uses `/odom_gt` (sim-only), so this was not exercised.
- **Vegetation produced false gaps.** Stored "passages" between grass tufts forced a narrow target on the meadow reverse
  leg (Y2b_meadow_lean_v7z). This is fixed by change 08.
- **Narrow width means less tip margin on side slopes.** The requirement intersection still flags conflicts
  (width_conflict/height_conflict), but the combination "remembered passage on a side slope" was not tested.
- **blind_width can hold a narrow width through a blind stretch.** Tip-margin logic (`margin_critical`) still
  overrides, but that path was not tested here.

## How to roll back
- Parameter: `gap_mem: false` disables the memory (test 2 shows the old behaviour). blind_width and the gate exemption
  have no switch.
- Files: `results/reconfig_core.py.pre_passage` (also removes change 08) and `results/reconfig_policy.py.pre_passage`.
