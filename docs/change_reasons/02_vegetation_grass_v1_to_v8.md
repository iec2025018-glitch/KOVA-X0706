# 02: Grass is not a wall: vegetation layer iterations v1 → v9 (one file, version history inside)

| | |
|---|---|
| Component | `masqiller_navigation/scripts/vegetation_layer.py` (main), plus small hooks in `elevation_mapper.py` and `masqiller_reconfig/scripts/reconfig_core.py` |
| When | 24 Dec 20:31 (agent started) to 25 Dec 02:57 (v7 live). v8 staged 04:17–04:22; v9 staged 04:32–04:37 on top of v8. |
| Status | **v7 live** (md5 `77bac95cc8f1`, installed 02:57:09). **v8 and v9 staged, not installed** (`~/swerve_metrics/masqiller_tests/grassfix/staged_v8/`, `staged_v9/`). |
| Backups | `results/vegetation_layer.py.pre_{yos,vmem,bodyspread,v4,v5,v6,v7}`, `results/reconfig_core.py.pre_{grass,vegdamp,v4,v5}`, `results/elevation_mapper.py.pre_{grass,v5}` (all under `~/swerve_metrics/masqiller_tests/results/`) |

## Symptom (the starting point)
Yosemite meadow grass in Gazebo is **visual only**: no collision, so the robot physically drives through it. The depth
camera and the L2 lidar (`gpu_lidar`) still return hits off the blades. The mapper turned those hits into geometry.
- **Y2b_meadow_lean** (24 Dec 23:37, flat dry meadow, 15 m lane) **FAIL**. Reasons ditch/gap/step_up/obstacle/vegetation
  on flat grass. Width target dropped to the 236 mm minimum, lift rose to 80 mm, speed fell 0.30 → 0.15. Then
  path_blocked at x 2.37 from 37 s until the run was stopped at 145 s.
- Earlier the same class of problem kept the Yosemite meadow Nav2 route deferred (DEFERRED.md #4: "the depth camera sees
  tall grass and cattails as obstacles").

## Root cause (as found step by step; each version fixed the cause found by the last run)
1. Dense bunchgrass tufts (~0.4 m wide, 0.2–0.3 m tall) block rays into their own core. The solid-body guard therefore
   read each tuft as a rock: 104 of ~220 tuft cells stayed geometry at 0.10–0.28 m. Tuft shadows also fired the
   "unseen band" ditch rule (PROGRESS_LOG 00:00).
2. The 360° L2 path fused grass returns as obstacles behind the robot. The first fixes covered only the depth camera
   (00:10, Y2b_v2).
3. Lidar-only tuft crowns 0.4–0.8 m behind the robot read as solid tops (00:57; the earlier "self-return" idea was
   tested and disproved).
4. v5 overcorrected: lidar could only lower `zlo`, so the ground estimate sank ~6 cm and everything stood "above ground"
   (Y2b_v5, ground_z −0.112).
5. The vegetation memory stored a *sunk* top (0.126 m). The rear L2 then saw the tuft at 0.22 m, judged it "new
   geometry" and blocked (Y2b_v6, x 10.15; no solid in the SDF there, PROGRESS_LOG 02:48).
6. Still open after v7: in grass the gap logic stored tufts as passage walls (see change 08). The base-z feedback (change
   06) walks in grass, and the L2 sees tuft crowns higher than the camera did (v8 targets these two).

## Version history (what was changed, and what the next run showed)

| Ver | Live from | What changed (from the diffs) | Evidence run → result |
|---|---|---|---|
| v1 | 24 Dec ~21:00 (`.pre_grass` backups 20:36–21:01) | New `vegetation_layer.py` (porosity evidence from low hits and pass-through rays, guards, colour cue, motor-state proprioception). Mapper vegetation hook (+163 lines). `reconfig_core` vegetation requirements (+88). Sim-time depth throttle. | Offline: 0 porous cells on reconf_repro frames; live reconf x 0–12.4 noveg_check PASS (`grassfix/STATE.txt`). **Y2b_meadow_lean FAIL** (x 2.37, above). |
| v2 | ~00:00 25 Dec (`vegetation_layer.py.pre_yos` → `.pre_vmem`, +93/−9) | A colour-confirmed vegetation path: `veg_col_conf`, a share of vegetation-coloured elevated hits confirms vegetation without rays through it. A depth-texture cue (inverse-depth 2nd difference: 0 on a plane, high on blades) with a coherent-surface guard. `reconfig_core`: a vegetation shadow or dip is no longer a ditch. | Offline: Y2b lane lethal cells 124 → 20, rocks/walls/boxes kept. **Y2b_meadow_lean_v2**: leg 1 PASS (15 m at 0.15 m/s, noisy), leg 2 path_blocked at x 14.0–14.1 (L2 sees grass). |
| v3 | ~00:37 (`.pre_vmem` → `.pre_bodyspread`, +72; `reconfig_core.pre_vegdamp` → `.pre_v4`, +17; mapper `.pre_cloudtime`, `.pre_zalign`) | Vegetation memory: cells confirmed as vegetation are remembered when they leave the rolling map, so the rear lidar recognises them when reversing. `veg_confirm_s` 1.5 s: in vegetation a gap/step/ditch/rough requirement acts only after 1.5 s of continuous sighting. L2 cloud z-align (change 05). Cloud stamp throttle (change 01). | Offline lane lethal 172 → 24. **Y2b_meadow_lean_v3**: leg 1 to x 14.76, leg 2 blocked x 14.20. Flicker still present. |
| v4 | ~01:04 (after R3; `install_v4.txt`) | Solid-top guard: `body = surf & up & ~spread & ~passed`. A body top needs no blade hits down the column and no rays through it. `reconfig_core`: `veg_hold_s` 3.0 s (keep a damped requirement 3 s after its last sighting). | Offline lift toggles 29 → 11 per 100 s. **Y2b_meadow_lean_v4 FAIL (regression)**: leg 1 blocked at x 13.13. |
| v5 | 01:20:07 | `veg_up_rate_cloud` 0.0: lidar clouds may only lower `zlo`. `veg_hold_s` back to 0 (v4's 3 s latched the lift at 62–80 mm). Mapper passes `cloud=True` to `observe()`. | Offline lane lethal 36 → 10, leg-2 replay 21 → 12. **Y2b_meadow_lean_v5 FAIL (regression)**: leg 1 blocked at x 10.40, ground_z −0.112. |
| v6 | 02:04:51 | `veg_up_rate_cloud` back to 0.05 (v5 sank the ground). `veg_hi_frac` 0.5: "elevated" means in the upper half of the column, so ground hits 2–3 cm above a low `zlo` no longer veto tufts by soil colour. `veg_col_conf` 0.7 → 0.5. `veg_tex_hi_frac` 0 (off). `veg_pending` was added **default False (off)**. | Offline replay of the v5 recording with lift comp + v6: 0 path_blocked over x 1.1–10.4. **Y2b_meadow_lean_v6**: leg 1 PASS (cleanest so far: no step_too_high after x 1.5), leg 2 blocked at x 10.15. |
| v7 | 02:57:09 | `veg_mem_peak`: remember the **highest** colour-confirmed top seen while the cell was vegetation, not the top at the moment it left the map. A cell that becomes elevated geometry is still forgotten. | Offline v6 recording: 71 blocked frames → 3 single blips; solids unchanged. **Y2b_meadow_lean_v7 PARTIAL**: leg 1 PASS (x 14.66 at 115.9 s), leg 2 reversed through the v6 block point down to x 5.36 when T_SIM 200 ran out (best grass run). **Y2b_meadow_lean_v7z** (with zbase): leg 2 blocked x 9.11. **Y2b_meadow_lean_v7g** (+ gap guard, zbase off): leg 2 to x 5.31. |
| v8 | **staged** 04:17–04:22, not installed | `veg_mem_tol_frac` 0.75: a re-seen colour-confirmed top may exceed the remembered one by 75 % of its height, because the L2 at 0.58–0.66 m sees crowns the camera saw lower. `veg_mem_hmax` 0.40 m cap. `veg_mem_ground_min`: remember the lowest support, not the last. `veg_mem_zone`: lidar-only elevated cells inside remembered colour-confirmed vegetation (≥ 12 cells in 7×7), with no camera colour of their own and ≤ 0.40 m above the remembered ground, count as vegetation. Never next to a remembered solid; the colour veto and hidden-solid tests still apply. Mapper: `cloud_zalign_base_db` 0.01 (see change 06). | **Not recorded** at the time of writing. The helper's report was due ~05:45 (PROGRESS_LOG 04:04). Install script refuses unless live md5s are `77bac95c…` / `3196c40b…`. |
| v9 | **staged** 04:32–04:37, not installed; installs only **on top of v8** | Rear-camera colour for the L2 hits, **opt-in** (mapper param `veg_rear_colour`, default false). When reversing, the rear L2 is the only sensor on the travel side and gives no colour, so its hits are projected into the rear IMX219 image (`camera_rear`, at the base pose of the image stamp, ≤ 0.3 s apart, hits < 0.5 m from the camera get no colour) and get the forward camera's colour test. Occluded hits get no colour. Also `spawn_masqiller.launch.py` gets a new `sensor_res:=prefix:WxH` arg (e.g. `camera_rear:320x240`; empty = URDF sizes). New tests `test_rear_colour.py` (7 synthetic cases incl. grey rock in grass stays solid; rear off = v8 bit for bit) and `test_mapper_rear.py`. | **Not recorded** at the time of writing. |

## Why this way
- **Keep geometry lethal, make vegetation the exception.** Every version kept the solid tests (coherent body, colour
  veto, hidden-solid). The offline checks after each version re-confirmed that rocks, walls and boxes stay lethal
  (rock_hidden max_z kept). The failure mode we accept is "stops in grass", not "drives into a rock in grass".
- **Colour + range texture + rays, not one cue.** Colour alone fails on dry grass vs soil and on shadows. Pass-through
  rays alone fail on dense tufts that occlude their core (cause 1). The range-texture cue (blades are ragged, any plane
  has 0 residual) is independent of colour.
- **Damping in `reconfig_core` (v3) instead of filtering the map.** The map must stay honest for safety. Only the
  *shape change* (width/lift) waits 1.5 s in vegetation. Obstacles from path_clearance and proprioceptive requirements
  are **not** delayed.
- **Rejected:** v4's 3 s hold (it latched the lift high) and v5's "lidar only lowers" (it sank the ground). Both were
  reverted in the next version, and both runs are kept as regression cases.
- **Alternatives not taken:** giving the Gazebo grass collision (would hide the problem the real robot will have), and a
  learned terrain classifier (estimated ~1 day; PROGRESS_LOG 20:34 lists "camera terrain labels (~1 day)" as not
  doable in the window).

## Side effects and risks
- **A ditch or hole hidden under grass** is now caught only by proprioception (PROGRESS_LOG 00:00: "Limit: a ditch
  hidden under grass is now only caught by proprioception").
- **Overfitting to Gazebo grass.** The thresholds were tuned on Gazebo's rendered blade cards and the simulated
  D435i/L2. The camera agent notes that thresholds "need the real D435i" (PROGRESS_LOG 23:10). A green-textured solid,
  such as a mossy rock or a green box, relies on the body and hidden-solid tests, not on colour.
- **Memory** keeps up to 400k cells (`veg_mem_max`, about 1000 m² at 5 cm). The e1 soak showed elevation_mapper RSS
  growth of 2.47 MB/sim-min; a longer soak is still open.
- **Reverse leg in grass is not solved.** v7g still blocked at x 6.4 / 5.3. That is a known limitation for the
  exhibition. The demo route (yosemite_reconf road) has no grass, and Y4/Y6 pass there.
- **Provenance note.** R3 ran while a vegetation edit was live 00:52–00:54, so R3 is not a clean pair partner (risk
  suite R3 row).

## Evidence summary
Y2b leg-1 best x (forward): 2.37 (v1) → 15 m PASS (v2) → 14.76 (v3) → 13.13 (v4) → 10.40 (v5) → 14.66 PASS (v6) →
14.66 PASS (v7). The reverse leg was never completed; best reached x 5.36 (v7, T_SIM limit) and x 5.31 (v7g).
No-grass regression: R5/R8/R10 ALL PASS on reconf (0 vegetation cells there), Y4/Y6 ALL PASS on yosemite_reconf.

## How to roll back
- v7 → v6: copy `results/vegetation_layer.py.pre_v7` over `~/ros2_ws/src/masqiller_navigation/scripts/vegetation_layer.py`.
- Earlier: `.pre_v6`, `.pre_v5`, `.pre_v4`. For v4/v5 also restore `reconfig_core.py.pre_v4`/`.pre_v5` and
  `elevation_mapper.py.pre_v5`. **But** those files carry later, unrelated fixes (lift comp, rocks, passage, zanchor,
  zbase), so revert the hunks by hand instead of copying whole files.
- v8/v9 are not installed. After an install, their backups would be `results/<file>.pre_v8` / `results/<file>.pre_v9`.

## Install conflict to resolve before 07:17
`staged_v9/install.sh` refuses unless the live `spawn_masqiller.launch.py` md5 is `d74e82a15cd3…`, which is the current live file. The code-fix bundle (changes 12 and 15) **also** replaces `spawn_masqiller.launch.py` (staged md5 `ddcad323307d…`), and its `install.sh` checks a sha256 baseline of the same live file. **Whichever installs second will refuse.** v9's installer has no override. The code-fix installer's `FORCE=1` would overwrite v9's edit. The two spawn edits must be merged into one file before either is installed.
