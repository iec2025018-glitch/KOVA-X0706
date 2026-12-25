# 38 — Grass turn-round: wheel-confirmed vegetation is never a "hidden rock"

**When:** 25 Dec 2026, staged 18:47 (helper). **Status:** STAGED, not installed, not run live.
Staged in `~/swerve_metrics/masqiller_tests/results/fix6h/freeze_grass/` (`install.sh grass`, md5-guarded).
Full analysis: `GRASS_ANALYSIS.md` there.
**File:** `masqiller_navigation/scripts/vegetation_layer.py` (base grassfix v9 94bbd7f9, staged 66380ee0).
**Test:** `tests/test_solid_ok_exempt.py` (7 tests). The v9 `test_rear_colour.py` also passes on the staged file.
**Backup (made by install.sh):** `vegetation_layer.py.pre_fg`.

## Symptom
Y2b_meadow_lean_v9 completed both legs (29.1 m), but `path_blocked` held for 39.6 s + 18.0 s at x 14.56 (start of
the reverse leg) and for 4.8 s at x 11.72. mission_bt logged clear 0.24 → 0.075 m, seen 1.0, travel_body −3.14.

## Root cause
- **The cells that blocked.** Three cells of a grass tuft 0.4 m behind the robot, with support 0.22–0.24 m (0.15–0.17
  above the ground plane). They were `veg = 2`: porous vegetation, **and already confirmed by the wheels**, because the
  robot had driven over them on leg 1. The rest of the tuft had its support at the ground.
- **What raised them.** While the robot stood at the lane end, the L2 saw the tuft core along the same rays again and
  again. No ray passed below it, and `zlo` crept up (replay: 0.08 → 0.17 m in 4 s). The hidden-solid test
  (`solid_in_veg`: coherent, repeatedly hit, impenetrable lowest layer above the local ground, 3-cell patch) then set
  support = zlo.
- **Why it held for 60 s.** The robot did not move, so nothing changed. Two of the three cells dropped back as soon as
  it moved.
- **The logic gap.** The hidden-solid rule overrode the module's own proprioceptive confirmation.
- **Rear colour (v9) is not involved.** The cells are inside `veg_rear_min_range` 0.5 m of the rear camera.

## Change
- `solid_in_veg &= ~(state == STATE_OK)`, applied **before** the 3-cell patch rule, behind the new param
  `veg_solid_ok_exempt` (default true; false = v9).
- Stat `solid_ok_exempt`.
- Unconfirmed hidden rocks, non-porous cells and colour-vetoed objects are unchanged.

## Why this way
- **Wheel evidence outranks this geometry** (Wellington & Stentz 2004; Frey et al. 2023: learn from what the wheels
  feel). The body swept those cells at speed with low load, and a 0.15 m solid under a 0.066 m belly is impossible.
- **The smallest change that removes the false blocks.** An alternative was tried in replay and dropped: capping the
  support of confirmed cells at the support they had when confirmed (5 frames left, against 4 for the exemption). With
  both, the cap never fired.
- **The deeper cause, zlo creep from a stationary sensor** (observe()), needs a wider regression. Left as a proposal.

## Evidence
- **Live snapshots** (`analysis/blockdiag.py`, `cellgrid.py`): the same 3 cells set clear 0.15 m in every frame from
  `cells_038` to `cells_061`; support z = their own zlo; veg 2.
- **Replay** (`analysis/ydrive_prop.py`, with the wheels' confirmation emulated). Path_blocked frames:

  | replay | path_blocked frames |
  |---|---|
  | v9 | 17 (13 on the reverse leg, including x 11.72 ×6) |
  | fix | **4 (0 on the reverse leg)** |
  | fix without wheel data | 17 (inert) |

  The remaining 4 frames are forward-leg cells not yet driven over.
- **Unit tests:** an unconfirmed rock is kept; confirmed rock cells are exempt; partial confirmation leaves the rest
  solid; the patch rule applies after the exemption; param off or no confirmed cells gives a layer bit-identical to
  live; a real `on_wheels()` confirmation leads to the exemption.

## Risks
- A real rock low enough to be driven over at low wheel load, inside the swept footprint, is no longer kept after the
  pass. It did not stop the robot, though.
- STATE_OK covers the whole body footprint (`half_width` 0.36 m). Edge cells beside the wheels are included.
- The recording has no rear images and runs at 1 Hz camera / 2.5 Hz clouds, so the 14.56 block itself is not
  reproduced in replay (only its mechanism). Verify live: Y2b v10, same command as v9, expecting 0 path_blocked at
  14.56 / 11.72 and `solid_ok_exempt` > 0 in `/elevation_map/stats`.

## Rollback
`./install.sh --rollback grass`, or `MAPPER_PARAMS='{"veg_rear_colour": true, "veg_solid_ok_exempt": false}'`.
