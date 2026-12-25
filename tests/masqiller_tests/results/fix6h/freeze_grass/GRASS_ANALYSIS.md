# Y2b_meadow_lean_v9: what blocked the grass turn-round (read-only analysis, 25 Dec)

Run: `risk_suite/runs/Y2b_meadow_lean_v9`. Recording: `grassfix/yos/Y2b_meadow_lean_v9_rec`:
- live `/elevation_map/cells` snapshots at 0.5 Hz (`lidar/cells_*.npz`);
- L2 clouds at 2.5 Hz;
- forward camera frames at 1 Hz;
- no rear-camera images.

Tools in `analysis/`, all read-only:
- `blockdiag.py`: reconfig_core.path_clearance on a snapshot, with the reverse heading and the demo params. It lists
  the cells that set `clear_m`.
- `cellgrid.py`: prints the map fields as a grid.
- `ydrive_prop.py`: grassfix `ydrive.py` plus the wheels' confirmation.

## The blocks
| t (s) | x | BT | mission_bt `path_blocked` |
|---|---|---|---|
| 106.9–167.3 | 14.65 → 14.56 (lane end, start of the reverse leg) | path_blocked 39.6 s + 18.0 s (failed twice, `blocked_wait_s`) | clear 0.24 → 0.19 → 0.149 → 0.109 m, seen 1.0, travel_body −3.14 |
| 187.9–193.3 | 11.72 (reverse leg) | path_blocked 4.8 s | clear 0.075 m |

## What blocked: three cells of one grass tuft, not an obstacle
`blockdiag.py` on snapshot `cells_038` to `cells_061` (robot at x 14.57) reproduces the live clear of 0.15 m. It also
shows which cells set it:

| odom cell | u behind | v | support z | above ground plane (0.070) | step | top − support | veg |
|---|---|---|---|---|---|---|---|
| (14.18, −0.08) | 0.39 | +0.08 | 0.223 | 0.153 | 0.153 | 0.111 | **2** |
| (14.18, −0.03) | 0.39 | +0.03 | 0.239 | 0.171 | 0.172 | 0.113 | **2** |
| (14.12, −0.08) | 0.44 | +0.08 | 0.232 | 0.162 | 0.162 | 0.122 | **2** |

- **The obstacle kind:** the vegetation layer's *support surface* (what it believes the wheels roll on) at 0.15–0.17 m
  above the ground. That exceeds `obstacle_stop_h` 0.11 m. These are not rock cells and not unknown cells.
- **The vegetation classification during the turn:** `veg = 2`. The cells are porous vegetation this frame AND
  **confirmed by the wheels** (STATE_OK: the body drove over them on leg 1, at 0.15 m/s with low wheel load). The whole
  tuft around them (x 13.9–14.3, y −0.2…+0.35, 0.2–0.3 m tall) is veg 1/2 with its support at the ground (0.06–0.09).
  Only this 3-cell L-shaped patch stands at 0.22–0.24 (`cellgrid.py cells_040.npz`).
- **History of the cells** (snapshots): support 0.07–0.08 and veg 1 through leg 1. They became veg 2 at x 14.34. They
  stayed at 0.080 at `cells_036` and `_037` (robot stopping at x 14.69 / 14.65). At `cells_038` (x 14.57, stopped) the
  support jumped to 0.223 / 0.239 / 0.232, and stayed there for 60 s while the robot did not move. At `cells_062`, once
  the robot moved, 2 of the 3 cells dropped back to 0.08. The patch was gone, and the robot drove through x 14.1.
- **At x 11.72** the pattern is the same (`blockdiag.py … 68 73`): 3 tuft cells at (11.43–11.48, −0.17…−0.22) have
  support 0.12–0.14 above the plane, with veg 2, 2 and 1.

## Root cause: the hidden-rock rule fires on tuft cores the robot has just driven over
- The support of a porous cell is the local ground G, unless `solid_in_veg` holds (vegetation_layer `support()`).
  `solid_in_veg` means a coherent, repeatedly hit, impenetrable lowest layer, well above G, in a ≥ 3-cell patch: a rock
  hidden in grass. Then s = zlo. A cell-specific support of exactly its own zlo, inside a tuft whose other cells sit on
  G, is that rule's signature.
- **Why it fires at the turn-round.** The robot stops with the tuft 0.4 m behind its centre. The L2 sees the tuft core
  from above, again and again along the same rays. No ray passes below the core. `zlo` is a "fast down, slow up"
  tracker (`veg_up_rate_cloud` 0.05 per observation), so it creeps up from the ground to the lowest visible blade
  layer. The replay probe on (14.175, −0.025) shows zlo 0.079 at t 104.0, then 0.105, 0.124, 0.144 and 0.167 at t 108
  as the robot stops. Repeated, identical hits at that height are "coherent" (`nsim_lo` ≥ 4, `nlo` ≥ 3), so the cell
  passes the hidden-rock test.
- **The logic gap.** That rule ignores the wheels' evidence. The same module confirms cells as traversable when the body
  drives over them (`on_wheels`, STATE_OK), but `solid_in_veg` overrides that one frame later. Physically, a solid
  0.15–0.17 m tall on the centre line, under a 0.066 m belly, could not have been driven over at 0.15 m/s with low
  wheel load.
- **Rear colour (v9)** is not the cause and cannot help here. The cells are 0.25–0.3 m from the rear camera, inside
  `veg_rear_min_range` 0.5 m, so they get no rear colour.

## Fix (staged): wheel-confirmed cells are never hidden solids
`vegetation_layer.py` (base v9 94bbd7f9, staged 66380ee0), new param `veg_solid_ok_exempt` (default true). It is a
mapper ROS param automatically, like every `veg_*` default.
- `ok_ex = solid_in_veg & (state == STATE_OK)` is removed from `solid_in_veg`. This happens **before** the 3-cell patch
  rule, so a patch the robot mostly drove over does not survive on its remaining cell (the x 11.72 case: 2 of 3
  confirmed).
- Stat `solid_ok_exempt` (cells exempted per frame).

Nothing else changes:
- unconfirmed hidden rocks are still kept;
- cells that are not porous (a bare rock, a colour-vetoed object) never take this path;
- STATE_BLOCK cells are untouched.

Not edited: elevation_mapper.py and reconfig_policy.py (another helper owns them).

### Replay evidence (`analysis/ydrive_prop.py`, PROP_FORCE=1)
- The plain ydrive replay never sets STATE_OK (no wheel data). The wrapper marks the porous footprint cells OK whenever
  the trace speed is > 0.05 m/s, which is what on_wheels does on "confirmed". The live mapper's `in_veg` ≥ 0.5 gate
  rarely passes in the replay: the L2's blind ring leaves the cells under the robot unseen.
- The recording has no rear images, and the camera runs at 1 Hz, clouds at 2.5 Hz. So the replay reproduces the
  x 11.72 block (6 frames, clear 0.001) and the reverse-leg blocks around it. It does not reproduce the 14.56 one: zlo
  only reaches 0.167 there, versus about 0.22 live.

| replay (same recording, same wheel emulation) | path_blocked frames | reverse leg (t > 105) |
|---|---|---|
| v9 (`veg_solid_ok_exempt=0`) | 17 | 13 (x 13.73, 13.67, 12.99, 12.84, 11.85, 11.72 ×6, 11.26, 11.12) |
| staged fix | **4** | **0** |
| staged fix, no wheel emulation (no STATE_OK) | 17 | 13 (identical to v9: inert without wheel confirmation) |

- The 4 remaining frames are forward-leg cells not yet driven over (x 1.5, 8.3, 9.4, 12.7). They are unchanged, by
  design.
- `solid_ok_exempt` fires on 27–45 cells per frame on the reverse leg. `kept_solid` 8–31 unconfirmed cells stay solid.
- A note on method: a first replay attempt loaded the **live** vegetation_layer, because `elevation_mapper.py` puts its
  own realpath first on sys.path and a symlinked mapper resolved to the live directory. Its "no change" results are
  void. The table above uses a real copy of the mapper next to the staged layer.

### Unit tests (`tests/test_solid_ok_exempt.py`, ALL OK)
They use the synthetic L2 scenes of `grassfix/staged_v9/test_rear_colour.py`:
- An unconfirmed rock under blades is still kept (0.94 of the cells at ≥ 0.10 m, kept_solid 26).
- The same cells confirmed drop to support ≤ 0.02 m (exempt 26).
- Only the rock's edge column confirmed: the rest stays solid (1.00).
- All but one cell confirmed: the lone cell fails the patch rule.
- Param off with confirmed cells: bit-identical to the live layer.
- No confirmed cells: bit-identical to the live layer on 4 scenes.
- A real `on_wheels()` "confirmed" over the rock cells, then support: exempt.

The v9 suite `test_rear_colour.py` also passes on the staged layer: ALL OK, including `test_rear_off_is_v8`.

## Risks / not done
- **A hidden rock inside the confirmed footprint.** A real rock in a cell the body swept, low enough to pass under the
  belly or to be climbed with load < 0.8, is no longer kept once the robot has driven over it. That is consistent: it
  did not stop the robot. A rock ≥ `obstacle_stop_h` (0.11 m) in that path would have hit the belly or raised the
  wheel load.
- **STATE_OK covers the whole body footprint** (`half_width` 0.36 m), including cells beside the wheels. A rock at the
  very edge of the footprint, not under any wheel, could be exempted. Mitigation: `veg_solid_ok_exempt:=false` via
  MAPPER_PARAMS.
- **Not run live.** Next: `Y2b_meadow_lean_v10` with the same command as v9 (`grassfix/staged_v9/live_v9.sh`, new tag)
  after `./install.sh grass`. Expect 0 path_blocked at x 14.56 / 11.72, and `solid_ok_exempt` > 0 in
  `/elevation_map/stats` during the turn-round.
- **Not addressed:** the zlo creep itself while stationary. It is the deeper cause. A fix belongs in observe() (no
  upward relaxation from repeated identical views) and needs a wider regression (rocks, rec3). Left as a proposal.
