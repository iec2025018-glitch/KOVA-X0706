# 21 — Grass v8 (memory fixes + zbase deadband) and v9 (rear-camera colour, opt-in)

**Status:** STAGED (grassfix/staged_v8, staged_v9). Install order at 07:17: codefix → v8 → v9 (dry-run verified 04:43). v9 is OFF by default (mapper param `veg_rear_colour`); the live check is the Y2b meadow run with `staged_v9/live_v9.sh`.

Root cause in one line: on the reverse leg only the rear lidar sees the ground behind the robot; tall grass that the forward camera saw through looks exactly like a solid to a lidar, and without colour evidence no safe rule can tell the two apart (a guard based on neighbouring vegetation would also drop a log in grass). v8 reduces the damage; v9 gives the reverse leg colour from the rear camera, which is the real fix.

## v8 — author's notes
# staged v8: vegetation memory on the reverse leg + base-z deadband

Files: `vegetation_layer.py` (md5 604fe6f2), `elevation_mapper.py` (md5 236fb3af). Install with `install.sh`: it checks for v7 veg 77bac95c and mapper 3196c40b, and backs up to `results/*.pre_v8`.

## Why

**What failed.** The live Y2b v7z/v7g runs stopped on the reverse leg (x 9.11, 6.41, 5.31). The cells that blocked were dry-meadow tufts behind the robot.
- On leg 1 the forward d435i saw them as low ground, or confirmed them as vegetation by colour at about 0.16 m.
- On the reverse leg only the L2 sees them, at 0.19 to 0.27 m, with no colour. Their core is opaque, so no ray passes through it, and the core guard reads them as solid.
- I checked the raw clouds: these are not self-returns.
- zbase is not the cause. The replay blocks with gain 1 (152 frames) and with gain 0 (156 frames).

**Memory changes (vegetation_layer).** A cell that was confirmed as vegetation by colour keeps its remembered ground and peak, so the L2 alone can re-classify it.
- `veg_mem_ground_min`: the remembered ground is the lowest support seen, not the last one. As the robot nears a tuft its zlo creeps up, and the last value would follow it.
- `veg_mem_tol_frac` 0.75 and `veg_mem_hmax` 0.40: the tolerance on a remembered tuft grows with its own height, up to a hard cap. A taller L2 top over a tuft the forward camera saw is still that tuft. Anything above 0.40 m is never treated as vegetation from memory.
- `veg_mem_zone`: a lidar-only cell inside a zone of at least 12 remembered colour-confirmed cells becomes vegetation on the remembered ground (7×7, 30th percentile). This does not apply if the cell has its own camera colour, is near a coherent body, or is near a remembered solid.
- `mem_solid`: cells that left the map as camera-confirmed solids are remembered too. The zone rule can never cover them.

**Kept.** The hidden-rock tests (`solid_in_veg`, `solid_col`), the body guard, and the colour veto all still apply to cells from memory and from the zone rule.

**Mapper change.** `cloud_zalign_base_db` 0.01 adds a deadband on the base-z feed. Without it, zbase integrated a −1.1 mm per cloud bias (+0.027 to −0.044 m over 40 s). With 0.01 the base z stays within −0.021 to +0.028.

**Tried and dropped.** A vegetation-share guard on the reconfig_core gap wall. A thin wall line in grass has 20 of its 24 neighbours as vegetation, so the guard would have opened real walls.

## Offline results

| Check | v7 | v8 |
|---|---|---|
| v7z recording, blocked frames | 152 | 131 |
| v7g recording, blocked frames | 41 | 39 (38 with the zdb flags) |
| v5 recording, blocked frames | — | 0 |
| v6 recording, blocked frames | — | 3 |
| back test, lane cells lethal | 15 | 7 |
| back test, wall_edge / slab | — | 51/39 and 22/12, kept |

These were unchanged: k-test, rec3, reconf_repro (porous 0), test_passage_exit (4/4), test_reconfig_core, slope_deadlock, nav_heading, and test_cloud_zalign (4/4).

**Not fixed by v8.** Grass that the forward camera never saw as vegetation still has no colour on the reverse leg, so it stays solid. v9 addresses this.

## v9 — author's notes
# staged v9 (on top of v8): rear-camera colour for the L2 hits

Opt-in, default off. Files and md5s:
- `vegetation_layer.py`: 94bbd7f9
- `elevation_mapper.py`: 49114cf4
- `spawn_masqiller.launch.py`: 35385486, rebased on the codefix_staged version ddcad323

Install order is codefix → v8 → v9. Install with `install.sh` (`--check` runs the guards only). It refuses unless the installed files are v8 veg 604fe6f2, v8 mapper 236fb3af and the codefix launch ddcad323.

The order was dry-run on a temp copy of the tree (HOME=<tmp>, gz-age check shimmed): v9 refuses before the other two, codefix installs 11 files, v9 still refuses after codefix alone, v8 installs, v9 `--check` passes, v9 installs, and a second v9 run refuses. File modes were kept (veg 664, mapper 775, launch 664). The rebased launch declares both `electronics` and `sensor_res`, and fix_urdf gives camera_rear 320×240 at 5 Hz. Backups go to `results/*.pre_v9`. The install is symlinked, so no build is needed.

## Why

**The gap v8 leaves.** On the reverse leg the rear L2 is the only sensor facing the direction of travel, and it gives no colour. Dense tufts block their own core, so no ray passes through and they read as solid. v8's memory only helps where the forward camera already saw the cell as vegetation.

**The fix.** The robot already carries camera_rear: an IMX219 RGB camera in the URDF at base (−0.212, 0, 0.3), pitched 20° down, frame `camera_rear_optical_frame`. The demo simply dropped it. v9 projects each L2 hit into the rear image and runs the same per-hit HSV vegetation test the forward camera uses.

**How the projection works (mapper, `veg_rear_colour`):**
- Hits go odom → base → rear optical. The camera offset includes the lift offset, because the camera rides on the lifted body.
- The base pose is taken at the image's timestamp when it differs from the cloud's by more than 20 ms. Reversing at 1.25 m/s with a 0.2 s old image, label accuracy is 1.000 with this and 0.860 using the cloud's pose.
- Images older than `veg_rear_max_dt` (0.3 s) are not used.
- Hits closer than `veg_rear_min_range` (0.5 m) to the camera get no colour, because the bumper, wheels or lift legs below the camera can cover them in the image.
- Occlusion test (`rear_colour_flags`): within each 4 px image bin, only hits within 0.10 m of the nearest hit get colour. The L2 sees behind tufts that the camera cannot.

**How the evidence is used (vegetation_layer):**
- Rear colour counts are kept separately (`nc_r`/`nv_r`). Low-layer counts are shared.
- Rear confirmation uses the same share, 3×3 pooling, body guard and veto as forward confirmation.
- The forward texture test still applies wherever the forward camera judged the cell. A green box the forward camera saw stays a box.
- The colour veto, the zone rule's own-colour check and the camsolid memory all count both cameras. So the rear camera can also veto grey objects as non-vegetation.

**Unchanged safety guards:** hidden-rock (`solid_in_veg`, `solid_col`), remembered solids, the body guard, the colour veto, and the 0.40 m memory cap.

**Turning it on:**
- Mapper param `veg_rear_colour: true` (via `STACK_LAUNCH=risk_suite/stack_mapperparam.launch.py MAPPER_PARAMS='{"veg_rear_colour": true}'`).
- Remove `camera_rear` from `drop_sensors`.
- Optionally set `sensor_res:=camera_rear:320x240` (new launch argument; empty means the URDF size, 640×480).
- Recommended rear camera rate: `sensor_rates` `camera_rear:5`.

## Tests

**`test_rear_colour.py`** (synthetic L2 scene, rear image rendered with the painter's algorithm, 320×240, URDF pose): ALL OK.
- A dense tuft the L2 alone reads as solid has 0.00 porous cells, and 0.88 with rear colour. Mean support drops from 0.239 to 0.134 m. The result is identical cell for cell to a forward-camera confirmation of the same hits.
- A grey rock stays solid (1.00).
- A rock inside a ring of tufts stays solid (1.00).
- A grey rock under green blades is classed as vegetation, but the hidden-solid test keeps the rock top as support in 94 % of rock cells. Rear colour never lowers support on any rock cell. The one corner cell that drops also drops with geometry alone; that is existing v8 behaviour.
- An open grey structure the L2 reads as porous (1.00) is vetoed to 0.19 porous, the same as the forward camera would give. The rest is the far half, which the near half hides from the camera.
- The occlusion test works.
- With no rear data, v9 is bit-identical to v8.

**`test_mapper_rear.py`** (fake node, URDF TF chain): ALL OK.
- Projection label accuracy is 1.000.
- The 0.5 m min-range mask works.
- Image-time pose compensation works (1.000 vs 0.860).
- A 0.5 s old image is refused.
- bgr8 images are decoded correctly.

**No-rear equivalence:** with mods_v9 and the param off, the ydrive v7z output (131 blocked frames) and v7g output (38) are byte-identical to v8. Back test, k-test and rec3 scores are identical to v8.

## Cost

**Mapper:** `rear_colour_flags` takes 4 ms per 10 k hits and 10 ms per 30 k hits (nice 15). At most 5 clouds/s, and only when the param is on.

**RTF:** not measured; this is an estimate.
- Yosemite with sensors runs at RTF about 0.15–0.25, against 0.29 with no sensors. Each extra render costs mostly per-frame scene work, not pixels.
- Adding a 5 Hz camera adds about 25 % to the current d435i render count (depth + colour at 10 Hz).
- Expected loss is about 5–10 % RTF at 320×240 and 5 Hz. The wide 112° field of view culls less, which puts it toward the high end.
- The live run's `mon.csv` gives the real number. Compare with v7z/v8 at the same lane.

## Not done / risks

- None of the recordings have rear-camera data, so the live run is the first end-to-end test of real images. Things to watch: TF `camera_rear_optical_frame`, the real colour of the Yosemite meadow in the rear view, and the `veg_rear` stat (number of hits that got colour).
- If dry meadow tufts are straw-coloured rather than green (hue outside 40–170), neither camera confirms them. That limit is the same for the forward camera.

## Live command (main laptop, after the three installs)

`~/swerve_metrics/masqiller_tests/grassfix/staged_v9/live_v9.sh` is the same as:

```
XA_OVERRIDE="leveler:=false drop_sensors:=lidar_2d,imu_a,imu_b,imu_c,tof sensor_rates:=d435i:10,camera_rear:5 sensor_res:=camera_rear:320x240 max_wheel_speed:=19.0" \
STACK_LAUNCH=$HOME/swerve_metrics/masqiller_tests/risk_suite/stack_mapperparam.launch.py \
MAPPER_PARAMS='{"veg_rear_colour": true}' \
~/swerve_metrics/masqiller_tests/grassfix/yos/rec_y2b.sh Y2b_meadow_lean_v9
```

The codefix start_demo.sh does not change the yosemite_reconf XA, so this override still matches it. stack_mapperparam.launch.py is in sync with reconf_demo.launch.py apart from MAPPER_PARAMS.

Check afterwards:
- `provenance.txt` / `run.txt` show `spawn_args` with camera_rear absent from the drop list.
- The mapper log contains "rear-camera colour for the lidar hits ON".
- The mapper stats `veg_rear` is an int (the number of hits that got colour), not 'no image' or 'old image'.
- On the reverse leg, `rear_cc` is > 0.
- `mon.csv` RTF vs v8.
