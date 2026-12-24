# 11: Yosemite "fast" world: far mesh collisions dropped (a sim setting, not robot code)

| | |
|---|---|
| Component | World file `~/swerve_metrics/masqiller_tests/rtf_work/worlds/yosemite_reconf_fast.sdf`, made by `make_yos_fast.py` (rtf_work copy; the package copy is `masqiller_sim_perf/scripts/make_yos_fast.py`) |
| When | World generated 24 Dec 22:53. Measured 25 Dec ~04:02–04:15 (PROGRESS_LOG 04:04, 04:15). |
| Status | **Opt-in, not in the live demo.** The live `planning/demo/start_demo.sh` does not use it. The hook (`PROFILE=lean` + `yosemite_reconf` + `YOS_CROP=1` → generate and load the fast world, GUI far clip 100 m via `gui_yosemite_fast.config`) exists only in the copy `rtf_work/start_demo.sh.yfast`. |
| Backup | Not applicable. The source world `planning/demo/yosemite_reconf.sdf` is unchanged (mtime 24 Dec 20:02). |

## Symptom
Yosemite is the slowest world. Measurements during Y3: RTF 0.246 at 13.1 CPU-s per sim-s. The gz main thread used
5.2 ms of CPU per 2 ms physics step, which caps RTF at about 0.38 even with the machine to itself (PROGRESS_LOG 23:16,
00:04). The user asked for a faster sim in Yosemite (PROGRESS_LOG 22:43).

## Root cause
The world has 1:1 terrain tiles and rocks as mesh collisions over a large area. Collision checks against far geometry
cost gz main-thread time even though the robot never drives there.

## What was changed
`make_yos_fast.py <in.sdf> <out.sdf> [R=50]` removes every `<collision>` with a **mesh** whose xy extent stays more than
R m from the driven lane. Visuals are kept, so camera and lidar images and the GUI look the same. Primitive collisions
are kept. In the measured world (the tool's own header note) **209 of 484 collisions** were dropped. A count of
`<collision` lines gives 482 → 273, visuals 467 → 467.

## Why this way
- **Inside R the contact geometry is identical,** so the robot's physics on the lane does not change. The laser and
  camera see visuals, not collisions, so perception does not change either.
- **The other speed-ups considered** (RTF agent, PROGRESS_LOG 00:04): dropping d435i_color is not possible, because the
  vegetation layer needs RGB. Dropping the L2 is not possible, because the mapper fuses it. 2 ms physics was checked
  separately (`p_1ms` / `p_2ms` on laptop 2). Merging Python nodes and porting to C++ was too big for the window.
- **R = 50 m** is the tool default and leaves a wide margin around the lane. Reasons for the exact value are not recorded.

## Evidence
`rtf_work/results/y1_full.txt` vs `y1_crop.txt` (each one 180 s wall window after 90 s warm-up, MOTOR gm37_555,
CLOCK 200, lean profile):

| | full world | cropped world |
|---|---|---|
| RTF | **0.424** | **0.465** (+10 %) |
| CPU-s per sim-s, total | 8.905 | 8.704 |
| gz server | 3.778 | 3.509 |
| gz main thread | 2.012 | 1.698 (−16 %) |
| Python nodes | 4.595 | 4.661 |
| machine busy cores / load | 9.4 / 17.2 | 10.1 / 18.4–19.5 |

- The gz main thread, which is what the crop targets, dropped 16 %. The overall RTF gain is 10 %.
- **Python nodes now cost more than gz** (4.6–4.7 vs 3.5–3.8 CPU-s per sim-s). The largest are elevation_mapper 0.84,
  reconfig_policy 0.69 and demo_panel 0.46. They are the next speed target (PROGRESS_LOG 04:15).
- **Caveat: n = 1 per world, under different machine load** (crop ran busier). The +10 % is within what load changes
  could move. Treat it as indicative, not established. No repeat is recorded.

## Side effects and risks
- **Lane coverage.** The measured world was made by the rtf_work copy, which measures distance to the **demo road lane
  only**. The package copy also keeps the risk-suite meadow lane (start 28, −28, heading 60°, 15 m) and accepts more
  lanes via `MASQ_YOS_LANES`. A world from the rtf_work copy should not be used for the Y2b meadow tests unless the
  meadow lies within 50 m of the road lane. That was not checked here.
- **Outside R the ground has no collision.** Anything spawned or driven there falls through. Only a problem for new routes.
- **Regenerate after `make_yosemite_reconf.py`**, which rewrites the base world. A stale fast world would miss course
  edits (kerbs, obstacle moves).

## How to roll back
Load `planning/demo/yosemite_reconf.sdf` (the default). Nothing live uses the fast world.
