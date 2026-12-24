# 30 — Headless video recorder for the Gazebo runs (REC=1)

**Date:** 25 Dec 2026 · **Components:** new `masqiller_tests/rec/` (`rec_world.py`, `sim_rec.py`, `run_rtf.py`);
opt-in hooks in `masqiller_tests/rlbridge/rl_yosemite_trial.sh` and `masqiller_tests/risk_suite/rs_run.sh` ·
**Status:** see "Status" at the end

## Symptom / need
The owner wants videos of the Yosemite RL trials and the other sim tests, to watch later on GitHub
(`~/swerve_metrics/recordings/`). The only recorder we had, `planning/demo/rec_true.py`, grabs the **Gazebo GUI
window** from the screen. That rules it out for this work:
- no GUI windows are allowed on the main laptop (memory rule: an OOM freeze on 24 Dec; GUIs cost ~0.6-0.9 core each);
- the trial and risk-suite runs are headless (`gz sim -s --headless-rendering`), so there is no window to grab;
- a screen grab runs on wall time, so a sim at RTF 0.3 plays back 3x slow and the robot's speed looks wrong.

## Design
1. **`rec_world.py`** adds two camera *sensors* to the run's **own copy** of the world SDF (never the source world in
   `planning/demo`, never `~/ros2_ws/src`):
   - `rec_cam_fixed`: a static model beside the lane, aimed at the test section (rocks u 6.5-11.5, kerbs u 24.6-32.6,
     or the whole lane for rs_run). The distance is chosen so the section fits the 1.3 rad FOV. It picks the side whose
     shoulder is nearest lane height, so a bank does not fill the view. It renders at 384x216 and is used as an inset.
   - `rec_cam_follow`: a free model (gravity off, tiny inertia, **no collision, no visual**) that the recorder moves
     behind and above the robot (offset -2.0, -0.7, +1.0 m in the robot's yaw frame: the demo GUI's follow view
     -1.5/-0.55/+0.75, moved back after the first test filled the frame with the robot). It renders at 960x540 and is the main picture.
   Both are rendered by the world's own `Sensors` system (ogre2, headless EGL on the RTX 3050) at `update_rate` 10 Hz
   of **sim** time.
2. **`sim_rec.py`** (system `/usr/bin/python3`, cv2 4.10 FFMPEG, no ROS) subscribes to both images over gz-transport,
   using the sim's own `GZ_PARTITION`/`GZ_IP=127.0.0.1`. It reads the robot pose from `/world/<w>/dynamic_pose/info` and
   moves the follow camera with `/world/<w>/set_pose`, smoothed (position 0.25, yaw 0.12 per 66 ms) so it does not shake
   on the rocks. It writes **one video frame per camera frame**, using the sim-time stamps, and plays back at 10 fps,
   so the video runs at real (sim) speed at any RTF. A stamp gap is filled by repeating the last frame. The overlay shows
   the run tag, sim time, lane u (read from the lap driver's trace), live RTF (`/world/<w>/stats`) and a status line
   that the harness writes (section, baseline/RL, then the PASS/FAIL verdict). On SIGINT the recorder adds a 2 s end card
   with the verdict, closes the MP4 (H.264 `avc1`), and writes `<video>.json` (frames, sim s, wall s, mean RTF, size).
   If the file is over 38 MB it is re-encoded smaller (640x360, then every 2nd frame at 5 fps).
3. **Harness hooks, opt-in, default off.** Every added line is inside `if [ "${REC:-0}" = 1 ]` (plus one unused
   `RECD=` assignment):
   - `rl_yosemite_trial.sh`: injects the cameras right after the generator writes `runs/<tag>/yw/<world>.sdf`. It starts
     the recorder when the robot is up and stops it after the verdict, before cleanup and before the KEEP exit. It adds
     `video:` and `rtf (lap lines):` lines to `result.txt` and writes `runs/<tag>/video.mp4`.
   - `rs_run.sh`: the same, for the reconf, yosemite_reconf and yosemite_meadow lanes. It starts the recorder after
     robot-up and stops it after `rs_mon.py`. Output: `runs/<tag>/video.mp4`.
   The recorder runs with the run's ROS_DOMAIN_ID and GZ_PARTITION in its environment, so the harness's `cleanup()`
   (which kills only processes that carry both) also stops it if a run is interrupted. Nothing new is killed by name.
4. **`run_rtf.py <run dir>`** measures RTF for any trial, with or without REC, from data that is already logged. It pairs
   the lap driver's wall-stamped `x U:` lines with the sim time at which the trace first reaches that u. Old runs can be
   compared the same way, with no extra instrumentation.

## Why this way
- **A sensor in the sim, not a window**: there is no GUI, it works on the headless servers that are already running, and
  the frames carry sim-time stamps. That is the only way to get correct-speed playback when RTF is 0.1-0.5.
- **gz-transport directly, not ros_gz_bridge**: a bridge would push about 15 MB/s of raw images through DDS into the
  same ROS graph as the stack, with QoS and discovery load on domain 56-58. gz-transport goes straight from the server
  to the recorder, on localhost, inside the run's own partition, and adds no ROS node to the graph under test.
- **A camera model that is moved, not one attached to the robot**: attaching a camera means editing the robot URDF in
  `~/ros2_ws/src` (forbidden) or adding a DetachableJoint plugin to the robot model (same problem). A collision-free,
  visual-free free body that is set_pose'd each tick cannot touch the robot or the terrain, and the robot's own depth
  camera and lidar see the same world as before.
- **A copy of the world**: the trial already runs from `runs/<tag>/yw/` (generator side effects). The cameras go into
  that copy only, so the default world stays byte-identical. Checked: a no-REC DRY run produced a world identical to
  `planning/demo/yosemite_reconf.sdf`, and the same `start_demo_test.sh`.
- **Atomic install** (`.pre_rec` backup, write tmp, `chmod --reference`, `mv`): queued trials run the script fresh, and a
  running bash keeps its old inode, so a trial in progress is never broken mid-read.

## Alternatives considered
- `rec_true.py` screen grab: needs the GUI. Rejected (rules, wall-time pacing).
- `gz sim -g` GUI with the VideoRecorder plugin: same problem, it is a GUI process.
- ros_gz_bridge + rclpy `Image`: works, but adds DDS image traffic and a node to the system under test. Rejected
  (see above).
- `gz log` recording + offline playback rendering: zero runtime cost, but replaying in Gazebo 10 needs a GUI or a second
  server, and the state log of a 2 ms DART world is large. Kept as a future option if the RTF cost matters.
- Attaching the camera to the robot (URDF / DetachableJoint): forbidden edits. Rejected.

## Risks
- **RTF cost.** Two extra camera renders per 0.1 sim s (shadows are on in the world). Measured below. The
  `Sensors` system makes the physics wait for the render, so the cost is paid in RTF, not in dropped frames.
- **VRAM.** The two cameras and their render targets need tens of MB. The GPU is shared with RL training (about 2.7 GB
  free).
- **set_pose** at about 15 Hz wall adds a few UserCommands requests per step. If they fail, the follow camera freezes
  (logged once). The recording does not stop.
- **Size.** H.264 at libx264 defaults. Long failed runs (up to T_MAX at a low RTF) can pass 40 MB, so they are
  re-encoded smaller. `--max-sim` (900 sim s) caps the length.
- **Default behaviour.** Not changed when REC is unset (checked with a DRY-run diff, above).

## Rollback
`cp -p masqiller_tests/results/rl_yosemite_trial.sh.pre_rec masqiller_tests/rlbridge/rl_yosemite_trial.sh` and
`cp -p masqiller_tests/results/rs_run.sh.pre_rec masqiller_tests/risk_suite/rs_run.sh` (do it atomically: tmp + mv),
or just never set REC=1. `masqiller_tests/rec/` can be deleted. Nothing else depends on it.

## Status — LIVE (opt-in), tested 25 Dec 04:41 and 04:49
**Test 1:** `REC=1 BASELINE=1 DOM=58 T_MAX=420 ./rl_yosemite_trial.sh none rocks rec_test_base`. Result: PASS (u 6.5 → 12.4,
passed u 11.0 after 10.8 sim s), the same verdict and timing as `rocks_base_final` (10.3 s).
Video: 167 frames, 960x540 H.264, 4.1 MB, 16.7 s (14.6 sim s + 2 s end card), 0 filled, 0 dropped. Read back with cv2: all
frames decode. Checked by eye at frames 0 / 80 / 166: the robot is centred in the follow view, the 4 granite rocks pass
under it, and the section inset shows the rocks and the robot crossing them.
**Test 2 (FAIL case, kerb steps):** `REC=1 BASELINE=1 DOM=58 T_MAX=240 ./rl_yosemite_trial.sh none steps rec_test_steps_base`.
Result: FAIL, max u 25.70, `too_many_recoveries`, the same as the earlier no-REC `steps_base_r2` (25.7, same failure).
Video: 406 frames, 7.5 MB. The inset shows all three kerbs. The end card shows the red FAIL verdict. set_pose: 1358 ok,
1 failed.
After test 2 the end-card text was shrunk to fit the frame width (the long FAIL line was clipped).

**RTF cost** (`rec/run_rtf.py`, the same method for every run; one run per row, on a shared, loaded machine):

| run | REC | load at start | RTF (lap lines) | RTF (whole run) |
|---|---|---|---|---|
| rocks_base_final | no | 7.0 | 0.422 | 0.421 |
| rocks_gpubest_0420 | no (RL runner on) | 13.6 | 0.371 | 0.359 |
| **rec_test_base** | **yes** | 18.8 | 0.462 | 0.441 |
| steps_base_final | no | 12.0 | — (stuck) | 0.273 |
| steps_base_r2 | no | 18.5 | — | 0.457 |
| **rec_test_steps_base** | **yes** | 14.4 | — | 0.415 |

The REC runs fall inside the spread of the no-REC runs (0.27-0.46). Any cost from the two extra 10 Hz renders is smaller
than the run-to-run noise caused by machine load (RL training on the GPU at 100 %, 1-2 other sims). The gz `/stats`
mean during the REC runs (0.448 and 0.42) agrees with the frame-stamp RTF (0.453 and 0.415). A clean number needs a
paired exclusive A/B (`MAX_SIMS=1`, back to back). It was not run, because it would block the RL trial queue. If
REC ever looks costly, `REC_SIZE=640x360` makes the main render cheaper.

**Test 3 (rs_run.sh REC=1):** `REC=1 DOM=55 MEM_MIN=3000 PROFILE=lean T_SIM=40 WINDOWS=0 ./rs_run.sh rec_test_rs reconf`.
Video: 317 frames, 1.2 MB, 29.6 sim s at RTF 0.72. The robot went from u 0 to 12.6 (narrow passage, tall rocks). set_pose:
613 ok, 1 failed. rs_analyze ran normally afterwards. Verdict: started, no_stall, no_crash and no_segv all PASS; progress
PARTIAL because of the 40 s limit. 0 leftover processes.
The world copy is `runs/<tag>/rec/world_rec.sdf` (reconf), or `runs/<tag>/yw/yosemite_reconf_rec_<tag>.sdf` (Yosemite lanes,
not live-tested; same code path as the trial).

**Known limits**
- `gz-transport`'s Python `request()` makes the C++ library print "Error removing request handler" when a set_pose reply
  arrives late. sim_rec filters these messages out of its log and counts them (`gz_reply_race_msgs` in `<video>.json`).
  They are harmless: set_pose succeeded 1358 times of 1359.
- The bitrate cannot be set from cv2 (libx264 defaults, about 2 Mbit/s at 960x540). That is roughly 160 s of video
  (= 160 sim s, 1600 frames) per 40 MB before the automatic smaller re-encode starts.
- The follow camera has no collision, so on steep terrain it can dip into a bank. With the 1 m height offset this
  was not seen.
- rs_run's video gets the monitor's end line; the pass/fail verdict (`rs_analyze`) is computed after the sim is gone,
  so it is in `run.txt`, not burned into the video.
