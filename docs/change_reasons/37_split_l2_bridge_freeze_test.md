# 37 — Split L2 bridge and the full sensor-freeze test (F2c)

**When:** 25 Dec 2026, staged 18:30 (helper). **Status:** STAGED, not installed, not run.
Staged in `~/swerve_metrics/masqiller_tests/results/fix6h/freeze_grass/` (`install.sh`, md5-guarded).
**Files:** `swerve_sim_env/launch/spawn_masqiller.launch.py` (base md5 35385486, staged 7907bf99); new
`risk_suite/freeze_eval.py`, new `risk_suite/queue_freeze_full.sh`.
**Tests:** `tests/test_split_l2_bridge.py` (launch dry run), `tests/test_freeze_eval.py`.
**Backups (made by install.sh):** `<file>.pre_fg`.

## Symptom
Change 23 (stale-map stop) was only unit-tested for a total freeze. F2b froze the camera relay (timing_relay), but the
Unitree L2 `/lidar/points` kept feeding the map, so the map stayed fresh and the stop never fired. The L2 could not be
frozen alone: it shares one `parameter_bridge` with every other robot sensor topic.

## Correction to the brief
`/clock` is **not** on the robot's bridge. `spawn_masqiller.launch.py` drops it from `gz_bridge.yaml`; rs_run.sh
bridges it separately (or runs `clock_throttle` with PROFILE=lean). So freezing the robot bridge would not stop ROS
time. It would freeze the IMU, both cameras and the ToFs together, though, which is not the test we want.

## Change
1. **Launch arg `split_l2_bridge`** (default `false`: one bridge, generated `bridge.yaml` identical to before).
   With `true`, the entries whose gz topic is in `L2_GZ_TOPICS = ('/lidar/points',)` move to a second
   `parameter_bridge` with node name **`bridge_l2`**. That is sensor `lidar_l2` (`<topic>lidar</topic>`) in
   `masqiller_gazebo.xacro`, the only L2 topic bridged. Both configs are written per launch
   (`bridge_main_<pid>.yaml`, `bridge_l2_<pid>.yaml`), so a parallel launch keeps its own `bridge.yaml`.
   The launch log gains `split_l2_bridge: /lidar/points via node bridge_l2`.
2. **F2c test** (`queue_freeze_full.sh`), run with `SPAWN_EXTRA="timing:=realistic split_l2_bridge:=true"` and
   `INJECT="50:sigstop=timing_relay;50:sigstop=__node:=bridge_l2;80:sigcont=timing_relay;80:sigcont=__node:=bridge_l2"`.
   - The camera is frozen through timing_relay, as in F2b.
   - The L2 is frozen through its own bridge. launch_ros starts it as
     `parameter_bridge --ros-args -r __node:=bridge_l2 --params-file /tmp/launch_params_…`. Its config path sits
     inside the params file, not on the command line. `__node:=bridge_l2` matches this one process only: the
     `ros2 launch … split_l2_bridge:=true` line does not contain it, and the main bridge has no name.
   - The IMU is not bridged on its own. Optional run F2d (`RUN_IMU=1`) also stops `imu_cov_fill.py`. Under
     `timing:=realistic` that is the only process between the bridge and teensy_emulator for `/imu/data`.
3. **`freeze_eval.py <run> 50 80`**, with checks P1–P6. It prints `FREEZE PASS` or `FREEZE FAIL` on its last line.

## Pass criteria (freeze_eval.py)
| | |
|---|---|
| P1 | every sigstop/sigcont hit exactly 1 pid |
| P2 | first mon row with `map_stale`/`no_map` in [50, 80) is at t ≤ 51.5 s |
| P3 | speed_limit ≤ 0.001 on those rows; \|v\| ≤ 0.03 m/s from detection + 1 s to t 80; ground-truth travel 50→80 ≤ 0.5 m |
| P4 | no stale rows in [20, 50) or after t 90 |
| P5 | map fresh again ≤ 10 s after 80; \|v\| > 0.05 within 15 s; ≥ 1 m of lane travel after 80 |
| P6 | no rs_analyze stall outside the freeze window, no segv |

Sanity check: on the old F2b run (camera only), freeze_eval gives FAIL on P1 (2 events), P2 and P3, and 5.3 m of
travel during the freeze. That is the gap F2c closes.

## Why this way
- **A separate process** is the only clean SIGSTOP target. Dropping the topic (lazy bridge, remap) would change what
  the mapper sees at launch. A stopped bridge looks exactly like a hung driver.
- **Opt-in.** Default runs keep one bridge (dry run: byte-identical `bridge.yaml`, 21 entries).
- **The timing layer** is needed for the camera freeze anyway (F2b pattern). The L2 is not part of the timing layer:
  its lidar topic is `/scan`, which the demo drops. So the L2 goes straight through `bridge_l2`.

## Evidence
- `test_split_l2_bridge.py` runs `setup()` with a LaunchContext. No process is started, and every generated file goes
  to a temp dir. Default: one bridge, L2 on it, no /clock. Split: two bridges, `bridge_l2` = [/lidar/points], main =
  the other 20, own files. Split + timing:=realistic: the same. ALL OK.
- `test_freeze_eval.py`: a synthetic good run passes. Late detection, a creeping robot, no resume, a false stale row
  and a missing pid each fail their own check. ALL OK.
- Install dry run on a copy (`FG_SRC`/`FG_RS`): install, then `--check` (0 left), then rollback. md5s and modes
  (664 / 775) are kept.

## Risks
- **gz-transport buffering.** While `bridge_l2` is stopped, the gz publisher queues L2 clouds (ZMQ high-water mark,
  then drops). After SIGCONT, a backlog of clouds with old stamps can arrive first, so the map stays stale until
  fresh clouds land. P5 allows 10 s for that. Watch the gz-sim-main RSS in mem.csv.
- The stop happens wherever the robot is at t 50 (F2: on the 20° side slope). The robot standing still there for 30 s
  is part of the test.

## Run / rollback
- `cd ~/swerve_metrics/masqiller_tests/results/fix6h/freeze_grass && ./install.sh --check bridge && ./install.sh bridge`
- then `~/swerve_metrics/masqiller_tests/risk_suite/queue_freeze_full.sh` (DOM 54, sim_gate). Result in
  `runs/freeze_full_done.txt` and `runs/F2c_full_freeze.freeze.txt`.
- Rollback: `./install.sh --rollback bridge`.
