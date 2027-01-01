# 39: RL steps_cross "spins" in Gazebo: no yaw / sign bug in the obs bridge (investigation; test staged)

| | |
|---|---|
| Component | `masqiller_reconfig/scripts/rl_skill_runner.py` + `rl_skill_core.py` (MTObsV2, contract v2) vs `fastsim/mujoco/tasks_env.py`. Nothing in them changed |
| When | 25 Dec 2026, 18:36–19:00 (helper). Staged only, NOT live: `masqiller_tests/results/fix6h/rlyaw/` |
| Staged | new test `test_rl_bridge_path.py` (target `masqiller_reconfig/test/`), `install.sh` (`--check`, `--rollback`), `test_rl_bridge_path.diff`, `evidence/*.py` (MuJoCo scripts used below) |
| Base md5 | rl_skill_runner.py `0454ae92…728`, rl_skill_core.py `2d1e2bfa…d35`, tasks_env.py `bbf5a6f6…7b5` |
| Backup | `install.sh` writes `results/fix6h/rlyaw/test_rl_bridge_path.py.pre_rlyaw` only if a file of that name already exists |

## Symptom
In the Yosemite kerb trials (`rlbridge/rl_yosemite_trial.sh … steps`), `steps_cross` often timed out after 30 s with a
large negative `yaw_rel` in its progress:
- `runs/steps_cpu_final_rec`: `{'x': 4.22, 'y': -1.248, 'yaw_rel': -6.367}`, `{'x': 2.915, 'yaw_rel': -3.889}`, `{'x': 0.468, 'yaw_rel': -2.87}`
- `runs/steps_handover_fixtip` (18:32): `{'x': 1.14, 'y': -0.009, 'yaw_rel': -3.943}`

The suspicion was a yaw sign or frame mismatch between the runner and the MuJoCo training env.

## Finding: no bridge mismatch
The ~180° turn is what the policy learned. It does the same in MuJoCo.
1. **The policy turns about half a turn in MuJoCo too.** tasks_env steps, mt_fixtip policy, env's own obs, 6 episodes
   (`evidence/mj_steps_trace.py`): net yaw −3.2, −2.6, −3.25, −2.3, −3.35, −1.9 rad (4 successes, 2 timeouts). The mt
   policy gives −2.5 … −2.75. The time course matches Gazebo: wheels left +1 / right −1 (a CW turn on the spot) for
   2.5–3 s until yaw ≈ −π, then all four wheels at −1, and the robot climbs the kerb rear-first.
   Gazebo 18:32: yaw −2.2 at 1.95 s, −3.1 at 3.75 s, then wheels −1 −1 −1 −1. The second attempt in that run turned
   CCW, to +2.8. So the direction is the policy's choice, not a fixed sign.
2. **The reason is in training.** The steps potential is `−2·dist` and success is the goal line `x ≥ goal_x − 0.1`
   (`tasks_env.py:440-446`). No term looks at heading, so driving rear-first costs nothing. The turn is learned
   behaviour.
3. **The whole bridge path matches tasks_env element by element.** The new test `test_rl_bridge_path.py` sends the
   MuJoCo state through the runner's own callbacks: `on_imu` (quaternion wxyz → ROS xyzw), `on_odom` (twist + pose),
   `on_js` and `scan_fn`. It then runs `MTObsV2.start(axis_yaw, pos0)` and `integrate()`, as `step()` does
   (rl_skill_runner.py:287-296). It uses three envs: steps, ditch, and omni (start yaw ±π, a goal heading, and the robot
   spinning on the spot).
   - Result: all 160 elements agree. The worst errors are prop 3e-8, goal 5e-8, scan 0.
   - Negative controls: a wxyz-as-xyzw quaternion gives an error of 3.1 (imu_roll), and a flipped odom wz gives 1.8.
     Both are detected, so the test would catch a yaw bug.
   - The existing `test_rl_obs.py` does not cover this path. It fills `RobotState` directly and overwrites
     `pos` / `yaw_rel` with `env.dr`, so neither the callbacks nor `start()` were tested before.
4. **The closed loop through the runner behaves like the env.** `evidence/mj_runner_loop.py` runs the policy in
   MuJoCo, with the obs built by the runner's callbacks and a BT-style request (`axis_yaw` = the current heading).
   - Result: the same 4/6 successes, the same 2 timeouts (envs 3 and 5), and the same half turn.
   - The runner's `yaw_rel` follows the true yaw within 0.1–0.4 rad (wheel-odometry drift).
5. **The conventions agree.** The MJCF is generated from the same URDF (`masq_mj.py:_joint` copies the axes):
   - steer joints: axis +z (CCW +); wheel joints: axis +y (+ = forward on all four);
   - IMU: `imu_link` rpy 0 0 0;
   - the driver's passthrough sends steer and wheel values unchanged (`swerve_driver.py:326-339`), in the order
     FL FR RL RR, as `NAMES`;
   - pitch: + = nose down on both sides (`masq_mj.py:543` from gravity; the runner's `asin(2(wy − zx))`).

   In Gazebo the turn also stops and holds at ±π. That needs the heading feedback to have the right sign: with a
   flipped sign the hold would be unstable.

## The real causes of the timeouts
- **The old runs (x 4.22 / yaw −6.37, x 2.915).** These are from `steps_cpu_final_rec`, which ran before the success
  rule was changed to the goal-line test (change 32). The robot crossed the kerbs and passed the goal point, so it was
  never "within 0.1 m". It then turned back towards the point (a second half turn, yaw −6.4) and timed out. That is
  fixed already (`rl_skill_core.py` `MTObsV2.outcome`).
- **The 18:32 run: the skill was started from a state it was never trained for.** `bt_status.log` shows these events:
  - t 8.3 `impassable ditch_wide`;
  - t 12.7 `stuck` (FL, FR STUCK);
  - t 13.4 `classify axle_in_ditch`;
  - then `rl_skill_start steps_cross`.

  The trial harness maps **every** stuck class to `steps_cross` (`rl_yosemite_trial.sh:93-95`), axle_in_ditch and
  stuck_corner included. The mission_bt default maps axle_in_ditch to `ditch_cross` (`mission_bt.py:786`). The steps
  policy only ever starts at rest on clear ground, 0.45–0.7 m before a kerb or rocks (`tasks_env.py:408-418`).

  Here it did its learned half turn and then drove rear-first, but from a front axle in a wide ditch. Over 25 s the
  dead-reckoned x grew only about 2.5 cm/s with all wheels commanded at −1, against about 0.35 m/s in the same phase in
  MuJoCo. `terrain_proprioception` flagged all four wheels SLIPPING.

  The robot was wedged: the trigger condition was out of distribution, and there may be a contact or friction gap in
  the ditch on top. A MuJoCo check of the steps one-hot on ditch starts (`evidence/mj_ditch_as_steps.py`) gave 1/6
  successes, with half turns of −1.8 … −4.5 rad.

## What was changed
Nothing in the runner, core or env. There is nothing to fix there. Staged: the regression test only.

Recommended (not done, these are owner decisions):
- (a) In the steps section of the harness, send only `blocked_front` (or `no_progress` in front of a kerb) to
  `steps_cross`. Leave `axle_in_ditch` on `ditch_cross` and `stuck_corner` on `stuck_escape`, as mission_bt's default
  does.
- (b) If rear-first climbing is not wanted on the robot, add a heading term to the steps reward, or a goal heading to
  the success rule. That needs retraining (RL is on hold).
- (c) Contract §5 already asks for start states that include the BT trigger states. Steps has none: add stuck or
  at-the-kerb starts to it.

## Evidence / tests
- `~/.venvs/masq_rl/bin/python results/fix6h/rlyaw/test_rl_bridge_path.py ~/ros2_ws/src/masqiller_reconfig/scripts`
  gives PASS: 160/160 elements within 1e-4 (max 5e-8), and both negative controls are detected. It runs in 4 s. Under
  the ROS python it prints SKIP, because mujoco is missing.
- The existing reconfig tests (ROS sourced) all pass: test_mapfix, mission_bt_progress, mission_rl_handover (10),
  nav_heading, pack_cut (5), passage_exit, reconfig_core, rl_skill_bt (7), rl_skill_core_v2, slope_deadlock,
  stuck_escape.
  - `test_rl_obs.py` under the ROS python crashes with `AttributeError: module 'mujoco' has no attribute 'MjModel'`. The
    folder `fastsim/mujoco` is on sys.path and imports as a namespace package, so the test crashes instead of
    skipping. This was already the case before this change.
  - Under `~/.venvs/masq_rl/bin/python`, `test_rl_obs.py` gives PASS.

## Risk
- None at runtime: install adds one test file and no node changes.
- `install.sh --check` guards the md5 of the three files the test was validated against.
- `--rollback` removes the test, or restores the `.pre_rlyaw` backup.

## What a Yosemite steps trial will show
Installing the test changes nothing at runtime. So a trial will look the same: at the start of each `steps_cross` the
robot turns about ±π in 2.5–3 s, then climbs rear-first. A success shows `yaw_rel` ≈ ±π, as in steps_cpufixtip_rec:
`succeeded … x 1.92`, `yaw_rel −3.23`.

Started from axle_in_ditch or stuck_corner, it will keep timing out until (a) is applied. With (a), steps_cross should
only start in front of a kerb.

## Follow-up applied 25 Dec 18:47 (sim owner)
- Option (a) applied as an opt-in harness switch: `rlbridge/rl_yosemite_trial.sh` reads `CLASS_MAP` (default
  `all_steps` = old behaviour, so old trials stay comparable). `CLASS_MAP=bt_default` keeps mission_bt's own map:
  axle_in_ditch -> ditch_cross, stuck_corner/no_progress -> stuck_escape, blocked_front -> steps_cross. All skills use
  the same multi-task npz, so this only changes which task head the policy is asked for.
  Backup: `masqiller_tests/results/rl_yosemite_trial.sh.pre_classmap`.
- Test `test_rl_bridge_path.py` installed (fix6h/rlyaw/install.sh).
- Options (b) heading term and (c) kerb start states handed to the RL owner: `partner/PARTNER_TODO.md` item A9.
- First trial with the switch: `rlbridge/runs/steps_classmap_fixtip` (result in PROGRESS_LOG).

## Correction 25 Dec 20:55
The follow-up claim "every steps-section run stops at the 40 mm kerb, 40 mm = wheel radius" was wrong. It is true for the
scripted controller and the retrained `mt_fixtip` policy only. The older `rl_runs/mt` policy climbed the 40 and 60 mm
~~kerbs in 4 of 4 runs~~ (max u 28.1–31.3) **[corrected 1 Jan: withdrawn on 26 Dec: the pass rule only measured distance along the lane, so driving round the kerbs counted; see `research/mt_kerb_traces/`]**, and the GPU policies passed the 40 mm kerb. The retrain lost the kerb skill;
partner item A6 compares the two. Check 21:23 (steps_handover_mt, mt + handover fix): max u 28.01, over 40 mm and onto 60 mm; 1 RL success, then 5 timeouts at the 60 mm kerb.
