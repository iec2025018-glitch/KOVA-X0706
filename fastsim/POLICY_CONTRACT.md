# POLICY CONTRACT v2 (v1 kept): RL skill policies -> masqiller ROS (rl_skill_runner)

24 Dec 2026, rev 23:58 (v2 re-verified against tasks_env.py 23:26). **Current: v2 = the 160-dim `deployable-v1` observation of tasks_env.py (section 3v2).** v1
(87) stays documented in 3b, and the runner still accepts it. The runner selects the version from the npz (`spec`
JSON `version: "deployable-v1"`, or obs_dim 160 -> v2; 87 -> v1). For every policy meant to run in Gazebo (incl. Yosemite) or on the robot through
`masqiller_reconfig/scripts/rl_skill_runner.py`. The obs code is `rl_skill_core.py` (ROS-free). The unit test
`masqiller_reconfig/test/test_rl_obs.py` checks it element by element against the fastsim env.

There are two families:
- **lite_twist** is fastsim lite (slope, slip): legacy, already trained, deployed with replacements (section 3a).
- **mt_modules** is MuJoCo multi-task (stuck, ditch, slope, side, steps, narrow, slip, omni). It covers both the CPU
  trainer and the GPU MuJoCo Warp trainer.

**Every NEW policy (MuJoCo CPU / Warp) must follow sections 1-6, and its observation must contain ONLY deployable
signals**: what the robot measures, or computes from its own sensors, at deploy time. Never put any of these in it:
ground-truth position or velocity, terrain parameters (board / slope angle, ditch width, mu, hole depth), contact
forces, suspension deflection, or the curriculum level. They may be used in the reward and the critic, never in the
actor.

## 1. Conventions
- Frames follow REP-103: body x forward, y left, z up. Roll > 0 = left side up. **Pitch > 0 = nose DOWN** (a forward
  climb gives negative pitch). Yaw is CCW.
- Wheel / corner order is **FL, FR, RL, RR** in every vector (swerve_driver.py `NAMES`). Width order is L, R.
- Units are SI (m, rad, s, A, V); no degrees in obs or actions.
- Horizontal body-yaw frame: velocities projected onto the horizontal plane, axes rotated by yaw only. The runner
  builds it as `Ry(pitch) Rx(roll) v_base` from the odom twist (base frame, along the surface).
- Skill frame: fixed when the skill starts.
  - Origin: the robot's position. x axis: a request param (`axis_yaw` odom, `axis_yaw_rel`) or the current heading.
  - Goals and positions are relative to it, dead-reckoned from the horizontal velocity (drift < 1 cm over 5 s in the
    unit test, so expect several cm over 30 s on real ground).
  - Never use world / absolute coordinates.
- Control rate: **20 Hz** (dt 0.05 s), with a zero-order hold between steps.
- Input = `[obs_t, obs_t-1, a_t-1]`. On the first step `obs_t-1 = obs_t` and `a_t-1 = 0`. `a_t-1` is the clipped
  policy output of the previous step, before any latency.
- At deploy the runner takes the mean action (no sampling), clipped to [-1, 1].

## 2. npz file
| key | shape / type | meaning |
|---|---|---|
| `obs_mean`, `obs_var` | (D,) float | normaliser: `clip((x - mean) / sqrt(var + 1e-8), -10, 10)` |
| `pi_<i>_weight`, `pi_<i>_bias` | float32 | actor MLP (torch Sequential indices 0, 2, 4, ...); **tanh after every layer except the last** |
| `log_std` | (A,) | logged only |
| `layout` | str | human-readable layout |
| `contract` | str (JSON) | **required for new policies**, see below |

D = 2 * obs_dim + act_dim. The actor must be plain dense + tanh: no LayerNorm, no other activation, no recurrence.
If the Warp trainer needs a different architecture, add a key `arch` and tell the runner owner first. The runner
rejects a policy whose (obs_dim, act_dim) does not match its family / version: lite (22, 3), mt v1 (87, 14),
mt v2 (160, 14). For v2 the npz key `spec` = `tasks_env.obs_spec()` JSON (version, names, divide_by, noise) is the
metadata. **Add `max_time` per task to it**: the runner needs the same budgets for `skill_time_frac`. Its table is
copied from tasks_env.MAX_T today.
`contract` JSON:
```json
{"contract": 1, "family": "mt_modules", "tasks": ["stuck","ditch","slope","side","steps","narrow","slip","omni"],
 "obs_dim": 87, "act_dim": 14, "control_dt": 0.05, "frame_stack": "obs_t,obs_t-1,a_t-1",
 "obs_names": ["roll", "pitch", "..."], "act_names": ["steer_fl", "..."],
 "max_time": {"stuck": 45, "ditch": 40, "...": 0}, "trainer": "mujoco_cpu|mujoco_warp", "git_or_date": "...",
 "trained_ranges": {"slope_deg": [3, 25], "ditch_w_m": [0.08, 0.25], "motor_mix": "gm37_555pm 70%, m330 15%, m107enc 15%"}}
```
Location: `~/rl_runs/mt/best_policy.npz` (the runner's `stuck_escape` / `ditch_cross` skills), or any path passed
as `params.npz`. Export it the same way as ppo_mt.py (`.tmp.npz` then os.replace).

## 3. Observation spec

### 3a. lite_twist (legacy, 22 per frame; implemented and unit-tested). Do NOT copy items 18-21 into new policies
| # | name | scale | frame | ROS source (rate) | deploy |
|---|---|---|---|---|---|
| 0-2 | vx, vy, wz | m/s, rad/s | horiz. body-yaw | `/odometry/filtered` if fresh, else `/odom` twist (50-100 Hz), tilted by IMU | robot (wheel odom is slip-blind) |
| 3-4 | roll, pitch | rad | REP-103 | `/imu/data` orientation (100 Hz) | robot |
| 5-8 | steer | rad | module | `/joint_states` `*_steer_joint` position (100 Hz) | robot |
| 9-12 | wheel speed | rad/s / 15 | + forward | `/joint_states` `*_wheel_joint` velocity | robot |
| 13 | vbat | V / 12.6 | - | `/battery_state` (10 Hz); default 12.0 | robot |
| 14 | tip margin | 0..1 | - | computed (3c) | estimated, p95 error 0.03 |
| 15 | mean abs slip | ratio | - | computed: `abs(r w - u) / max(abs(u), abs(r w), 5 mm/s)`, u from the velocity source | ~0 with plain wheel odom |
| 16 | lift mean | m / 0.08 | - | `/joint_states` `*_lift_joint` | robot |
| 17 | width mean | m / 0.108 | + wider | `/joint_states` `width_left/right_joint` | robot |
| 18 | slope: board angle | rad | - | PRIVILEGED. Deploy: request `angle_deg` > `/reconfig/status` grade > IMU steepest grade (latched max), clipped to the trained 3-12 deg | replaced (approx.) |
| 19-21 | slope: x - foot, y, height | m | skill | PRIVILEGED. Deploy: dead reckoning, `foot_dist` param, `clip(x - foot, 0) tan(angle)` | replaced (approx.) |
| 18-21 | slip: y, sin yaw, cos yaw, x | m, - | line frame | y, x PRIVILEGED. Deploy: dead reckoning from the skill start | replaced |


### 3v2. mt_modules v2 (CURRENT): 160 per frame = tasks_env.py `_obs_now` 'deployable-v1' (audited 24 Dec 23:35)
Verification: `test_rl_obs.py` drives MultiTaskEnv (ditch, stuck, steps; noise off) and feeds the runner's MTObsV2
the same state as canned robot messages. **All 160 elements match to 3e-8** (with the env's wheel contact points;
the node's nominal wheel points give the same values). Training-side augmentation is excluded from the comparison
because the robot's own latency replaces it: the scan buffered 4 steps, the 10 Hz current hold. Through a 5 cm
ElevGrid (as from `/elevation_map/cells`) the scan error is up to 7 cm, only in cells that straddle a step edge.

| # | name (obs_spec) | value | frame | ROS source (rate) | trained noise / latency (tasks_env) | deployable? |
|---|---|---|---|---|---|---|
| 0-1 | imu_roll, imu_pitch | rad | vs gravity, REP-103 | `/imu/data` orientation (100 Hz) | N(0, 0.5 deg) + bias N(0, 1 deg)/episode; obs delay 1-2 steps | yes |
| 2-4 | gyro_x/y/z | rad/s | body (IMU site) | `/imu/data` angular_velocity | N(0, 0.02) | yes |
| 5-7 | odom_vx, vy, wz | m/s, rad/s | body (along the surface) | **`/odom` twist as is** (swerve_odometry: LSQ wheel FK = tasks_env._odom); NOT `/odometry/filtered`, NOT tilt-projected | scale U(0.95, 1.05)/episode, N(0, 0.02) | yes (slip-blind as on the robot) |
| 8-11 | steer_* | rad | module | `/joint_states` `*_steer_joint` (100 Hz) | N(0, 0.01) | yes |
| 12-15 | wheel_w_* | rad/s / 15 | + forward | `/joint_states` `*_wheel_joint` velocity | N(0, 0.2) | yes |
| 16-19 | motor_I_* | abs(A) / 8.5 (magnitude, as the VNH5019 CS reads) | - | `/motor_model/state` `i_motor` (10 Hz), abs taken by the runner; robot: board raw current | gain +-10 %/episode, 10 Hz hold, N(0, 0.1 A) | yes (tasks_env 23:26 trains on abs(I): FIXED) |
| 20-23 | lift_* | m / 0.08 | - | `/joint_states` `*_lift_joint` | N(0, 1 mm) | yes |
| 24-25 | width_left/right | m / 0.108 | + wider | `/joint_states` `width_*_joint` | N(0, 1 mm); trained with L = R command | yes |
| 26 | battery_v | V / 12.6 | - | `/battery_state` (10 Hz) | N(0, 0.05 V) | yes |
| 27 | skill_time_frac | t / max_time[task] | - | runner clock since the skill start | exact | yes (budgets must match: put them in `spec`) |
| 28-35 | task_* one-hot | 0/1 | - | request skill | exact | yes |
| 36-40 | goal x/2, y/2, min(dist, 4)/2, sin, cos heading error | m, - | body-yaw of the dead-reckoned pose | request `params.goal` [x, y, yaw] (skill frame) + dead reckoning EXACTLY as tasks_env.dr: the `/odom` twist as is, Euler at 20 Hz, yaw = integrated wz, from the skill start; zeros for stuck | odometry noise N(0, 0.02) before integration (drifts with slip like the robot) | yes (tasks_env 23:26: FIXED; runner integrate() == env.dr to 0 in the test) |
| 41-44 | stuck_* corner one-hot | 0/1 | - | BT Classify `stuck_corners` -> `params.corner`; zeros for other tasks | exact | yes |
| 45-159 | elev (115) | (h - median h at the 4 wheel contacts) clip -0.15..0.30 m / 0.1; unknown = 0 | body-yaw, gravity-level; x -0.35..0.75 step 0.05, y -0.30..0.30 step 0.15, index = iy * 23 + ix | `/elevation_map/cells` (PointCloud2 x y z, odom frame, 5 cm cells, 4 Hz) via ElevGrid at the odom pose; NOT `/elevation_map/height` (RViz, quantised 0..100) | N(0, 2 cm) + offset N(0, 1 cm)/episode; 10 % cells dropped, 50 % for x < 0.15 m; 4 steps extra delay (250-300 ms total) | yes, caveats: 5 cm cell quantisation (a cell on a step edge reads the full step height, so jitter the scan points +-2.5 cm in training); cells behind / under the robot exist only from map memory |

**Privileged / not deployable: none of the 160 elements.** The two mis-modelled ones are FIXED in tasks_env.py
23:26: the goal now comes from the wheel-odometry dead-reckoned pose, and the current is abs(I). The runner matches
both.

Recommended, not required: the +-2.5 cm scan jitter, and `max_time` in `spec`. The runner computes the tip-margin
safety check itself (3c); it is not an observation in v2.

### 3b. mt_modules v1 (superseded, still accepted): 87 per frame = tasks_env.py `_obs` of 24 Dec, with the deploy fixes marked FIX)
Noise / latency are what the TRAINER must inject (per step unless noted). They are what the robot gives.

| # | name | scale | frame | ROS source (rate) | train noise / latency |
|---|---|---|---|---|---|
| 0-1 | roll, pitch | rad | REP-103 | `/imu/data` orientation (100 Hz; BMI088 + complementary filter) | N(0, 0.5 deg) + per-episode bias U(+-1 deg); 10 ms |
| 2-4 | gyro x, y, z | rad/s | body | `/imu/data` angular_velocity | N(0, 0.02) |
| 5-7 | vx, vy, wz | m/s, rad/s | horiz. body-yaw | odom twist tilted by IMU (50-100 Hz) | N(0, 0.02 m/s); **>= 30 % of episodes: wheel-odometry estimate (LSQ of the module velocities) instead of the true velocity** (slip-blind, as on the robot); 20 ms |
| 8-11 | steer | rad | module | `/joint_states` | N(0, 0.01) |
| 12-15 | wheel speed | rad/s / 15 | + forward | `/joint_states` (encoder) | N(0, 0.2 rad/s) |
| 16-19 | motor current | I / 8.5 A | - | `/motor_model/state` `i_motor` (10 Hz); robot: VNH5019 CS via Teensy | gain x U(0.9, 1.1), N(0, 0.1 A), hold 100 ms (10 Hz) |
| 20-23 | lift | m / 0.08 | - | `/joint_states` `*_lift_joint` | N(0, 1 mm) |
| 24-27 | FIX: spring estimate | m / 0.02 | - | NOT a sensor: the quasi-static estimate `q = clip((Fz - m g / 4) / 1910, -0.025, 0.0095)` from IMU attitude + lifts (rl_skill_core.LiteObs.tip_margin computes it). Train with the SAME estimate, or put zeros here | - |
| 28-29 | width L, R | m / 0.108 | + wider | `/joint_states` (robot: ONE width, L = R) | N(0, 1 mm) |
| 30 | vbat | V / 12.6 | - | `/battery_state` (10 Hz) | N(0, 0.05 V) |
| 31 | time fraction | t / max_time[task] | - | runner clock | exact |
| 32 | tip margin | clip -1..1 | - | computed (3c) | N(0, 0.03) |
| 33-40 | task one-hot | stuck ditch slope side steps narrow slip omni | - | request skill | exact |
| 41-45 | goal | dx/2, dy/2 (m, body-yaw), min(dist, 4)/2, sin, cos heading error | skill | request `params.goal` [x, y, yaw] + dead reckoning | position random walk 1 cm/s |
| 46-49 | stuck corner one-hot | - | - | BT Classify `stuck_corners` -> `params.corner` | exact; zeros for other tasks |
| 50 | FIX: stuck h_rel | m / 0.05 | - | NOT from the suspension. Use the corner's height vs the plane of the other three from **IMU attitude + lift joints** (stuck_escape.low_corner) | N(0, 5 mm) |
| 51-85 | height scan 7 x 5 | (h - h_ref) clip -0.15..0.3 / 0.1 | body-yaw; x -0.3..0.6 m, y -0.35..0.35 m (x-major, 5 y per x); h_ref = median under the wheels | `/elevation_map/height` (elevation_mapper, odom-frame grid, 4 Hz publish, depth camera <= 6 Hz) sampled by the runner | N(0, 2 cm); **10 % cells dropped -> 0**; whole scan 250 ms old (map latency); cells under the body (x < 0.15) often unobserved: drop 50 % of them |
| 86 | level | - | - | FIX: deploy constant 1.0. Better: remove it (curriculum level is not an observation) | - |

Any change to this list (count, order, scale) = contract v2. Bump `contract`, update `obs_names`, and tell the runner
owner. The runner rejects shapes it does not know.

### 3c. Computed signals (identical on the trainer side)
- Tip margin: masq_lite `_attitude` support-polygon formula. Inputs: body plane from IMU roll / pitch; lean = plane
  slope of (lift - q); terrain plane = body plane - lean; CoG height 0.1687 + 0.4015 x mean lift; tangential
  specific force from the IMU accelerometer, low-passed 50 ms; wheel half-width edge from the steering angles.
  Returns min(longitudinal, lateral) margin.
- Slip ratio: wheel speed vs the contact velocity from the velocity source.

## 4. Action spec
### lite_twist (3)
`a in [-1, 1]^3` maps to a `/cmd_vel` Twist at 20 Hz: vx = 0.5 a0 m/s, vy = 0.5 a1 m/s, wz = 2.0 a2 rad/s. It goes
through swerve_driver.py: 0.6 m/s^2 / 2 rad/s^2 ramp, steering slew 2.7 rad/s, 0.3 rad gate, 15 rad/s wheel cap.

### mt_modules (14)
| # | name | mapping | limits (hardware) | ROS output |
|---|---|---|---|---|
| 0-3 | steer FL..RR | a x pi/2 rad | +-pi/2; joint 3 rad/s | `/rl_skill/module_cmd` [0:4] |
| 4-7 | wheel FL..RR | a x 10 rad/s | +-10 rad/s (0.40 m/s); motor_model torque / current limits | `/rl_skill/module_cmd` [4:8] |
| 8-11 | lift FL..RR | 0.04 + 0.04 a m | 0..0.08 m, 12 mm/s | `/rl_skill/module_cmd` [8:12] and `/reconfig/corner_override` (lift_arbiter, top priority) |
| 12-13 | width L, R | 0.006 + 0.114 a m | -0.120..+0.108 m (the driver clamps the top to 0.108), 45 mm/s ramp | `/rl_skill/module_cmd` [12:14] -> driver passthrough: mean of L and R (ONE width on the robot) |

Hard requirements for the trainers:
- (a) Train with L = R width, or accept that the runner sends their mean.
- (b) Wheel and steer commands are applied through swerve_driver's opt-in module passthrough (24 Dec; see below):
  one `/rl_skill/module_cmd` message of 14 values; width = mean of L and R, ramped by the driver.
- (c) Optional, recommended: also export a 3-value twist head (as lite) for skills that do not need per-wheel
  control. That path works today.

## 5. Training requirements (sim-to-sim: MuJoCo / Warp -> Gazebo -> robot)
- Motor: gm37_555pm_12v_250rpm_enc (the Gazebo default since 24 Dec, run by motor_model.py) as the main DR class.
- Latency: 0-2 control steps (0-100 ms) on the action, plus the per-signal obs latencies above.
- Noise: as in the table in 3b. Episode-level biases (IMU 1 deg, current gain 10 %).
- Grip / payload / SoC DR as tasks_env.py (mu x0.8-1.2, payload 0-2 kg, SoC 0.55-1).
- Start states must include the BT's trigger states, not only "1 m before the obstacle":
  - slope: already ON the grade, stalled, v = 0 (the BT calls the skill after no-progress);
  - stuck: after Stop + Classify, robot at rest;
  - ditch: front wheels at the edge.
- Terminations must be checkable from deployable signals (section 6). Ground truth may decide success in training
  only if the deploy check below agrees with it.

## 6. Trigger / termination signals
Request: `/rl_skill/request` (std_msgs/String JSON): `{"skill": name, "params": {...}}` or `{"cancel": true}`.
Status: `/rl_skill/status` (JSON, 5 Hz and on each change). Fields:
- `state`: idle | running | succeeded | failed
- `skill`, `reason`, `t`, `elapsed`, `steps`
- `progress`: skill-frame x, y, yaw_rel, angle
- `action`, `flags`

| skill | trigger (planned BT integration, after training) | deploy success check | failure |
|---|---|---|---|
| slope_climb | `/reconfig/status` flag `climb_limited`, or stuck while abs(pitch) >= 8 deg | dead-reckoned distance up the grade >= `success_up` (2.5 m; 1.5 m when started on the slope) | abs(y) > 1.9 m, 40 s |
| slip_recovery | request | x >= 4 m, abs(y) < 0.15 m, abs(yaw) < 0.15 rad (skill frame) | abs(y) > 2 m, 20 s |
| stuck_escape | BT recovery (Stop -> Classify -> extract fallback) | corner h_rel < 15 mm (IMU + lifts) and moved >= 0.12 m | 45 s |
| ditch_cross | request (BT flag `ditch_wide` planned) | within 0.10 m of `params.goal` | 40 s |
| side / steps / narrow / omni | request | within 0.10 m of the goal | max_time[task] |

The runner hands back on every skill: zero twist, lift overrides released, status failed + reason. Triggers:
- abs(roll) or abs(pitch) > 28 deg
- tip margin < 0.05
- any drive current > 8 A for 2 s
- BMS cut
- IMU / odom / joint_states stale > 0.5 s
- non-finite obs or action
- max_time, cancel, or a new request

Train the policies so they never need these limits: penalise tilt above 25 deg and currents above 0.6 I_stall.
