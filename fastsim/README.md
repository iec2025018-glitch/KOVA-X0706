# fastsim: fast simulators for masqiller (stage G RL and large test batches)

Gazebo Sim 10 / DART runs masqiller at about 0.4-0.5x real time on this laptop. `fastsim` adds two faster models,
built from the same robot data (the xacro-processed URDF, `motor_model.yaml`, `grip_presets.yaml`):

| | `lite/` (works now) | `mjcf/` (ready, needs MuJoCo) |
|---|---|---|
| what | numpy-only, batched over N envs: 3-DOF planar dynamics + quasi-static pitch / roll | full 3-D multibody MJCF generated from the URDF |
| speed | 1 env: ~1500-1800 steps/s (15-18x RT); 1024 envs: ~250k-320k env-steps/s per process (2500-3200x RT); 4 processes: ~1.1M env-steps/s | not measured (MuJoCo is not installed) |
| validated | yes, against the existing Gazebo results (tables below) | XML structure only; `check_mjcf.py` is ready for the dynamic check |

Shared code: `masq_params.py` (URDF parse + FK + lumping, motor constants identical to `motor_model.py`, grip presets),
`pngio.py` (numpy PNG read / write, no PIL).

## lite: what it models

* **Body**: planar (x, y, yaw) rigid body, mass 14.96 kg, Izz 1.16 from the URDF; CoG height 0.175 m + 0.42 x lift.
  Linearly implicit Euler at dt 0.01 s with the wheel speeds eliminated by a Schur complement onto the 3 body DOF,
  1-2 re-linearisation passes (active set for duty / current / torque limits, Picard update of the tyre gains).
* **Attitude** (quasi-static): least-squares plane through the four wheel contact heights (terrain + lift - spring
  compression), twist residual, spring lean of the CoG; static + inertial load transfer from the specific force at the
  CoG height; tip margin on the wheel-edge support rectangle (A7 tip angles within 1.1 deg of Gazebo).
* **Swerve driver** (lite2, `driver_rev='common_gate'`, default): port of the current `swerve_driver.py` common steer
  gate: 50 Hz driver tick (wheel commands held between ticks), accel ramp 0.6 m/s^2 / 2 rad/s^2, IK with the +-90 deg
  flip nearest the measured angle, steering slew 2.7 rad/s; if any moving module is > 0.3 rad off its target ALL wheels
  get 0 and the body ramp is frozen, after 1.5 s it falls back to per-module gating, otherwise all wheels get one
  cos(max error) factor; 15 rad/s cap, width feed-forward. `driver_rev='legacy'` = the old per-module gate (lite1).
* **Steering servo** (`steer_servo='gz'`, default): gz_ros2_control position command = P velocity 10/s, clipped at
  3 rad/s (measured lag 16-19 deg behind the 2.7 rad/s slew in Gazebo). `'lag30ms'` = lite1.
* **Terrain gravity** (`grav_model='wheel'`, default): besides the body-plane gravity, each wheel's normal force acts
  along its local terrain normal relative to the plane (bump / terrace resistance and its yaw moment). `'plane'` = lite1.
* **Motor / driver / battery**: per-wheel DC motor line + gearbox (same constants as `motor_model.py`: R, Ko, eta, I0;
  variants 330rpm, 107rpm, ..._eta06, _enc), duty PI speed loop, VNH5019 / L298N (voltage drop, on-resistance, current
  limit), gearbox back-drive friction (holds on slopes when not motoring), 3S LiPo OCV table + R0 + RC sag + cutoff,
  electronics load.
* **Tyres**: per wheel, slip ratio and slip angle with the linear slip law of the grip presets (s = c_long Fx/Fz,
  tan a = c_lat Fy/Fz) under a friction circle mu Fz; per-surface mu / c from `grip_presets.yaml`, per-env or per
  terrain patch (`MuPatches`).
* **Terrain**: `Flat`, `Incline`, `SlopeBoard` (the C1 board), `Step` (wheel-envelope ramp), `HeightField` (array or
  PNG, wheel-centre envelope, bilinear), `MuPatches` (grip patches).
* **Envs** (`envs.py`, gym-like `reset()` / `step()` -> obs, reward, done, info, auto-reset): `GoalEnv`, `SlopeClimbEnv`,
  `SlipRecoveryEnv`, with domain randomisation (payload 0-3 kg, grip preset and mu x0.8-1.2, gearbox eta x0.8-1.2,
  SoC 0.55-1, action latency 0-2 steps, observation noise) and `heuristic()` baselines.

**lite does NOT model**: chassis / rock / obstacle collisions (only the four wheel contacts on a height function),
wheel lift-off dynamics, bouncing and suspension oscillation (the suspension is static), pitch / roll dynamics (it is
quasi-static: no rollover dynamics, only a static tip check), steps higher than the wheel envelope handles (it is a
smooth ramp of max gradient 20, not an impact), terrain deformation / sinkage, the lift and width axes as dynamic
loads (they are kinematic offsets with rate limits), sensors (no lidar / camera; the obs are state + noise).

### Gazebo-compat mode: `load_filter_tau`

`MasqLite(..., load_filter_tau=0.3)` (also on every env) reproduces the Gazebo motor model's lagged load sensing for
sim-to-sim checks. Default 0 = physical. Background (finding, not changed in Gazebo):

* `~/ros2_ws/src/swerve_sim_env/config/masqiller_models/motor_model.yaml:44` `effort_filter_s: 0.3`
* `~/ros2_ws/src/swerve_sim_env/scripts/roboterrain/motor_model.py:100` (`self.tf = c.get('effort_filter_s', 0.04)`),
  `:128-133` (`filt()`: first-order low pass `a = dt / (tf + dt)` on the measured joint effort and acceleration),
  `:153` (`tau_L = s * eff_dir - inertial_effort_ratio * Jveh * acc_f`, the load the motor model computes its speed
  limit against).

The yaml comment says why it is 0.3 s: the 4-wheel effort is a small difference of saturated (+-1.4 N m) front / rear
servo efforts and is only right on average; 0.08 s let a 2.3 Hz speed staircase through. So it is **numerical smoothing
of a Gazebo artefact, not physics**: a real JGB37 on a VNH5019 sees its load through L/R of about 2 ms plus the
mechanics. Effect: on entering a slope Gazebo's motor keeps the unloaded speed for about 0.3-0.5 s (motor diag at
t = 3.5 / 4.0 / 4.5 s: gz sensed load 0.011 / 0.051 / 0.093 N m vs true 0.051 / 0.117 / 0.128), about 9-15 cm of
extra climb at 0.3 m/s. **Gazebo is optimistic on slopes**; with the filter emulated lite closes most of the slope
ladder gap (table below).

### Gazebo-compat motor: `motor='gz'`

`MasqLite(..., motor='gz')` is a vectorised port of the Gazebo `motor_model.py` DRIVE path (speed-command model: 0.3 s
filtered MEAN wheel effort, inertial_effort_ratio 0.5, available / brake torque lines, drive floor margin 0.3,
ratio-preserving cap, track window 3 rad/s) driving rigid 1.5 N m velocity servos as in gz. Use it only for sim-to-sim
replays; the default `motor='dc'` (duty PI + DC motor) is the physical model for RL.

## Validation against Gazebo (existing results, `lite/validate.py`, 31 s)

Full tables: `lite/results/validation.md`.

| test (Gazebo source) | agreement |
|---|---|
| A7 static tip angles, 18 cases (`a7/tables.md`) | lite - gz mean +0.52 deg, max 1.10 deg (A7 gate 2 deg) |
| A6 drawbar slip, all surfaces (`a6/sim_tables.md`) | slip and speed match to ~0.001-0.01 below the limit; push-back thresholds match; knife-edge cases at DP/W = mu differ (default 0.4 / 1.0, asphalt 0.8, grass 0.4) |
| A6 climb slip 5-45 deg | match to ~0.01 slip; fail angles identical (sand 20, grass 25, asphalt 40) |
| A6 hold, first slide angle | identical on asphalt 40, grass 25, sand 20; default > 45 (gz 45) |
| A6 lateral drift, steer 0 | within 0.1 deg (sand 0.4 at the limit: -71.5 vs -78) |
| A6 lateral drift, crab 30-60 deg | differs up to ~4 deg (gz WheelSlip has a separate compliance per direction; lite uses a combined friction circle) |
| motor diag, 330 rpm eta 0.6 VNH, 5 deg (`results/motor_diag_fixed.txt`) | steady load 0.1279 vs 0.1275 N m, motor current 0.738 vs 0.737 A; transient differs by the 0.3 s filter (above) |
| phase-1 steady moves | forward 0.300 vs 0.305 m/s (gz servo runs ~1.7 % fast), sideways 0.300 vs 0.297, spin 0.80 vs 0.78 rad/s, steering angles equal (mod the +-90 deg flip) |
| C1 slope ladder, 8 motor / driver variants x 5 angles (`results/slope_vnh_*.txt`, `slope_l298_*.txt`) | physical lite2: progress - gz mean -0.051 m (lite1 -0.087); success class agrees 39 / 40; ">= 0.3 m" agrees 38 / 40 (lite1 36). **Gazebo-compat (`load_filter_tau=0.3`): mean +0.005 m (lite1 -0.037), mean abs 0.020 m (0.049), success 40 / 40, ">= 0.3 m" 40 / 40 (38)** |
| battery current on the ladder | lite lower (gz charges motoring / stall current while holding; lite's gearbox friction holds the slope at ~0 A) |

The one ladder case that disagrees (physical mode): **L298N, 330rpm_eta06, 5 deg**: gz 0.762 m success, lite 0.690 m
"slow" (v_end 0.286 m/s, 1 cm short of the 0.70 m line). It is a knife edge: through the L298N (1.9 V drop, 0.65 ohm)
the motor's available torque at 7.5 rad/s is ~0.128 N m, equal to the 5 deg load 0.128 N m, so the speed sags slowly
on the board. Gazebo gets there because its motor sees the load 0.3 s late and its servo runs 1.7 % fast; with
`load_filter_tau=0.3` lite also succeeds. (lite2: lite 0.683 m physical.) The two ">= 0.3 m" misses in physical mode
are near the threshold: VNH 330rpm_eta06 10 deg (gz 0.344, lite2 0.247) and L298N 330rpm 5 deg (gz 0.34, lite2
0.262); compat mode agrees on all 40.

### Rough terrain (Rubicon heightmap) and the steering transient

`gz/rough_traj.py` + `gz/run_rough.sh` log a 23 s command schedule (forward, crab = 0 -> 90 deg steering step, spin,
arc, diagonal reverse, crab) on `rt_rubicon.sdf` through `sim_gate.sh`; `lite/rough_compare.py` replays the command log
in lite on the same Heightmap.png and reports position / yaw / roll / pitch error, per-segment distance and yaw, and
steering settle times. `gz/rough_set.py` + `gz/run_rough_set.sh` (ROS_DOMAIN_ID 103, partition fastsim_set,
`motor_model:=true`) add a 33 s, 7-maneuver set (forward, spin, crab left / right, arc, reverse, spin-) at Rubicon
spots A (0.4 deg), B (3.5 deg uphill), C (6.1 deg uphill) and on the flat masqiller_test world (F), logging steer /
wheel commands, efforts and `/motor_model/state`; `gz/run_rough_set2.sh` queues a repeat of A (A2) and a second
rough_traj spot (R). `lite/rough_compare.py` picks up every `gz_logs/rough_set_*.jsonl` and compares lite1 /
lite2 / lite2_gzcompat open loop and anchored per maneuver (lite re-set to the gz state at each maneuver start).

**Why lite1 failed on Rubicon (fixed in lite2):** (1) its driver was the old per-module gate; Gazebo runs the common
steer gate, whose ramp freeze explains the "stuck" 83 deg steering and the FL swing to -74 deg (a replay of the driver
on the gz steering log reproduces them exactly); (2) its steering servo was a 30 ms lag instead of gz's P 10/s;
(3) it had only body-plane gravity, no per-wheel bump resistance.

**Acceptance thresholds** (per maneuver, anchored): distance and yaw within 25 % of gz, or abs error <= 0.03 m /
5 deg; moving-vs-stalled class must agree (0.05 m / 10 deg); a log passes with >= 75 % of maneuvers. Open loop:
position RMS <= 0.1 m per 1.4 m of path, yaw RMS <= 10 deg; flat (F) per-maneuver ratio 15 %.

**Results** (open loop pos RMS m / yaw RMS deg / maneuvers passed, lite1 -> lite2): original Rubicon log 0.272 / 38.9
-> 0.114 / 10.7 (final yaw error +52.7 -> +16.4 deg, final position 0.77 -> 0.41 m; anchored 3 s spin 71.6 -> 34.9 deg, gz 21.4); B 0.372 / 29.4 / 1 of 7 -> 0.146 /
11.3 / 7 of 7; flat F 0.100 / 10.7 -> 0.037 / 3.4, 6 of 7, pass. Not yet matched: spot A (gz stalls on near-flat
ground: 0.9 s of zero motor output with 5 rad/s commanded, spin stops at 63 deg, the arc barely moves; looks like a gz
motor-model artefact of the 0.3 s filtered servo-fight effort + ratio cap; A2 checks repeatability) and spot C (lite2
spin stalls at 17 deg vs gz 73 deg: the RR wheel sits on a 14.5 deg terrace ramp that gz's rigid 1.5 N m servo pushes
over). The final crab of the original log (gz 0.01 m, lite 0.30 m) is a gz steering stall (RR stuck at 68-70 deg,
terrain / rock contact lite does not model).

**Heightmap caveat:** Rubicon `Heightmap.png` is 8-bit (513 px over 37.5 m, z range 5 m): 19.6 mm height steps per
73 mm pixel, i.e. 2 cm terraces with 15 deg local ramps. With the JGB37-520 330 rpm at eta 0.297 (stall ~0.105 N m per
wheel, total traction ~10.5 N, ~7 % of weight) those terraces stall the robot in both sims; they are a rendering
artefact of the 8-bit map, not real terrain.

## Speed (`lite/bench.py`, one process, BLAS threads 1, machine load ~5.5)

| what | N=1 | N=64 | N=1024 |
|---|---|---|---|
| physics, flat, passes=1 (steps/s) | 1787 (18x RT) | 1311 (839x RT) | 311 (319k env-steps/s, 3187x RT) |
| physics, flat, passes=2 | 1543 (15x) | 1022 (654x) | 241 (2466x) |
| physics, slope board, passes=2 | 1254 (13x) | 1083 (693x) | 237 (2423x) |
| physics, Rubicon 513x513 heightmap, passes=2 | 1412 (14x) | 1025 (656x) | 251 (2567x) |
| SlopeClimbEnv.step (20 Hz control, 5 substeps, DR on) | 350 (17x) | 257 (823x) | 63 (3239x) |
| 4 processes x 1024 envs, flat, passes=1 | | | 1.12M env-steps/s (11 000x RT) |

Versus Gazebo at ~0.45x RT: ~40x faster for one robot, ~7000x for one process of 1024 envs. Numbers vary about 2x
with machine load (an earlier run at load 12.9 gave about half of these). The step is numpy-call-overhead bound at
small N and memory-bound at large N; the 3x3 body solve is closed form (no LAPACK), so 256-1024 envs per process and
up to 4 processes is the sweet spot here. `passes=1` is enough for RL (the env default); use `passes=2` for
validation (it removes a rare servo-saturation 2-cycle).

## mjcf: MuJoCo model generator

`mjcf/gen_mjcf.py` writes `masqiller.xml` (plus `--terrain slope:DEG | step:H | hfield:example | hfield:rubicon |
hfield:PNG[:sx[:sy[:zmax]]]`, `--lift`, `--width`, `--variant`, `--driver`, `--surface`, `--wheel dc|velocity`):

* chassis = one free body lumping every link not below a steer joint at the chosen lift / width (both are slow axes:
  configuration offsets; regenerate to change). Mass 14.957 kg total (checked against the URDF).
* per corner: steer hinge (+-90 deg, position servo, 1.2 N m) -> suspension slide (k 1910 N/m, springref -19.2 mm,
  damping 67, travel -25 / +9.5 mm; static deflection -2.8 mm) -> wheel hinge, cylinder r 40 mm x 30 mm, priority 1.
* drive = voltage-controlled DC motor as `<general>`: gain eta Ko / R, affine bias -eta Ko^2 / R * qdot, armature
  J_rotor N^2, frictionloss eta Ko I0, forcerange from the driver current limit; ctrl = armature volts. The duty PI,
  L298N drop, battery sag and back-drive friction belong in the Python control loop (as in lite). `--wheel velocity`
  gives Gazebo's ideal 1.5 N m velocity servo instead.
* sensors: base pose, IMU gyro / accelerometer, joint positions / velocities, drive forces.

Validation done without MuJoCo: XML well-formed, unique names, every actuator / sensor reference resolves, 8 actuators,
positive-definite inertias satisfying the triangle inequality, total mass = URDF, static deflection inside the travel,
hfield file exists (`gen_mjcf.py --check`). Pending: `mjcf/check_mjcf.py` (settle, 6 V drive speed, crab steering)
runs once mujoco is installed. Not modelled in the MJCF: tyre slip compliance per preset (MuJoCo soft contact instead),
dynamic lift / width axes, the steering rate limit (enforce in the controller).

### Installing MuJoCo (the user runs this; nothing was installed)

`python3 -m venv` exists but `ensurepip` is missing and pip is not installed. MuJoCo Python wheels exist for CPython
3.14 (cp314 manylinux x86_64 for 3.15 - 3.17; 4.x is the new split `mujoco-core` package). apt only has the C library
(`libmujoco-dev 3.5.0`), no Python bindings.

    sudo apt install python3.14-venv
    python3 -m venv --system-site-packages ~/venvs/mujoco      # keeps the system numpy / rclpy visible
    ~/venvs/mujoco/bin/pip install "mujoco==3.17.0"
    ~/venvs/mujoco/bin/python ~/swerve_metrics/fastsim/mjcf/check_mjcf.py

(`3.17.0` pins the 3.x API the generator was written for; `pip install mujoco` gets 4.1.0, which should also load the
XML but is untested.)

## How stage G RL would use this

1. **Train in lite**: vectorised envs (`envs.py`, 256-1024 per process, up to 4 processes): ~65k env-steps/s per
   process at 20 Hz control = thousands of robot-hours per day. Domain randomisation on (payload, grip, eta, SoC,
   latency, noise); policies act through the real swerve driver (twist actions), so the action interface is
   `/cmd_vel`, the same as on Gazebo and on the robot.
2. **Sim-to-sim gate in Gazebo** before anything goes near hardware: run the trained policy as a ROS node on the
   Gazebo courses (C1 slope ladder, validation_courses, Rubicon / Yosemite). Train with `load_filter_tau=0` (physical),
   then test in lite with `load_filter_tau=0.3` too: if the policy only works in one of them it is exploiting the motor
   lag and will not transfer. Compare success rates per course; a gap larger than the lite-vs-gz validation error above
   (slope progress ~0.05-0.09 m, tip 1 deg) means the policy exploits a lite simplification.
3. **What to keep out of lite-trained policies**: behaviour that depends on chassis collisions, rocks, wheel lift-off or
   dynamic rollover (lite has none of them). Train those cases in MuJoCo (`mjcf/`) once it is installed, or fine-tune
   in Gazebo.
4. **Re-validate after model changes**: `python3 lite/validate.py` (22 s) regenerates every table above from the
   current Gazebo result files; `python3 lite/rough_compare.py` after a new Gazebo rough-terrain log.

## Files

    masq_params.py         URDF / motor / grip parameters (one source for lite and mjcf)
    pngio.py               PNG read / write (numpy + zlib)
    lite/masq_lite.py      the batched simulator (MasqLite)
    lite/terrain.py        terrains
    lite/envs.py           RL envs + heuristics
    lite/validate.py       validation vs Gazebo -> lite/results/validation.md / .json
    lite/bench.py          benchmark -> lite/results/bench.md
    lite/rough_compare.py  Rubicon replay vs the Gazebo log -> lite/results/rough_compare.md / .json
    gz/rough_traj.py       Gazebo logger (runs inside masqiller_tests/harness_w.sh)
    gz/run_rough.sh        queues that run through sim_gate.sh (ROS_DOMAIN_ID 102, GZ_PARTITION fastsim_rough)
    gz/rough_set.py        Gazebo 7-maneuver logger (steer / wheel cmds, efforts, motor_model state)
    gz/run_rough_set.sh    queues rough_set at Rubicon spots A, B, C + flat F (ROS_DOMAIN_ID 103, fastsim_set)
    gz/run_rough_set2.sh   queues A2 (repeat of A) and R (rough_traj at a second spot)
    mjcf/gen_mjcf.py       MJCF generator + structural check;  mjcf/check_mjcf.py  dynamic check (needs mujoco)
    mjcf/*.xml             generated examples (flat, slope 15, step 30 mm, example hfield, Rubicon, velocity servo)
