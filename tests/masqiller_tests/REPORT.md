# Masqiller simulation test report (10 Dec 2026)

Every test runs headless, each in its own ROS domain. Scripts and raw results are in `~/swerve_metrics/masqiller_tests/` (results in `results/*.txt`).

## 1. Teleop: driving, chassis width, belt cascade, springs

| Check | Flat + bumps | Yosemite meadow (soil on) | Verdict |
|---|---|---|---|
| Expand to +108 mm per side | 2.5 s | 2.8 s | Pass (0.05 m/s actuator) |
| Compress to −120 mm **while driving** | Both sides together; drift 2 mm | Both sides together | Pass after the driver fix (width feed-forward). Before the fix: one side stuck, 14 cm drift |
| Belt-cascade stages (10 joints, ratios 1/4, 1/2, 3/4) | End positions exact; ≤ 4 mm lag while moving | Same | Pass |
| 4-bar suspension arms (8 joints) | Follow the springs; 3° typical lag, 7° peak | Same | Pass (visual and mass only) |
| Springs over a 15 mm bump | −8 to +7 mm; no stop hits; settle 0.7 s; no bounce | — | Pass |
| One-sided 25 mm bump | 0.5° roll | — | Pass |
| Heading drift while driving | 0.6° | 6.7° (soil) | Pass / soil-limited |

## 2. Physics in each world (moves at 0.3 m/s; sprint command 0.8 m/s)

Tracking is the percentage of the commanded speed the robot actually reached.

| World | Forward | Reverse | Crab | Diagonal | Spin | Sprint | Wheel slip | Max tilt |
|---|---|---|---|---|---|---|---|---|
| Flat (1 ms step) | 99 % | 101 % | 99 % | 101 % | 97 % | 77 %* | ≤ 2 % | 0.1° |
| Rubicon, jackvice (new driver) | 99 % | 99 % | 100 % | 98 % | 98 % | 72 %* | ≤ 4 % | 14° (was 34° and one rollover) |
| Yosemite meadow, soil on | 16–24 % | 16–40 % | 18–42 % | 31–36 % | 24 % | 7 % | 50–75 % | 3° |

\* The driver caps speed at 0.6 m/s (15 rad/s wheel speed), so 75 % of the 0.8 m/s sprint command is the ceiling.

## 3. Other checks

| Test | Result | Verdict |
|---|---|---|
| **Step-size convergence** (1 ms vs 0.5 ms) | Moves agree within 1–3 %. Spin differs by 5.6 %. Rest spring position differs by 1.4 mm. | Pass (borderline on spin) |
| **Payload +3 kg** (flat) | Sag 4.5 mm; driving unaffected | Pass |
| **Payload +6 kg** (flat) | Sag 9 mm (matches the workflow's "about 8 mm"); **springs sit on the bump stop** (+9.5 mm) during every move | **Design issue** |
| **Payload +6 kg** (Yosemite soil) | All springs on the stop; **wheels stall at 1.4 rad/s** against 1.5 N·m of motor torque; 19 % tracking | Motor torque limit reached in soft soil |
| **Side wind**, flat: 10, 20, 30 m/s (9, 37, 83 N) — **INVALID: the force was applied to a link name that does not exist (base_link is merged into base_footprint); re-test queued** | No drift, no roll at rest; no effect while driving | Negligible: tyre friction holds about 147 N |
| **Side wind**, Yosemite soil — **INVALID, same reason** | 1 mm drift at rest; driving with 20 m/s wind: 40 mm sideways and 3° heading change over 0.15 m | Small effect, only because the soil already limits grip |
| **Temperature** | Gazebo cannot simulate it | Plan: battery and motor derating model (roadmap A5/A9) |
| **Rest stability** | Jitter 0.0–0.4 mm; creep 0–1.3 mm, all worlds | Pass |
| **Steering rate** | 2.5–3.5 rad/s against the 3 rad/s limit | Driver slew lowered to 2.7 rad/s |

## 4. Fixes made today

1. **Driver width feed-forward.** Each wheel adds its arm's sideways speed, so the tyres roll with the width change instead of scrubbing. Compress-while-driving drift fell from 14 cm to 0.2 cm.
2. **Driver acceleration ramp** (0.6 m/s², 2 rad/s²) and **steering slew** (2.7 rad/s). Rubicon sprint tilt fell from 34° to 14°, with no rollover.
3. **Belt cascade and 4-bar arms move.** DART has no mimic joints, so `mimic_follower.py` drives them as position followers. The Gazebo crash came from the joints being registered twice and is fixed.
4. **Controller start-up** tolerates slow worlds (longer timeouts).
5. **Odometry** uses each side's own width.
6. **Yosemite soil acts on masqiller:** `terrain_robot:=masqiller`, plus the launcher `~/swerve_metrics/launchers/yosemite_masqiller.sh`.
7. **New launch options:**
   - `drop_sensors:=tof,d435i,...`
   - `payload_kg:=`
   - `spring_preload_shift:=`
   - `leveler:=true`
   - `cascade:=false`
8. **New node `corner_leveler.py`:**
   - It uses the four lead-screw lifts to balance diagonal wheel loads and, optionally, level the body from the IMU.
   - This targets the Rubicon rest state, where two diagonal springs sit on the stop (+9.5 mm) while the other two hang (−13 and −22 mm).

## 5. Open issues and proposed solutions

| Issue | Cause | Proposed solution | Status |
|---|---|---|---|
| Springs bottom out (payload, slopes) | Only 9.5 mm compression travel above the unloaded ride position (25 mm droop below) | (a) Mechanical: lower the preload collar so the static position sits about 8 mm lower (≈ 17 mm bump travel), or fit a stiffer spring if payload matters. (b) Software: corner leveller on uneven ground | (a) Being tested with `spring_preload_shift:=-0.008`. (b) Being tested on Rubicon |
| Slow simulation (RTF 0.4–0.6; Yosemite 0.27–0.6) | Under test: sensors vs physics. With all sensors off it is still about 0.45, so physics (50-link tree, 1 ms step, 18 follower joints) matters | Attribution runs are queued. Then: lower ToF/camera rates, try `cascade:=false` for long runs, and try the bullet-featherstone engine | Running |
| Top speed 0.6 m/s | Driver wheel cap of 15 rad/s; the true JGB37 gear variant is unknown | Tell us the JGB37 rpm/ratio; then set cap and torque from the datasheet | Needs your input |
| Wheels stall in soft soil with payload | 1.5 N·m motor torque limit, soil drag and extra weight | Confirm the real motor torque (datasheet or bench test); compare with a real grass pull test | Needs hardware data |
| Yosemite soil 50–75 % slip | Soil model tuned for 150 mm wheels; Bekker-type models misjudge small wheels | Keep both modes: hard ground for development, soil as a stress test. Calibrate with a real grass pull test | Needs a real test |
| 4-bar arm lag (3–7°) | Position-follower response | Cosmetic; raise the follower gain later if needed | Low priority |
| LiDAR → /scan | Package missing | `sudo apt install ros-lyrical-pointcloud-to-laserscan` (you) | Needs you |

## 6. Workflow

The full plan is in `~/ros2_ws/src/swerve_sim_env/docs/ROADMAP.md`:

- realism gates A1–A10, then state estimation, navigation, reconfiguration and recovery, vision, the real robot, and RL;
- five research questions and references.

Current position: A1 and A2 pass; A3 mostly passes; A4 is in progress. Next are A7 (tip-over table), A5, A6 and A8, which need hardware measurements. Then Phase 3 (IMU + EKF) once you approve the teleop drive.


## 7. Fix results (added later the same day)

| Fix tested | Result | Decision |
|---|---|---|
| Spring preload lowered 8 mm (`spring_preload_shift:=-0.008`, i.e. the coilover collar backed off) | Empty robot rests at −8 mm, which leaves 17.5 mm bump and 17 mm droop. **+6 kg rests at +1 mm with no bump-stop hits** (was +9 mm and on the stop in every move). Flat-world moves 99–102 %. | **Recommended for the real robot.** It is a sim what-if until the real collar is set; the sim default is unchanged so the sim still matches the hardware as built. |
| Same preload on Rubicon | One wheel now hangs at full droop on the twisted spawn spot; diagonal and spin dropped (31 %, 60 %) | Trade-off: more bump travel means less droop. The robot needs both, which points to the leveller or more total travel. |
| Corner leveller v1 (raised the body 40 mm, adjusted while driving) | Better load sharing at rest, but **rolled over in the sprint** | Rejected |
| Corner leveller v2 (keeps ride height, raises only, adapts only when stopped) | At rest on Rubicon the spring spread went from 32 mm to 15 mm, and the overloaded rear-right corner came off its stop. **But body pitch rose from 11° to 16–17.5°**, because it can only raise corners. | **Off by default.** It becomes Stage D research work (a proper load and stability optimiser, not a single loop) |
| Steering slew 2.7 rad/s | Measured peaks 2.5–3.3 rad/s | Kept |

**Rubicon diagonal and spin vary between runs (31–98 %).** In the poor runs the wheels still turn at full speed, so this is wheel slip on rock, not a motor or steering stall. The result depends on where the earlier moves left the robot on the rock course. A fixed-start, per-move test is needed before any conclusion.

**Speed (RTF) attribution.** All these runs shared the machine with the open Yosemite window and the demo, so treat them as rough:

- all sensors: 0.41
- no sensors: 0.55
- no ToF: 0.27 (noisy, the demo was running at the same time)

The sensors cost roughly 25 %. Physics alone (50-link model, 18 follower joints, 1 ms step) caps the speed at about 0.55 on this laptop. Next steps:

- test `cascade:=false` for long runs;
- try the bullet-featherstone engine;
- lower the ToF rate to 15 Hz;
- repeat on a quiet machine.

## 8. Degrees of freedom (demonstrated in `dof_demo.py`)

| Group | Count | Demo steps |
|---|---|---|
| Body (free-floating: x, y, z, roll, pitch, yaw) | 6 | All driving steps |
| Wheel drive (JGB37) | 4 | 1–13 |
| Steering (NEMA17, ±90°) | 4 | 3–9 (crab ±90°, diagonals, full-circle sweep), 10–11 (spin at ±0.53 rad) |
| Corner lift / ride height (lead screw, 0–80 mm) | 4 | 17–18 (all corners), 19–26 (each corner alone) |
| Track width (belt cascade; one actuator on the real robot, left and right separate in sim) | 1 (sim 2) | 14–16, 27–28 |
| Suspension springs (passive) | 4 | React in every step, most visibly 19–26 |
| **Total** | **23 real / 24 sim** | |
| Coupled (no own actuator): 10 belt-cascade stages, 8 four-bar arms, right arm = left arm | 19 | Move with the width and the springs |

## 9. Next gates: A5 motors, A6 ground grip, A8 sensors

Each needs a few measurements from the real robot, or from one corner module on a bench. The sim-side models can be built now with datasheet values and then replaced with the measured ones.

### A5: motors and actuators

| What to measure | How | Equipment | Goes into the sim as |
|---|---|---|---|
| **Which JGB37 variant** (voltage, gear ratio, rated rpm) | Label or datasheet | — | Wheel speed cap (now 15 rad/s) and torque |
| Drive no-load speed vs supply voltage | Wheel in the air, 6 / 9 / 12 V, read the encoder | Bench PSU, encoder | DC-motor model: speed constant |
| Drive stall torque and current | Lever arm on the wheel pressing a kitchen scale, ramp the PWM until stall | Scale, current sensor (INA219 or ACS712) | Torque constant, current limit (now a flat 1.5 N·m) |
| Drive step response and latency | Send a step command, log encoder at 200 Hz or more with timestamps | Encoder, logic analyser or ROS bag | Acceleration limit, time constant, delay |
| Coast-down | Spin to full speed, cut power, log speed | Encoder | Viscous and Coulomb friction |
| Steering speed under load | Robot on the ground; ramp the step rate until steps are missed | Stepper driver, protractor or encoder | `max_steer_rate` (now 2.7 rad/s), steering effort |
| Steering backlash | Reverse direction and measure the dead angle | Protractor or dial gauge | Deadband in the steering model |
| Lift speed and force under the robot's weight; does it creep? | Lift with the robot on it; leave it loaded for 10 min | Ruler, timer | Lift speed (now 12 mm/s), non-backdrivable check |
| Width actuator speed and force; belt friction | Expand and compress on the ground and in the air | Spring scale, timer | Width speed (now 0.05 m/s), effort, friction |
| Battery voltage sag under load | Log voltage while driving uphill | Multimeter or INA219 | Battery model feeding the motor voltage (A9) |

### A6: ground grip

| What to measure | How | Goes into the sim as |
|---|---|---|
| Static friction μ per surface (plywood, concrete, packed dirt, gravel, grass) | Tilt board: robot with wheels locked, raise until it slides; μ = tan(angle). Repeat sideways. | Per-surface μ in the worlds (now 1.0 everywhere) |
| Drawbar pull vs slip, with 0 / 3 / 6 kg | Robot pulls a luggage scale tied to a post; measure wheel speed vs ground speed (video or odometry) | Wheel-slip compliance; Yosemite soil parameters for 80 mm wheels |
| Sideways force vs steering angle | Crab with a small steering offset, measure side force | Lateral slip model (matters for swerve) |
| Rolling resistance | Tow at constant speed with the scale | Soil and grass drag |
| Sinkage in grass, sand, mud | Ruler after 1 and 5 passes | Yosemite soil model sinkage |

### A8: sensors

| Sensor | Measurement | Goes into the sim as |
|---|---|---|
| IMU | 2–3 h still recording → Allan variance (`allan_variance_ros`) | Gazebo IMU noise and bias terms |
| LiDAR L2 | Still scans of a flat wall at 1, 3, 5 m; dropout on grass and in sun | Range noise, dropout |
| D435i | Depth noise vs distance on a flat wall; holes on grass and in sun | Depth noise model |
| VL53L1X × 8 | 100 readings at 5 distances on grey, black and grass; maximum range in sun | ToF noise, range limit, real update rate |
| All | Time stamps vs arrival (latency); real mounting positions and angles | Delay node; corrected URDF frames |

### What can be done in the sim now, without hardware

1. A DC-motor model for the wheels (torque falling with speed, current limit, battery voltage) using JGB37 datasheet values. **Needs the exact variant.**
2. Datasheet-level sensor noise for the IMU, L2, D435i and VL53L1X.
3. Per-surface friction maps for Yosemite and RoboTerrain from literature values, flagged as uncalibrated.
4. A bench-test logging script, so the real measurements drop straight into the sim parameters.

## 10. Ride height (lifts) fixed

**Problem:** the four lead-screw lifts never raised the chassis. The earlier DoF demo showed lift = 0 throughout, and on Rubicon the lifts crept down at exactly −12 mm/s while commanded up.

**Cause:** this is DART's joint-constraint order. It checks the position limit, then the velocity limit, then the servo, and the servo only acts when neither limit is engaged.
- Under the body's weight, any jolt held the carriage on the 0.012 m/s velocity limit (sliding down, servo ignored).
- That carried it to the lower stop (lift = 0 is the stop), where the position limit then held it for good.
- Tests that ruled out other causes:
  - The ros2_control limiter disabled: no change.
  - Friction and damping set to 0: no change.
  - 5000 N effort: no change.
  - Wide position limits: the joint still sagged, and the body ended up on the ground.
- Held in the air, the lifts moved. So the command path itself was fine.

**Fix (sim only; `spawn_masqiller.launch.py` `fix_urdf` plus new `swerve_sim_env/lift_actuator.py`):**
- Lift joint velocity limit 0.5 m/s, never reached.
- 10 mm of travel margin past 0..80 mm.
- 150 N Coulomb friction, modelling the self-locking T8x2 screw, so the body can't sag before the controllers start.
- `<limits enable="false"/>` for ros2_control.
- The real 12 mm/s screw speed is now applied to the commands by `lift_actuator.py`. Everyone still publishes on `/lift_controller/commands`; the controller's input is remapped to `/lift_controller/slewed`.

**Result** (`lift_test.py`, flat world, with and without the cascade):
- Up: 0 → 80.0 mm on all four corners in 6.7 s (12.0 mm/s). Body z rose 0 → 0.080 m and held level.
- Down: back to 0.0 mm.
- Springs unchanged (±0.2 mm), so the lifts carry the load.

**Visible demo:** `launchers/height_demo.sh` (`height_demo.py`) runs this sequence:
1. Whole chassis up 80 mm.
2. Down to 0.
3. Up again.
4. 40 mm.
5. Nose up, then nose down.
6. Roll left, then roll right.
7. Level.
8. Home.

To change the height by hand: `ros2 topic pub -1 /ride_height std_msgs/msg/Float64 '{data: 0.06}'` (0..0.08 m).

## 11. Auto-levelling re-tested with working lifts (Rubicon, 11° slope)

| Mode | Spring spread at rest | Body pitch at rest | 10 s after a drive |
|---|---|---|---|
| Off | 32.4 mm | 11.2° | spread 21 mm, roll 9.6°, pitch −6.5° |
| Load balance only (`level_body:=false`) | 10.9 mm | 11.6° | spread 14 mm |
| Balance + level (`leveler:=true`) | 9.7 mm | **1.2°** | **spread 5.4 mm, roll −0.5°, pitch 0.2°** |

- With working lifts the leveller does its job: it levels the body on an 11° slope and evens out the wheel loads about 3× better.
- By design it holds still while driving, so the spread rises again during a drive and recovers about 10 s after stopping.
- The earlier results (sections 4 and 7) were invalid because the lifts never moved.
- **Next:** level at low driving speed, then predictive levelling from the lidar/depth heightmap ahead (later, with the nav stack).

## 11b. Levelling while driving slowly

`corner_leveler.py` now schedules its gains on the commanded speed instead of holding whenever it moves:

| Band | What the leveller does |
|---|---|
| \|cmd\| ≤ `still_speed` (0.03) | as before: full gains, raw IMU tilt |
| still_speed < \|v\| ≤ `drive_level_speed` (**0.15 m/s**), \|wz\| ≤ 0.15 rad/s | gains × 0.4, roll/pitch and spring diagonal low-passed (τ 0.8 s), deadbands 1.5° / 3 mm, starts 1 s after entering the band |
| faster, spin in place, or harder turn | hold (as before) |
| width arms moving (+1 s), any speed | hold |
| in the drive band: \|roll\| or \|pitch\| > 20° or tilt rate > 15°/s | hold for 2 s |

`drive_level_speed:=0.0` gives the old behaviour (hold whenever moving). The node also publishes its mode on `/corner_leveler/mode`.

Test: `lev_drive.sh` / `lev_drive.py`, Rubicon 11° slope (−6.5, −2.5, yaw 90°). Each run: 25 s at rest so the leveller levels, then the drive (0.10 m/s forward/downhill for 15 s, then crab 0.10 m/s across for 15 s), then 10 s stopped. Metrics are sampled at 20 Hz during the drive. Spread = max − min of the 4 spring deflections. Its maximum is about 32 mm in every run (one spring bottoms out at some moment), so the mean is the useful number.

| Case | Spread mean (mm) | \|roll\| mean / max | \|pitch\| mean / max | Tracking % (along / across) | Lifts held? | 10 s after stop | Tip |
|---|---|---|---|---|---|---|---|
| 1. Leveller off | 24.3 | 6.0° / 11.3° | 7.6° / 15.1° | 29 / 50 | – | 11.9 mm, roll 7.3°, pitch −6.4° | no |
| 2. Old leveller (hold while moving) | 27.4 | 8.6° / 14.7° | **20.5° / 31.4°** | 98 / 40 | held 100% | 21.8 mm, roll 1.0°, pitch −12.8° | no |
| 3. New, run 1 | **17.4** | **3.5° / 8.5°** | **6.5° / 17.3°** | 99 / 97 | adapting 86%, guard 12% | 1.8 mm, −0.2°, −0.6° | no |
| 3. New, run 2 (final anti-windup) | 20.1 | 3.2° / 9.2° | 6.3° / 15.9° | 100 / 51 | adapting 70%, guard 28% | 7.5 mm, −0.5°, 0.5° | no |
| 4. Sprint 0.8 m/s × 2 s (new, 2 runs) | 22.3 / 20.9 | 6.5° / 12.5° | 8.2° / 13.7° | 64 / 59 | **held, command change 0.0 mm** | 6.0 / 6.4 mm, about 1° | no |
| 5. Slow drive + compress −0.06 m, then crab + expand to 0 (final code) | 24.0 | 8.1° / 17.0° | 3.4° / 16.3° | 94 / 14 | held for 17% of the drive, **command step while width-holding 0.0 mm** | 7.3 mm, roll 5.2° (lifts at end stop), pitch 0.6° | no |
| Extra: 0.25 m/s, old | 29.2 | 8.0° / 15.9° | 14.1° / 22.1° | 100 / 98 | held | 2.5 mm, ~0° | no |
| Extra: 0.25 m/s, new with `drive_level_speed:=0.3` | 17.2 | 3.5° / 11.3° | 5.5° / 15.8° | 99 / 98 | adapting 54%, guard 44% | 17.9 mm, pitch 7.5° (still settling) | no |

- **Holding the rest posture while driving is worse than no leveller.** In case 2 the body was levelled for the start spot (front lifts at 48–80 mm). Once the robot moved onto different ground, that posture tilted it to 31° of pitch (ending at −28.6°), more than with the leveller off.
- Slow-drive levelling roughly halves the roll and pitch while driving compared with hold (roll mean 3.5° vs 8.6°, pitch mean 6.5° vs 20.5°, pitch max 16–17° vs 31°). It also lowers the mean spring spread by about 30%, and in run 1 the body was level again 10 s after stopping.
- Safety: no tip in 11 runs. Sprint and spin hold the lifts exactly. During width changes the lifts are now really frozen (see the second fix below).
- The tilt-rate guard trips on rocks for 7–44% of the drive. That is conservative: the lifts simply wait.
- Two fixes came out of these tests:
  - Anti-windup now takes pitch, roll and twist steps separately when the full step does not fit. Before, one corner at 80 mm froze all three loops (the robot was stuck at roll 7.6° / pitch −9° in the first width run).
  - When the width changes, the roll angle is rescaled so the corner heights stay put. Before, a "hold" still moved the lifts by about 1 mm.
- Run-to-run spread is large on Rubicon: the robot takes slightly different paths, and crab tracking varies from 14% to 98% because of wheels catching on rocks. Read the numbers as trends.
- **Default: `drive_level_speed = 0.15 m/s`** (tested at 0.10 m/s twice; 0.25 m/s with a 0.3 threshold also beat hold, which gives some margin). `leveler` itself stays off by default in the launch file.
- Open: the guard and the 20°/15 °/s thresholds were not tuned against a real tipping case. No IMU noise or real filter delay yet (sensor_noise off). Only one world and one slope tested. Lift travel (80 mm ≈ 9.5° roll) runs out on steeper cross-slopes (width case: 5° roll left over).

## 12. Wheels sink into the Rubicon ground (seen in the GUI)

**Measured** penetration of the wheel cylinders into the heightmap's physics surface, robot at rest:

| Wheel | Penetration |
|---|---|
| Front left | 7.0 mm |
| Front right | 15.1 mm |
| Rear left | 0 |
| Rear right | 0.8 mm |

**Contributing causes:**
- Rubicon's heightmap is an 8-bit PNG (513 × 513 over 37.5 m), giving 73 mm cells and 19.6 mm height steps under an 80 mm wheel.
- The cylinder contact is handled by DART's ODE collision detector.
- The GUI draws the terrain with LOD and a rock normal map, so the drawn rock does not match the physics surface exactly.

**Test queued** (`pen_runs.sh`): cylinder + ODE detector (now), cylinder + Bullet detector, and sphere wheels (`wheel_collision:=sphere`).
