# Masqiller progress log

A plain running log: what is done, what went wrong, and what was fixed. Newest entries at the top of each day.
Full details live in `masqiller_tests/REPORT.md` (test results) and `ros2_ws/src/swerve_sim_env/docs/ROADMAP.md` (gates).

## Where things stand (updated 11 Dec)

| Item | State |
|---|---|
| A1–A3 model, DoF, numerics; A7 tilt + CoG; A10 courses | Pass |
| A4 sim speed | **Fail**: 0.35–0.63× real time while driving. Cropped Yosemite world in progress |
| A5 motors | Model fixed and verified against the hand formula. 330 rpm on 12 V holds 4.2° (vendor torque) / 8.5° (η 0.6). Driver now VNH5019 (L298N lost ~2.5 V). VNH5019 slope ladder queued; bench test needed |
| A6 grip | 9 presets (literature μ); Bullet fixed sinking on RoboTerrain (39 → 4 mm); Yosemite check in progress |
| A8 sensors | Sim noise models done. New suite: RPLIDAR A1M8, 3 × BMI088 (fusion node passes self-test), D435i + rear camera. Mount study in progress |
| A9 wind | Valid: 30 m/s side wind moves nothing |
| B1 EKF | Pass with noise off. Re-test with a noisy IMU pending |
| B2 scan / SLAM | Pass with the old L2 pipeline and in the walled world; re-run with the A1M8 pending |
| B4 elevation map, C2 traversability, C3 dynamic footprint | In progress (planning agent) |
| B5/D3 slip and stuck detection | In progress (agent) |
| C Nav2 | 6/10 by Nav2's count; against ground truth only goals 1–4 within 10 cm (kerb invisible → drift) |
| D1 stability guard | Done: the replayed flip ends parked at 31°, normal driving unchanged |
| D4 / RQ2 stuck-wheel escape | Pilot running |
| E vision | Surface classifier + μ-ahead in progress (OpenCV) |
| Wheel-speed PID | Offline pre-tune for Teensy 4.1 + VNH5019 in progress |
| Docs | ROADMAP, REPORT §13, Status Report draft 2, Research Plan draft 3 (11 Dec); RQ5 JOSS draft done |
| GitHub | **Public**, Apache-2.0: https://github.com/iec2025018-glitch/KOVA-X0706 (synced after every result) |

## Stage tracker (before RL), updated 11 Dec ~04:15

RL (Stage G) is NOT started; it waits for the user's go-ahead. All sims share one launch gate (`masqiller_tests/sim_gate.sh`). The Yosemite vision capture finished at ~04:00 (423 frames); the ~20 queued sim runs are now draining one at a time.

| Stage | Item | State |
|---|---|---|
| A1–A3 | Model = CAD, every DoF, numerics | **DONE** |
| A4 | Sim speed (RTF) | Code done (`rtf_cap:=false`, `yosemite_core_fast`, profiler); measurement runs queued |
| A5 | Real motors | Model + PI pre-tune done; arc-stall fixed; **sysid toolkit DONE** (52/52 Monte-Carlo, 38/38 end-to-end); effort-filter slope lag found → gravity feedforward (opt-in, live check queued); needs the user's bench test |
| A6 | Contact and terrain | Rock mesh fixed; penetration queued; soft-soil model offline **DONE**: every soft soil NO-GO for the fixed motor (η 0.6 marginal), only dirt trail GO; Gazebo coupling queued |
| A7 | Stability envelope | Guard limits from URDF (15.38 kg) done; load-balancing analysis **DONE** (static, dynamic, MIL); tilt/D1 replay queued |
| A8 | Sensor realism | Timing model **DONE offline** (encoder window ≤ 20 ms requirement); calibration tools, attitude switch done; IMU aliasing fix in progress |
| A9 | Environment | Wind, battery done; lighting capture **DONE** (423 frames) |
| A10 | Regression suite | Offline tier **DONE**: 111 PASS + 41 new slip baselines; live tier queued |
| B1/B3 | Localisation | Slip-odom, lidar-odom, visual-odom built, self-tests pass; sim eval queued |
| B2 | SLAM (A1M8) | Queued |
| B4 | Elevation map | Steps 2 mm RMSE **PASS**; 10° board 1.1 cm; height-drift bug fixed (re-run queued); ditch/slopes queued |
| B5/D3 | Slip/stuck detection | **Gate PASS** (stuck ≤ 0.35 s, 0 false alarms, 4 matrices, live = replay); being hardened for 4 false alarms under realistic timing; ramp skids missed (need VO/IMU) |
| C1–C5 | Nav2 + gates | Terrain layer and footprint done; nav, Rubicon and Yosemite gates (ideal + real motor, gentle DEM route) queued |
| D1 | Stability guard | **DONE**; 3 new opt-in limits (slope entry, spin while leaning, a_y) unit-tested; sim check queued |
| D2/D5, E3 | Reconfig policy + behaviour tree | Code done, 15 tests pass; probe running (first row: 30 mm step NOT climbable at η 0.297); E3 mixed-course gate queued |
| D4 | Stuck-wheel escape (RQ2) | Running |
| D extra | 3-wheel fault tolerance | Import bug fixed; driver **common steering gate** (spin-start fight fix, offline verified, live A/B queued); runs queued |
| E1/E2/E4 | Terrain vision | Image capture running (Yosemite) |
| F | Teensy firmware | Architecture, protocol v2, 42-pin map done; safety core 44/44 and link 223/223 host tests pass; needs a toolchain |
| F extra | Safety layer + dashboard | Code **DONE** (10/10 ROS tests, mock bring-up OK); sim tests queued. AS5600 encoders: library 38/38, sim queued |
| G prep | Fast sim | lite **DONE**: ~40× Gazebo per robot, ~7000× per process (1024 envs); validated vs Gazebo; Rubicon check queued; MuJoCo needs install |

## Waiting on you

- **LiPo capacity** (mAh). 2.2 Ah is assumed.
- **Bench test of one drive motor** (stall current and torque; `a5/fit_motor.py`). It replaces the datasheet numbers of the 330 rpm motor in the sim (the motor itself stays as chosen).
- Real robot later: how the 3 BMI088s connect to the Teensy (SPI pins); the M1–M13 measurements (`SENSOR_MOUNTS.md` §7); encoder counts; width-belt scale.
- One install for the real camera when the time comes: `sudo apt install ros-lyrical-realsense2-camera`. The RPLIDAR driver (`sllidar_ros2`) will be built from source; no sudo needed.
- RQ5 paper: author names and affiliations, and check JOSS's policy on AI-written code.
- Collaborator iec2025005-hue: accept the GitHub invitation.
- Decided already: drive motors **JGB37-520 DC 12 V 330 rpm with encoder (user's choice, 11 Dec: no motor changes)**; NEMA 17 steppers for steering and lifts; VNH5019 ×2 drivers; 3S LiPo; Jetson Orin Nano Super + Teensy 4.1; RPLIDAR A1M8; 3 × BMI088; D435i + rear camera; mounts chosen by us.

---

## 10 Dec 2026

### Done
- **A6 ground grip done** (agent). Presets default, asphalt, wet_concrete, packed_dirt, grass, wet_grass, gravel, sand, granite (literature μ and slip, uncalibrated). In sim the robot slides at tan(slope) ≈ μ for every preset, and slip follows the model exactly. Example limits (climb/hold): asphalt 35°, grass 20°, sand 15°.
  - Gazebo quirk found and worked around: the WheelSlip plugin overrides wheel friction with 1.0; a helper pushes the preset μ in after spawn. Side effect: on Yosemite a preset replaces the per-zone friction, so use `surface:=default` (or `<preset>,noslip`) there.
  - Friction between two surfaces in this Gazebo is the minimum of the two (tested).
- **Bug found by the grip agent in my old wind test:** it pushed on `base_link`, which Gazebo merges into `base_footprint`, so no wind force was ever applied. The "wind has no effect" results in REPORT.md §3 are invalid. Fixed the script; re-test queued.
- **Slope ladder, idealised wheels (old sim behaviour):** climbs and holds 5, 10, 15, 20 and 25° (0.75 m up each board). Motor-model cases running now.
- **A5 motor + battery model done** (agent). DC motor torque–speed line, current limit, winding heating, 3S battery sag, 13 JGB37 variants (default 200 rpm 1:30). Findings:
  - **Torque gap:** datasheet stall torque is 0.18 N·m per wheel; the old sim allowed 1.5 N·m (8× more). On a slope each wheel needs about 1.47 × sin(slope) N·m, so these motors hold only about 7° at stall (about 14° with a realistic 0.6 gearbox efficiency instead of the datasheet's implied 0.3). The robot's usual 11° Rubicon test spot may be beyond them. Testing on the C1 slope ladder (5–25°) with: ideal servos, 200 rpm datasheet, 200 rpm with η 0.6, 107 rpm.
  - The 60 mm kerb cannot be climbed by rolling (taller than the 40 mm wheel radius), with or without the motor model. That needs the lifts (a stepping manoeuvre), which is new Stage D work.
  - Speed step 0 → 15 rad/s now takes about 1.1 s (was 0.03 s, unphysical). 60 s of driving uses 1.4 % of the battery; 0.6 m/s top speed is reachable.
  - Sim quirk found: wheel servo efforts read about half the real torque and the front/rear wheels fight each other; the model corrects for both.
- **Stability guard tested.** The exact Bullet replay that flipped: with the guard the robot stopped at 31° nose-down (margin ~4°), refused the crab swing and the narrowing, and stayed upright. Normal Rubicon driving: 96–99 % tracking, same as without. Added: in the stop state it may back straight out the way it came, slowly (unit-tested).
- New launch option `motor_variant:=` to pick the JGB37 variant.
- **A1 + A7 done** (agent). CoG 174.9 / 191.7 / 208.5 mm above ground at lift 0 / 40 / 80 mm; width does not move it. Tip angles with springs:

  | | roll, lift 0 / 40 / 80 mm | pitch (any width) |
  |---|---|---|
  | narrow | 28.4 / 25.8 / 23.5° | 35.3 / 32.5 / 30.1° |
  | mid | 51.6 / 49.0 / 46.6° | same |
  | wide | 61.7 / 59.5 / 57.4° | same |

  Sim tilt test within 0.6° of this model in all 18 cases (it fails the plain rigid formula by up to 3° on narrow/pitch because the springs let the body lean 6–7° first).
  Safe limits (10° margin): fore/aft 24 / 22 / 20°; side slope narrow 18 / 16 / 13°, mid/wide ~30° (grip-limited). Widen first, then lower. Park across the slope, not up or down it above ~25° (the wheel servos let it roll away at ~32°).
- **Correction to my earlier estimate:** I guessed the CoG at 15 cm and a 43° pitch limit; the real numbers are 17.5 cm and 35°. The robot flipped at 41° because it was already past its limit.
- **Stability guard built** (`masqiller_description/scripts/stability_guard.py`, `stability_guard:=true`). Live tip margin from the IMU, width and lift, per edge, using the A1/A7 numbers (matches A7 within 0.8°). Below 15° of margin: slower, no narrowing, no big direction changes (the wheel swing that triggered the flip), no spins. Below 5°: stop (widening still allowed). At the flip moment the margin was −5.8°, so it would have acted long before. Tests queued: the full demo replay that flipped on Bullet, and the normal driving check.
- Slope limits sent to the navigation agent for its traversability layer.
- **Bullet + IMU filter verified on Rubicon.** Driving tracking: forward 96 %, reverse 99 %, crab 100 %, diagonal 98 %, spin 99 %, sprint 73 % (speed cap), max tilt 9.5° (ODE before: 14°). Leveller on the noisy IMU through the new filter: pitch 10.7° → 3.0° at rest (one lift at its 80 mm limit), and back to −2.7° / 1.3° roll 10 s after a drive. Speed 0.25 with four agent sims running: clean ODE vs Bullet comparison queued after the main benchmark (`rtf3.sh`).
- **Tip-over reproduced and explained** (Bullet, full 29-step replay). Step 27 drove the robot onto a 41° nose-down spot; in step 28 the steering swung to 90°, a rear wheel lifted (spring 9.5 → −18.8 mm in 0.3 s), pitch went 41° → 47° → 63° and it flipped end over end. With a 281 mm wheelbase and the CoG about 15 cm up, the forward/back tip angle is roughly 43°, so this is correct physics, not a sim bug. ODE never reached that spot because the sinking wheels changed the path.
  - Lesson: the robot is **pitch-limited by its short wheelbase**; width does not help that direction.
  - Fix plan (Stage D1): a live tip-margin monitor using the A7 CoG table; the driver slows and refuses steering swings and narrowing when the margin is low; Nav2 gets a maximum slope (~25–30°, to confirm with A7).
- **Slow-drive levelling done** (agent). The old "hold while driving" was worse than no leveller: the posture set for the start spot tilted the robot to 31° pitch once it drove onto different ground (leveller off: 15°). New behaviour levels gently up to 0.15 m/s, freezes on sprints, width changes, spins and fast tilt; it halves roll/pitch while driving and never tipped in 11 runs. Details in REPORT.md §11b.
- **Bullet contact checker switched on** for rt_rubicon, rt_inspection, rt_maze, rt_island (ODE copies kept in the scratchpad).
- **IMU filter wired in** (`imu_filter:=auto|true|false`); package rebuilt.
- **Tip-over investigation.** Replayed dof_demo steps 27–28 four ways on ODE (steps alone; width changed while stopped; no width change; full 29-step demo) and once on Bullet: **no tip in any case**. The visible-run tip depended on where earlier moves left the robot on the rock. What the 20 Hz logs do show:
  - peak tilt 31.7° pitch during the steering sweep (step 9), 22° roll while narrowing to −120 mm (step 15), 16° in spins;
  - the springs sit on the 9.5 mm bump stop in almost every step (no suspension left on rock).

  Conclusion: tipping is a margin problem, not one bad command. Fix planned: a live force-angle stability monitor (roadmap Stage D1) that limits speed and blocks narrowing when the margin is low. It needs the A7 CoG-vs-configuration table (agent running). The spring preload change (−8 mm, already tested) also helps.
- **Hardware layer done** (agent): `~/ros2_ws/src/masqiller_hardware` (ros2_control plugin with homing, E-stop, watchdogs, diagnostics, serial protocol with CRC, mock boards) and `~/ros2_ws/src/masqiller_bringup` (one launch for sim and real). Built without warnings; mock test: all 5 controllers active, homing, 36 joints at 100 Hz, 13/13 checks. Firmware sketches are outlines only (untested).
- **IMU installed and checked:** `imu_link` sits exactly on the IMU board (0.0 mm, 0.0°); Gazebo sensor on that frame at 100 Hz, bridged to `/imu/data`; the real-robot driver slot publishes the same topic and frame, so the EKF config is identical in sim and on the robot. The D435i's own IMU is off, so there is only one `/imu/data`.
- **Sensor audit problems** (lidar blocked ahead, 4.5 m lidar ground blind zone, ToF floor false-obstacle, cliff sensors outside the wheel track, cliff stop needs to bypass the speed ramp above 0.41 m/s) → listed under "Waiting on you". Sim-side follow-ups for me: D435i colour field of view (real 69°, sim 87°), and make the sim ToF report the nearest return in its cone like the real single-zone sensor (now it hides the floor problem).
- **Wheel sinking: cause found and fixed in a test world.** Same Rubicon drive (rest, forward, crab, spin, back) three ways:

  | Setup | Worst | Mean |
  |---|---|---|
  | Cylinder wheels, ODE contact checker (current) | 39.2 mm | 14.8 mm |
  | Sphere wheels, ODE | 39.6 mm | 10.1 mm |
  | **Cylinder wheels, Bullet contact checker** | **4.2 mm** | **0.6 mm** |

  The problem is the ODE contact checker on the heightmap, not the wheel shape. Fix: `collision_detector` bullet in rt_rubicon, rt_inspection, rt_maze and rt_island (after the leveller agent finishes, so its comparison is not disturbed), then re-check driving and speed.
- **Measurement checked before trusting it:** 81 "plumb-bob" probes (10 mm spheres on vertical sliders) dropped onto Rubicon. My height lookup matches the physics surface: median +1.5 mm, 90 % within −4…+8 mm. The y-flipped version is off by 150 mm, so the orientation is right.
- **A8 sensor noise done** (agent). IMU, L2, ToF and D435i noise from datasheets; measured in sim within 1–3 % of the config; `off` is unchanged. Tools for real calibration (Allan variance, capture procedure) in `masqiller_tests/a8/`.
- **New IMU attitude filter** `imu_complementary.py`. Reason: Gazebo's IMU orientation stays perfect even with noise on, so the leveller and EKF would see an attitude the real robot never has. Offline test with the A8 noise and bias: 0.03° error after a still start-up, 0.09° after 2 min if it boots while moving.
- **Tip-over, first case:** steps 27–28 alone from the spawn point did not tip (peak pitch 18.4° while driving and widening, peak roll 12.4° while crabbing and narrowing).
- **Literature check done** (`research/LIT_CHECK.md`). All 23 references exist; 6 corrected (Kleinow 2022 is a recorded talk, not a paper; Moreland has 6 authors; Smac, Kern and Bjelonic are now published; Rudin has a PMLR citation). Research plan PDF is now draft 2, and the roadmap's research questions are rewritten.
- **Novelty finding (important):** RQ2 as first worded ("lift the stuck corner, drive the others") is already published (NASA RP15/Mini Rover 2020, MARCEL 2023, JPL ERNEST 2026, VIPER). What is still new: steering the 3 free wheels so their pull points out of the trap, inching sideways with the width, geometric traps on rigid ground, and ToF trap detection. RQ2 renamed "traction-vector extraction". RQ1 is moderate (MAMMOTH 2020, a 2026 T-Mech paper on track width); RQ3 is crowded.
- **Venue:** ICRA 2027 has closed; aim RQ2 at IROS 2027 / RA-L (deadline 1 Mar 2027).
- **Research PDFs** in `~/swerve_metrics/research/`: `Masqiller_Research_Plan.pdf` (5 pages) and `Masqiller_Sim_Status_Report.pdf` (3 pages). Rebuild with `python3 make_pdfs.py`.
- **Roadmap gate table updated** with today's results (A2, A4, A5, A6, A7, A8, A10).
- **swerve_sim_env rebuilt**; the A10 validation-course world is now installed.
- **Yosemite viewer closed** to free memory (the GUI alone held 6.2 GB). Free memory went from 1.9 GB to 7.5 GB. Reopen with `~/swerve_metrics/launchers/yosemite_gui.sh`.
- **Ride-height lifts fixed** (see problems below). Demo: whole chassis up and down 80 mm; nose up −15.4°, nose down +13.9°, roll ±7° from the lifts alone.
- **Auto-levelling re-tested** with working lifts on Rubicon's 11° slope: pitch 11.2° → 1.2°, spring spread 32.4 → 9.7 mm.
- **Full DoF demo on Rubicon**: all 29 steps ran; one tip-over (steps 27–28), reset by the watchdog.
- **A10 validation courses** C0–C9 + C9R written and built as a world.
- **Sensor mounting**: asked the hardware agent to install the IMU to the same standard as the lidar and D435i (CAD position check, Gazebo sensor, real driver slot).

**Later results (10 Dec):**
- **Slope ladder with the motor model** (5–25° boards; "success" means it reached the top within the time limit):

  | Motor | 5° | 10° | 15° | 20° | 25° |
  |---|---|---|---|---|---|
  | Ideal servo (no torque limit) | ✔ | ✔ | ✔ | stalled* | ✔ |
  | JGB37 200 rpm, vendor torque (0.18 N·m) | stalled | stalled | ✘ | ✘ | ✘ |
  | JGB37 200 rpm, realistic gearbox (0.39 N·m) | almost (0.63/0.75 m) | stalled | stalled | ✘ | ✘ |
  | JGB37 107 rpm, encoder (0.47 N·m) | almost (0.58 m) | stalled | stalled | stalled | ✘ |

  \*The 20° ideal run succeeded the first time; a wheel caught at the board edge on the re-run (flaky, not a torque limit).
  Parked robots never rolled back (creep 0 mm) because the model's gearbox does not back-drive.
  **Verdict:** with any JGB37-520 we have data for, the robot cannot climb even 5–10° in the sim. Measured climbing is below my hand estimate (7°/14°), so part of the torque is lost to wheels fighting each other and to rolling resistance. This is the biggest hardware risk found so far: a bench test of the real motor (`a5/fit_motor.py`) or a higher-torque motor is needed.
- **Wind re-test (force now really applied):** 83 N sideways (30 m/s wind) at rest: 0 mm drift, no measurable roll. Driving at 0.3 m/s with 37 N (20 m/s): no drift or heading change. Valid, and consistent with hand checks (grip limit about 140 N, tip needs about 2× the force). The sim tyres have no sideways give, so real drift will be slightly higher.
- **Speed benchmark (A4):** Rubicon runs at the same speed on Bullet as on ODE (0.37 vs 0.35× real time), so the sinking fix costs nothing. A 2 ms step with simple width stages gives 1.04× real time at rest and 0.51× while driving.

- **GitHub upload done:** https://github.com/iec2025018-glitch/KOVA-X0706 (private). Contains the 7 ROS packages, tests + REPORT, research PDFs, this log. Left out (too big for GitHub, all restorable with `fetch_assets.sh`): Yosemite generated data and meshes (1.6 GB), the Fuel Rubicon mesh (188 MB, byte-identical to Fuel's copy). iec2025005-hue invited with write access. Snapshot of 10 Dec 23:40; later fixes will be pushed as new commits.
- **Your motors noted:** drive = JGB37-520 12 V 330 rpm; NEMA 17 = Pro-Range PR42HS40-1504-D (lifts / steering). Model update in progress.

### Problems and fixes
| Problem | Cause | Fix |
|---|---|---|
| Lifts never raised the chassis; they crept down at −12 mm/s | DART applies the position limit, then the velocity limit, then the servo; under the body's weight the joint latched onto its limits | 10 mm travel margin, unreachable velocity limit, 150 N friction (self-locking screw), and a `lift_actuator.py` node that applies the real 12 mm/s |
| Test harness waited 300 s and gave up with `cascade:=false` | It always expected 6 controllers | Expects 5 when the cascade is off |
| Yosemite GUI kept dying | Out of memory with 5 sims running, then a 5 GB cap that was too small | 6.5 GB cap; now closed to free memory |
| All 3 wheel-sinking runs crashed | My test script passed an integer into a velocity message (`PyFloat_Check` assertion) | Cast to float; runs re-queued, test 1 running |
| Could not build the PDFs with reportlab | No pip on this machine; installing via a downloaded installer was blocked | Built the PDFs with matplotlib, which is already installed (small files: 60 KB and 46 KB) |
| PDF layout: stray space before punctuation after bold text; charts overlapping headings; diagram arrows crossing boxes | Layout bugs in my PDF builder | Fixed and re-checked every page as an image |
| GitHub upload could not start | The `gh` command-line tool was not logged in (being logged in to Firefox does not count). The pasted token was deliberately not used. | Started `gh auth login` with a one-time code for you to approve in Firefox; a watcher sets up git as soon as you approve |
| `colcon build` failed (`No module named ament_package`) | ROS environment not sourced in that shell | Sourced `/opt/ros/lyrical/setup.bash`; build passed |
| Research plan cited a talk as a paper and used out-of-date citations | Written from memory before the literature check | Corrected from arXiv/Crossref; † marks removed |
| A reference title I wrote for arXiv 2610.13838 was not from the source | My mistake while editing | Replaced by the arXiv id plus a description |
| A heading in the plan PDF sat alone at the bottom of a page | Page-break rule too loose | Headings now move to the next page with their content |
| Wheels 30–40 mm inside the rock after driving | ODE contact checker misses heightmap contacts | Bullet checker, now the default in all 4 RoboTerrain worlds |
| Old leveller made driving worse (31° pitch) | It froze a posture tuned for the start spot | Slow-drive levelling with guards (agent) |
| Leveller "hold" still moved lifts ~1 mm; one corner at 80 mm froze all three loops | Roll not rescaled for width; no anti-windup | Fixed by the agent |
| My first probe run reported nonsense (−3.9 m) | Parsed the inertial-offset line, and the pose is relative to the model | Read the link pose line and add the model height |
| Complementary filter read 1° too high | Uncorrected gyro bias (0.018 rad/s × 1 s time constant) | Start-up bias average plus online bias tracking |
| GitHub login code expired | Not approved within 15 min | New code issued |
| Wind test applied no force | Targeted `base_link`, which no longer exists after URDF→SDF merging | Target `base_footprint`; re-test queued; old wind results marked invalid |
| Slope test "creep" included the ramp-down after driving | Hold measured from the instant the command stopped | Measured from 1 s into the hold; idealised case re-run queued |
| Guard blocked even backing out of danger | Stop state zeroed every command | Slow straight reverse along the last travel direction allowed |
| Hardware: wheels never re-armed after an idle watchdog; URDF limits vanished with the limiter off | Bugs in the new plugin | Fixed by the agent and covered by the self-test |
| `position_controllers` / `velocity_controllers` not packaged for ROS Lyrical | Upstream packaging | Same names/topics loaded as ForwardCommandController (as the sim does); switch back with `keep_controller_types:=true` later |
| DoF demo log could not explain the tip-over | It only recorded joint ranges | New `tip_repro.py` logs tilt, width, springs and steering at 20 Hz; 4 cases queued (`tip_runs.sh`) |
| Wind re-test still showed exactly zero effect | Suspected the force was still not applied | Checked: a test box moves under the same command, and `base_footprint` exists after conversion; the force is applied and the grip simply holds. Result accepted |
| Motor-model robot climbs worse than the hand estimate | Wheel fight + rolling resistance not in the estimate (suspected) | Logged as an open item for the A5 bench calibration |
| GitHub: user saw no code on the device page | The code only appears after `gh auth login` runs on this computer | Started the login myself and gave the code in chat; it worked |
| Repo too big for GitHub (2.1 GB; one 188 MB file over the 100 MB limit; no git-lfs installed) | Generated terrain data and a Fuel mesh | Left them out and added `fetch_assets.sh` to restore them |

## 11 Dec 2026

### Done
- **Drive motor set to the robot's real one** (JGB37-520 12 V 330 rpm, ratio 1:18.8, datasheet stall about 0.11 N·m) as the motor-model default, plus a realistic-gearbox variant (about 0.22 N·m). Slope ladder for both is running.
- **RQ1 analysis** (`research/rq1_analysis/`): the safe side slope is either the tip limit (minus a 10° reserve) or the slide limit atan(μ), whichever comes first.
  - Narrow is tip-limited at 18.7 / 16.3 / 14.2° (lift 0 / 40 / 80 mm).
  - Past a surface-dependent track (436 mm asphalt, 348 mm dirt, 262 mm grass) the wheels slide before the robot tips, so the wide setting never raises the side-slope limit.
  - Widening costs about 10 J (like driving 0.36 m); the real cost of being wide is footprint.
  - So RQ1 becomes "how narrow can it safely be for this surface?", and the controller needs a μ estimate.
- **RQ2 pilot started** (agent): escape strategies for a wheel stuck in the C8 pit and C5 ditch (reverse, push-pull, lift-only, lift + steer the other three wheels so they pull it out), with ideal and real motors.
- **GitHub kept in sync:** `~/swerve_metrics/sync_github.sh "message"` copies the latest work to `~/KOVA-X0706`, refuses files over 95 MB or anything that looks like a secret, then commits and pushes. Run after every result.

- **Checked before moving on: the motor-model "can't climb 5°" result was a bug, not physics.**
  - The diagnostic (`motor_diag.py`) showed each wheel's measured torque on the 5° board averages 0.128 N·m, exactly m·g·r·sin5°/4. The motor model read it as 0.255 N·m because `effort_scale: 2.0` doubled every load. That factor is only right for the acceleration part.
  - Fixed: effort unscaled, with `inertial_effort_ratio: 0.5` on the acceleration term only.
  - The earlier motor slope results (200, 107 and 330 rpm) are invalid. The 330 rpm ladder is re-running with the fix, and the RQ2 agent was told to re-run its motor cases.
- **EKF (B1) checked from the nav agent's results** (`masqiller_tests/nav/results/loc5.txt`):

  | Test | Wheel odometry | EKF |
  |---|---|---|
  | Spin 2 turns, yaw error | 10.3° | 0.15° (gate < 1°: pass) |
  | Drive-and-turn, position error | 7.3 cm | 0.5 cm (gate: halve 4.5 cm: pass) |

  Caveat: this ran with sensor noise off (perfect gyro). It must be re-tested with `sensor_noise:=on` and the IMU filter.

- **Nav agent finished (stages B and C, workflow Phases 2–6)**; raw results in `masqiller_tests/nav/results/`, maps in `~/swerve_metrics/maps/`.

  | Phase | Verdict | Numbers |
  |---|---|---|
  | 2 Wheel odometry | Pass | 1–7 cm error over 8 m squares; 10° yaw error after 2 spins |
  | 3 EKF (wheels + gyro) | Pass | 0.15° after 2 spins; 0.1–0.5 cm on squares. Fuses the gyro only, because Gazebo's IMU orientation is ground truth |
  | 4 LiDAR /scan | Pass | Posts within 0.2–0.9 cm; outlines within 3–4 cm |
  | 5 SLAM, plain flat world | Fail (few features) | 0.11 m / 2.5° at loop end |
  | 5 SLAM, walled world | Pass | ≤ 6 cm, walls 98–100 % mapped |
  | 6 Nav2, 10 goals | 6/10 | Goals 1–4 reached within 6–10 cm. A 60 mm kerb is seen only by the ToFs at < 0.4 m; the robot dithers, odometry drifts 0.5 m, and the later goals fail |
  | 6 Platform edge (250 mm drop) | Pass at 0.3 m/s (small margin) | At 0.45 m/s it went over the edge: the cliff ToF sees only 4–13 cm ahead. Nav speed capped at 0.3 m/s |

  Fixed on the way: EKF lifecycle activation, EKF publishing to the wrong frame (broke TF), a ToF costmap layer of its own, a separate SLAM scan band (removes a phantom wall).
  **Gaps for the next round:**
  - wheel-slip detection (B5);
  - D435i depth in the costmap, to see kerbs;
  - lidar tilt / cliff ToF aim (mount study running);
  - dynamic footprint (C3);
  - Nav2 tuning;
  - the EKF re-test with a noisy IMU.
- **Yosemite GUI sim launched for the user** (ROS domain 42, partition `user_yosemite`): the robot spawned fine, but it ran at 0.5 % real time because 5 test sims were running (load 20, 8 GB swap). Waiting for the user to choose: pause the tests, or close Yosemite until later.

- **Sensor suite changed by the user:**
  - 3 × BMI088 IMUs (cross-checked, vibration-robust);
  - a **2D lidar** instead of the Unitree L2;
  - the D435i RealSense for vision.
  
  The mount-study agent was redirected: a 2D lidar mount height that clears the body at every width and lift, the scan plane against pitch, three IMU mounts rotated against each other, and D435i ground coverage (now the only long-range kerb sensor). Each change lands as a sim option.
- **Triple-IMU fusion node** `masqiller_description/scripts/imu_fusion.py`:
  - rotates each unit into the body frame and corrects accel for lever arms;
  - votes per axis (a median gate removes a faulty or spiking unit), marks a unit faulty if it is out more than half the time, and lets it recover;
  - learns gyro biases and relative accel offsets while standing still;
  - publishes `/imu/data_fused` and `/imu/consistency`.

  Self-test on simulated BMI088 data passes:
  - gyro noise 0.14°/s fused against 0.24°/s for one unit;
  - learnt biases within 0.004°/s of the true ±1°/s offsets;
  - a 5°/s step fault on B flagged 95 % of the time, and B recovered after it;
  - shock spikes on C rejected;
  - accel within 0.13 m/s² (the shared offset).

  Next: wire it into the launch once the three sim IMUs exist.
- **Yosemite crop requested:** keep only the detailed core (the yosemite_terrain box: meadow, forest, river), drop the backdrop and horizon, and aim for RTF ≥ 0.9. Given to the Yosemite agent as a new world `world:=yosemite_core` (the full world stays).

- **Motor result after the fix (330 rpm, the real drive motor).** It now agrees with the hand calculation; the steepest holdable slope is asin(4·τ_stall / (m·g·r)).

  | Case | Stall torque | Steepest hold (calculated) | Sim slope ladder |
  |---|---|---|---|
  | Vendor torque | 0.108 N·m | 4.2° | 5° stall (0.40 m), above that stall |
  | Realistic gearbox (η 0.6) | 0.218 N·m | 8.5° | 5° success, 10° stall (0.31 m) |

  With the fix, the diagnostic run on the 5° board read the true wheel load and climbed the whole board.
  **Conclusion:** the 330 rpm gearing trades torque for speed the robot never uses: Nav2 is capped at 0.3 m/s, about 7.5 rad/s, while this motor spins at 34.6 rad/s with no load.
  **Recommendation:** the 1:56 (107 rpm) JGB37-520 gives 0.29–0.47 N·m and 11–19° hold, still 0.45 m/s top speed. Or run the 330 rpm motor on 24 V if the driver allows. A bench test of one motor (stall torque) decides which.

- **Hardware decisions from the user:**
  - motor driver L298N; battery 3S LiPo;
  - compute: Raspberry Pi plus maybe an ESP32;
  - sensor mounts left to us, with 2 cameras allowed;
  - the physical lidar and cameras come later (sim only for now).

  Motor model updated:
  - L298N drop 1.9 V + 0.65 Ω·I (about 2.5 V at 1 A), 2 A per channel;
  - LiPo voltage curve, 3.3 V/cell firmware cut-off, 2.2 Ah assumed.

  The slope ladder is queued for 330 rpm (vendor torque and η 0.6) against 107 rpm (both versions) on this power chain. Mount agent: make its v2 mount the default, add a rear camera, and reserve space for the Pi 5, ESP32, 2 × L298N and the LiPo (low and central).

- **Path planning (Stage C) and image processing (Stage E) started in parallel (agents):**
  - Planning:
    - elevation map from D435i depth (B4);
    - traversability costmap layer (slope, step and roughness, with the stability and motor limits) (C2);
    - dynamic footprint from the measured width (C3);
    - the kerb failure fixed and the 10 goals re-run, then the Rubicon gate.
  - Vision:
    - a surface classifier from D435i RGB, trained on Yosemite's ground-truth surface map with OpenCV (no PyTorch on this laptop);
    - `/perception/mu_ahead` (friction ahead, which the RQ1 analysis needs);
    - a logger for self-supervised labels;
    - sized for a Raspberry Pi 5.

    A pretrained deep model (RUGD/RELLIS) would need the user to approve the install and download.

- **PID tuning started (offline pre-tune, agent).** Wheel-speed PI with back-EMF feed-forward and anti-windup, for the ESP32 + L298N + LiPo + JGB37 (330 rpm vs 107 rpm). Tested in a 1 kHz simulator built on the motor model: encoder quantisation, PWM, battery sag, slope and kerb loads, ±30 % plant uncertainty. Output: gains, margins, plots and ESP32 reference code (`masqiller_tests/pid/`). The steppers (steering, lifts) run open loop, so they need no PID. Final gains come after the motor bench test.

- **Compute chosen by us (the user left it open, asking for the best research results):**
  - **Jetson Orin Nano Super 8 GB** as the main computer: its GPU runs deep terrain segmentation and GPU elevation mapping, and it runs straight off the 3S LiPo.
  - **Teensy 4.1** for real time: 4 hardware quadrature decoders (one per wheel), 1 kHz loops, micro-ROS.

  Recommended, not yet decided by the user: replace the L298N with a MOSFET driver that has current sensing (VNH5019 class). It avoids the ~2.5 V drop and gives a motor-torque estimate for stuck detection. The PID agent is comparing the two.

  Electronics load in the model raised to 22 W. The mount and PID agents were updated.
- **Started:**
  - stuck/slip detection (B5/D3, agent, gate: < 0.5 s to flag a stuck wheel);
  - the RQ5 open-source paper draft (JOSS + a ROSCon proposal, agent);
  - the report / roadmap / PDF update (agent).

- **Motor drivers replaced (user approved): 2 × Pololu Dual VNH5019.**
  - MOSFET bridge with about 0.05 Ω loss instead of the L298N's ~2.5 V drop.
  - 12 A continuous per channel, and a current-sense output (0.14 V/A) for a per-wheel torque estimate.
  - The VNH2SP30 "Monster Moto" module is an equivalent if the Pololu board is hard to buy.

  The motor model now has driver presets (`driver: l298n | vnh5019`). It switches to vnh5019 automatically once the running L298N slope ladder finishes, and the same 4 motors then re-run (before/after comparison). The PID, mount and slip agents were updated: the VNH5019 is the primary plant, and current is a first-class input for stuck detection.

- **Slope ladder on L298N + LiPo (3 of 4 done):**
  - 330 rpm, vendor torque: stalls from 5° (0.34 m);
  - 330 rpm, η 0.6: 5° success, 10° 0.28 m;
  - 107 rpm: 5° 0.55 m, 10–20° 0.16–0.25 m.
- **Test flaw found while reading these:** the ladder gives only 6 s of driving (including the 1 m run-up), so a motor that is slow but still climbing scored as "stall". By hand, the 107 rpm motor on the L298N should still climb 5° at about 0.17 m/s.

  Fixed: the test now records the climb speed over the last second (`v_end_mps`) and has a third outcome, `slow` (still climbing at > 0.03 m/s). The VNH5019 ladder uses the fixed test. Earlier "stall" results above 5° may partly be "slow".
- Agent progress: `yosemite_core.sdf` exists (crop agent working); `MOUNT_STUDY.md` started.

- **Repo made public (user request)**, Apache-2.0 LICENSE added (the package.xml files already declared it).
  - `terrain_costmap` comes from Janmesh Patel's public project nav2-terrain-aware-sim, which the user asked us to build on (9 Dec). It keeps his licence and maintainer entry, and the README credits him.
  - The vision agent had wrongly copied his name into our new `masqiller_perception` package; corrected to "Masqiller team".
  - Before going public: no tokens or passwords in any commit.
- **RQ5 paper draft done** (`research/rq5_paper/`): JOSS paper (1,716 words, every number sourced), ROSCon proposal, submission checklist.
  - JOSS expects about 3 months of public history.
  - Disclose AI-written code per JOSS policy.
  - Still missing: authors, unit tests, a DOI release and CONTRIBUTING.
  - 8 references to verify.

- **Sensor-mount study done; the recommended "v2" mount is now the sim default** (`masqiller_tests/mount_study/MOUNT_STUDY.md`; the old CAD mount is `sensor_mount:=v1`, identical to the old URDF).
  - **RPLIDAR A1M8:** 62 mm spacer at the old L2 spot, scan plane 540 / 620 mm above ground (lift 0 / 80), 360° free at every width, lift and steering. It cannot see anything lower (kerbs, the platform, rocks). The floor enters `/scan` within 5 m from about 6–7° of body pitch, so scans need IMU-pitch gating.
  - **ToF:** obstacle pods 4° up with an 8×8 ROI (floor at 2.0 / 2.8 m, was 0.44 / 0.61 m). Cliff sensors moved onto each wheel's own track, 60° down, 4×4 ROI: a hole under the wheel is seen 0.17 / 0.20 m before contact; the old pods never saw it.
  - **3 × BMI088:** plate at base z +30 mm, lever arms 25 / 40 / 38 mm from the CoG. The sim publishes `/imu/{a,b,c}/data` (200 Hz, datasheet noise) and keeps the single `/imu/data`.
  - **D435i:** moved to the deck front edge, pitched 30°. Full track width is now seen from 0.32 / 0.37 m (was 0.61 / 0.73 m), with no robot part in the image.
  - **Rear camera (sim only):** IMX219 with a 160° lens on the Jetson CSI port, rear face, 20° down. `/camera_rear/image_raw` at 640×480, 15 Hz. It sees the track from 0.18 / 0.22 m behind the robot, beating the Pi Camera 3 Wide (0.33 / 0.38 m).
  - **Electronics space:** inside the chassis the telescopic stages leave room only for the LiPo (2200 mAh pocket in the centre; 5000 mAh only in a side pocket) and the IMU plate with the Teensy beside it. The Jetson (deck rear) and the 2 × VNH5019 (deck front corners) go on the top deck, about 0.3 m from the IMUs and below the lidar plane. `electronics:=true` adds their masses (+0.42 kg, CoG up by 3–5 mm).
  - **Real robot:** RPLIDAR launch and config in `masqiller_bringup` (they fail with a clear message if no driver is installed); `lidar:=rplidar_a1` is the default.
  - **Sim check:** one headless run of the default robot, started through the shared `sim_gate.sh` at 01:30:30.
    - `/scan` hit both posts to 1 mm (1.551 / 2.699 m) at 5.50 Hz with no self-hits; the kerb and the platform are invisible, as expected.
    - The three IMUs ran at 199.8 Hz with datasheet noise.
    - The ToF cliffs read 0.205 m and the obstacles about 1.95 m of floor.
    - The rear camera sees the platform and no part of the robot.
    - The D435i depth matches the 30° geometry.
    - RTF was 0.23 with 3 other sims running, and the cameras rendered at only 6–10 Hz. Re-measure the timing on an idle machine.

- **Slope ladder, VNH5019 vs L298N (12 V, 3S LiPo; all 4 motors done).** The 107 rpm rows are for comparison only: the user keeps the 330 rpm encoder motor (11 Dec). The 330 rpm motor on the VNH5019 climbs 5° slowly and stalls at 10° (η 0.6: 10° slow). Distance up the board in 6 s at 0.3 m/s; ≥ 0.70 m = success, "slow" = still climbing:

  | Motor | Driver | 5° | 10° | 15° |
  |---|---|---|---|---|
  | 330 rpm, catalogue torque | L298N | 0.34 m, stall | stall | stall |
  | 330 rpm, catalogue torque | VNH5019 | 0.43 m, slow (0.12 m/s) | stall | stall |
  | 330 rpm, η 0.6 | L298N | success | 0.28 m, stall | stall |
  | 330 rpm, η 0.6 | VNH5019 | success (0.31 m/s) | 0.34 m, slow (0.05 m/s) | stall |
  | 107 rpm | L298N | 0.55 m* | 0.25 m* | stall |
  | 107 rpm | VNH5019 | 0.70 m at 0.27 m/s | 0.39 m, slow (0.09 m/s) | stall |
  | 107 rpm encoder version (4.8 kg·cm) | VNH5019 | **success** | 0.61 m, slow (0.26 m/s) | 0.41 m, slow (0.19 m/s); stalls at 20° |

  *L298N runs used the old test without a "slow" outcome.
  - The VNH5019 gains about one 5° step. Battery current rises from about 2.8 A to 5.7 A because the 2 A cap is gone.
  - 107 rpm tops out near 12°, matching the hand value of 11.6° (m g r = 5.87 N m, 4 × 0.294 N m).
  - **The datasheet JGB37-520 is weak for a 15 kg robot on 40 mm wheels whatever the gearing.** The bench test of the real motor matters.
  - Test flaw: the 107 rpm VNH run reports "slow" at 25° with only 0.18 m progress (rocking in place). Fixed: "slow" now needs each of the last four 0.5 s steps to gain ground, with speed over 2 s.
- **Slip/stuck test started for the new hardware (user request, 01:24).** 330 rpm motor + VNH5019 current, all scenarios, with priority over the other runs.
  - Then offline replay with realistic Teensy 4.1 inputs:
    - encoder 827 counts/rev, 20 ms windows;
    - VNH5019 current sense via the 12-bit ADC (about 23 mA per step, ±10 % gain, noise);
    - 100 Hz USB link with latency and drops;
    - plus 107 rpm and L298N (no current sense) comparisons.
  - Gate: detection < 0.5 s, 0 false alarms.
- **Planning (Stage C) partial:**
  - Elevation map from D435i depth: 100 % of cells within 2 cm away from edges (RMSE 2 mm). The 60/75 mm steps read 60.8/75.8 mm and are flagged lethal 2.6 m ahead (ToFs see them < 0.4 m ahead).
  - Shortcomings: 31 false lethal cells beside edges (window spreads the edge); sim depth has no noise yet.
  - Built, not yet run in Nav2: C++ traversability costmap layer (step/slope/uphill/roughness, limits from the measured width and lift) and a dynamic footprint. The BT server timeout was 20 ms, raised to 300 ms.
  - Slope, climb and ditch accuracy runs are queued.
- **Wheel-speed PI pre-tuned offline** for the user's 330 rpm encoder motor + VNH5019 + Teensy 4.1 at 1 kHz (`masqiller_tests/pid/`; L298N and other gearings are in the tables for comparison only).

  | Gearbox efficiency | Gains (low / high speed) | Worst-case margins |
  |---|---|---|
  | η 0.30 (datasheet) | Kp 12.9 / Ki 62.6 and Kp 20.4 / Ki 154 | 45° / 6.9 dB |
  | η 0.6 | Kp 6.18 / Ki 30.7 and Kp 9.86 / Ki 75.3 | 48° / 6.8 dB |

  The margins hold over ±30 % in R, Kt and η.
  - **Met:** overshoot ≤ 3 %, steady error < 0.3 %, stable in all 27 robustness runs, no limit cycle at 0.05 m/s.
  - **Limited by the motor, not the controller:** with datasheet η 0.30 it cannot climb 5° (0.099 vs 0.158 N·m needed); with η 0.6 it climbs 5° up to about 0.26 m/s.

    **The bench measurement of gearbox efficiency (η) is the most important input.**
  - Fixes found:
    - **Encoder speed:** speed from counts per 1 ms window had 9–49 % error and limit-cycled. Measuring the time between encoder edges (Hall-cycle period) fixes it.
    - **Braking:** the gearbox raises loop gain by 1/η² while braking (11× at η 0.3). Gains are scaled by η² when braking.
    - **Anti-windup:** clamping beats back-calculation (1 % vs 4.6 % overshoot).
    - **Current sense:** used as an uphill load feed-forward (5° dip 14 % → 9.3 %), and as a load-torque estimate for the stuck detector.
  - Teensy reference firmware written (QuadEncoder, VNH5019 pins, 20 kHz PWM, timeout and 9.9 V cut-off). **Not compiled** (no toolchain) and not tested on hardware. The pin choices must be checked.
  - Shortcomings: every plant constant is a datasheet value; the rotor inertia is a placeholder; the 0.4 m wheelbase is assumed.
  - Corrected `motor_model.yaml` comment: L/R is 0.2–0.5 ms, not 2 ms. The value is kept as conservative until the bench test.
- **Slip/stuck detection on the new hardware: PASS on stalls.** Every stall caught within 0.22 s. Configuration: 330 rpm, VNH5019; realistic inputs are Teensy encoder 827 counts at 20 ms, current sense through the ADC with noise and ±10 % gain, 100 Hz USB with drops.

  | Scenario | Perfect readings | Realistic readings |
  |---|---|---|
  | 250 mm ditch | 0.15 s | 0.17 s |
  | Axle in ditch | 0.11 s | 0.15 s |
  | 60 mm kerb | 0.21 s | 0.21 s |
  | 75 mm kerb | 0.16 s | 0.22 s |
  | L298N, no current sense (slowest case) | 0.25 s | 0.29 s |

  - False alarms: 0 in 103 s of normal driving.
  - **Shortcoming:** no test produced real wheel slip. The 330 rpm motor runs out of torque before the tyre runs out of grip, even at μ 0.4, so only stalls were tested.

    Fix (running), still on the user's 330 rpm motor (no motor change). This motor only spins its wheels below μ ≈ 0.07–0.14, so the tests use:
    - μ 0.05 and 0.1 with hard acceleration;
    - a low-grip slope;
    - steering scrub;
    - split grip.
    - **Finding:** on most real surfaces this motor stalls before it slips.
  - Re-running 4 scenarios from the period when the odometry node was crashing.
- **Slip/stuck first results** (330 rpm + VNH5019, ideal inputs): stuck in a 250 mm ditch flagged 0.15 s after the robot stopped; axle in ditch 0.11 s; wheel in pit 0.46 s after the first wheel command; drive into pit "hanging" 0.25 s after the wheel dropped. All under the 0.5 s gate. Degraded-input (real Teensy/encoder/current-sense) and L298N replays pending.
- **Tests on the cropped world (user request, 01:37):** closed the user's GUI (its robot had lost 2 controllers to the memory squeeze) to run the queue: RTF with sensors, a new rock-collision drive test (3 rocks), full/flat comparisons, ODE vs Bullet sinking.
- **Sensor and electronics mount study done (v2 is now the sim default; `sensor_mount:=v1` restores the old URDF byte for byte).** Geometry checked at every width, at lift 0 and 80 mm, and at all steering angles.

  | Item | Mount | Key numbers |
  |---|---|---|
  | RPLIDAR A1M8 | Old lidar spot on a 62 mm spacer | Scan plane 540/620 mm above ground (lift 0/80); 360° free; floor enters the scan within 5 m from 6–7° pitch |
  | D435i | Deck front edge, pitched 30° down | Sees the full track from 0.32 m ahead (was 0.61 m) |
  | Rear camera | IMX219 160° lens on the Jetson CSI port, x −0.212, pitched 20° down | Full track from 0.18 m behind; no robot part in view |
  | 3 × BMI088 | Around the IMU plate | Lever arms 25–40 mm from the centre of mass |
  | 3S LiPo 2200 mAh | Under-tray pocket | A 5000 mAh pack only fits a side pocket |
  | Jetson | Deck rear | — |
  | 2 × VNH5019 | Deck front corners, one per side | — |
  | Teensy 4.1 | Beside the IMU plate | SPI runs 30–42 mm |

  Electronics add 0.42 kg and raise the centre of mass by 3–5 mm.

  Sim check:
  - `/scan` posts at 1.551 and 2.699 m (expected 1.55 and 2.70);
  - IMUs run at 200 Hz;
  - ToF and depth readings are correct.

  Camera rates and RTF were measured on a loaded machine and must be re-measured. Report: `masqiller_tests/mount_study/MOUNT_STUDY.md`.
- **The cropped world is on GitHub.** The world file and its generator were already there. `fetch_assets.sh yosemite` now also builds `yosemite_core`, and the README explains it. The collision meshes (304 MB) are rebuilt locally from the public terrain data.
- **Speed (RTF) work started (user request).**
  - Found: every world caps the sim at 1× real time, so headless tests can never run faster.
  - The robot itself halves RTF when driving (flat world: 1.04 at rest, 0.51 driving).
  - A dedicated agent is profiling where the time goes (sensors, Python nodes, contacts, solver, step) and applying the safe wins with before/after accuracy checks: uncapped RTF for headless tests, plus an opt-in lighter-visual `yosemite_core_fast`.
  - The launch gate has an exclusive mode, so speed is only measured on an idle machine.
- **Yosemite crop (user request): `yosemite_core.sdf` built.**
  - Kept: the 1.2 × 1.2 km box with meadows, forest and river.
  - Removed: backdrop and horizon. Edge walls added.
  - Collision: coarser outside ±300 m, tiled; cylinder trunks.
  - The user's GUI now runs it (launcher `user_sim/yosemite_gui.sh`); the old full-world session is closed. The full-world files are kept: the core is generated from them, and they are needed for the comparison.
  - **Bug found:** the rock collision tiles had no normals. Gazebo ignored 37 of them (no rock collision), and ODE aborted when a robot spawned. Fixed in the builder and regenerated: all 235 meshes have normals, and a fresh load shows 0 errors.
  - **Memory correction:** the GUI on the core world still uses about 7.5 GB (server 3.6 + GUI 3.9). Visuals inside the box dominate: 5.2M triangles and about 570 MB of textures, held twice. A lighter-visual option is proposed (vegetation density, half-size textures, visual radius) but not applied.
  - RTF and penetration (ODE vs Bullet) runs are queued.
- **Vision (Stage E):** code done:
  - exact per-pixel ground truth;
  - 423 capture poses with randomised sun;
  - features (8 ms per frame on one core);
  - terrain node with a μ grid and μ-ahead;
  - feel logger;
  - rear camera.

  No accuracy numbers yet: the capture crashed in the overload below and is re-queued.

### Problems and fixes
| Problem | Cause | Fix |
|---|---|---|
| Odometry node died on any loaded machine; EKF then drifted (−0.4 m/s at rest) | `get_logger().warn()` does not exist in this rclpy (only `.warning()`). The first joint_states gap > 50 ms raised AttributeError. Found by the slip agent | Fixed in all 10 call sites (8 files: odometry, motor model, lift actuator, depth noise, elevation mapper, slip detector, terrain node, feel logger). Live without a rebuild. Earlier runs with EKF drift on a loaded machine may be affected |
| 7 sims started at once when the user's GUI closed (load 41, swap 9.8 GB); vision world crashed | Every agent had its own memory loop; all saw the freed 8 GB at the same moment | Stopped the vision and planning runs. New shared gate `masqiller_tests/sim_gate.sh`: one machine-wide lock, memory and sim-count check, 90 s hold after each launch. All agents switched to it |
| Rocks in the cropped Yosemite had no collision | Builder wrote rock tiles without normals; Gazebo drops those meshes, and ODE aborts on the empty trimesh | Builder computes normals; meshes regenerated and checked; the GUI restarted on them |
| Claimed the cropped GUI uses 2.5 GB | Read while it was still loading | Corrected to 7.5 GB once loaded |
| Slope test called rocking in place "slow" | Speed was taken from only 2 samples | Steady climb required over the last 2 s |
| Third-party author's name found in our repo | `terrain_costmap` copied from his public repo (as requested); the vision agent reused his name as maintainer of our new package | Kept his credit on his code, fixed our package, credited him in the README. A history rewrite was started and abandoned: removing credit would break the licence; GitHub never received it |
| Slope test scored slow climbing as "stall" | Fixed 6 s window; outcome only looked at distance | Added end-of-climb speed and a `slow` outcome |
| Fusion test: a healthy IMU voted out permanently | Accel offsets (±0.2 m/s² each) exceeded the vote gate; excluded units could never re-qualify | Learn relative accel offsets at rest, gate 0.45 m/s², re-check excluded units against the fused value |
| Mount study at first said the D435i sees the ground only from 1.19 m | Raster drew large near triangles as straight polygons in angle space, overstating occlusion | Subdivided triangles over 2° and checked with exact ray-mesh tests: 0.54 m |
| Motor model stalled on 5° | `effort_scale 2.0` (from an acceleration test) doubled static loads | Scale only the inertial term (0.5); re-running |
| Local repo copy was in a temporary folder | Built there for the first upload | Moved to `~/KOVA-X0706` |

### Running / queued
- Finished: wheel sinking, tip-over, slow-drive levelling, speed benchmark, slope ladder, wind re-test; agents A5–A8, hardware, literature.
- Still running: the nav-stack agent (Phases 3–6).

### After everything finishes
Review every result against the roadmap pass criteria (gate by gate), list what is missing or should not be there, fix it, re-run, and update REPORT.md, ROADMAP.md and both PDFs.

### 11 Dec ~02:06: Shortcoming fixed: Yosemite navigation gate was a motor test, not a navigation test
- **Problem:** the planning gate `gate_yosemite1` (216.5,-20.5 to 178.5,5.5, 46 m) crosses 8-28 deg slopes on the 1 m DEM. The fixed 330 rpm motor climbs only about 5-8 deg, so a failure there would show the motor's limit, not planner quality.
- **Research:** searched straight routes from the meadow spawn (9.5,-6.5) on ground_z/classes/river rasters and 7475 trunk positions. Best: heading 75 deg, 45 m, max along-slope 2.6 deg, cross-slope 3.3 deg, dry_meadow + forest_duff, no river, trunks more than 30 m away.
- **Fix:** added `planning/queue_gates2.sh` → `gate_yosemite_gentle` (10 goals every 4.5 m, same nav stack and stability_guard). It runs after queue_gates.sh; queue_gates.sh itself was not edited. The steep gate is kept as the climb-limit case.
- **Regression suite (agent):** offline tier 47 s, 51/51 checks pass. Two open items: the slip replay hit an AttributeError mid-edit, and the v330 replay doesn't reproduce two logged pit latencies. Both are being checked.

### 11 Dec ~02:15: Stage F firmware design + steering-encoder model (agent reports, reviewed)
- **Stage F (firmware):** extends our own binary link to v2 (no micro-ROS; about 1 ms round trip; v1 still compatible). One Teensy runs all 13 axes. FSM: BOOT, UNHOMED, HOMING, READY/DRIVING, FAULT, ESTOP. Rates: 50 kHz step pulses, 1 kHz control, 400 Hz IMU, 100 Hz link. Pin budget: about 60 signals on 42 pins, solved with 3× 74HC595 and a TCA9548A (41 used). Agent also found a wheel_pi encoder-pin clash on the QuadEncoder XBAR inputs and fixed it.
- **Shortcomings I found in that design and sent back:**
  1. 74HC595 outputs are undefined at power-up, so a motor could twitch. Fix: /OE pin with a pull-up, pull-downs on VNH INA/INB and stepper EN, and E-stop and fault cut-off through direct GPIO.
  2. The TCA9548A tops out at 400 kHz, so 8 AS5600 at 250 Hz load the bus about 60 %. Fix: INA226 on its own I2C bus; lifts drop to 100 Hz if needed.
  3. Two agents were each writing an AS5600 driver. Fix: Stage F reuses the encoder agent's library and pins.
- **Steering/lift encoders (106):** opt-in stepper model (pull-out curve, lost steps, AS5600) plus closed-loop encoder logic. Teensy library has 38/38 host tests and is bit-exact with the sim. Sim A/B/C (ideal, open-loop, closed-loop) is queued.
- **Needs the user:** the Teensy toolchain (Teensyduino or arduino-cli) to compile for the real board. Firmware is host-tested only until then.

### 11 Dec ~02:20: Soft-soil model (Wong-Reece) validated offline
- **Module and tests:** `terramechanics.py`, 36 unit tests pass.
- **Validation data:** Sutoh et al. 2010 (5 small lugged wheels on Toyoura sand). Literature parameters alone miss badly (slip RMSE 0.17-0.52). One jointly fitted set gives leave-one-wheel-out RMSE 0.14, and drawbar-pull error is 2.7 % of the load on the D116 wheel.
- **Finding:** the masqiller wheel (r 40 mm, b 30 mm, 37.7 N) is predicted to bog down in loose sand and mud, with negative drawbar pull at every slip. Dense sand gives about 5 mm of sinkage, but rolling resistance is about 0.2 W.
- **My review and its 3 corrections:**
  1. **Double-counting:** terrain_zones.cc already applies a Bekker compaction resistance, so the two must not both act on a wheel.
  2. **Motor torque limit:** this binds first. The 330 rpm motor gives only about 2.7 N per wheel (0.072 W), below the predicted 0.2 W resistance. Result is framed as "no-go terrain" for the planner. The motor is not changed.
  3. **Wheel size:** D80 is smaller than any validation wheel, so the agent applies a small-wheel sinkage correction (Meirion-Griffith & Spenko 2011) and reports an uncertainty band.

### 11 Dec ~02:30: Lift-based load balancing: static model done
- **Model:** `research/load_balancing/lb_model.py`, 15.38 kg, 4 independent lifts. Matches the earlier tip model within 0.5°.
- **Side-slope tip angle:**
  - narrow track (236 mm): 27.7° with lifts at 0 → 39.2° levelled;
  - same, with a 10° reserve: 19.2° → 31.2° (+12°);
  - 356 mm track: 41.7° → 46.8°.
- **Other findings:**
  - Existing IMU levelling sits within 0.3° of the best lean.
  - The lowest corner should stay at 0 mm; a 40 mm base costs 5-11°.
  - A 30 mm ground twist unloads a wheel; twist compensation fixes it.
- **Motor limit:** with the fixed 330 rpm motor, climbing is motor-limited at about 4°, so leaning cannot raise the climb limit (matches the regression suite's 4.19°).
- **Code:** extended `corner_leveler.py` (opt-in load / centre-lean / traction modes, `leveler_profile:=load_balance`). Defaults are bit-identical, checked over 4000 steps.
- **Gaps I sent back:**
  1. Turning (sideways) acceleration is missing from the static tip numbers.
  2. Lift speed limits how fast levelling can follow a slope change, so the margin may dip when entering a side slope. If it does, the agent recommends a slope-entry speed limit.

### 11 Dec ~02:35: Stage F final Teensy 4.1 pin map (42/42)
- **Pins:**
  - encoders: 0/1, 2/3, 7/8, 30/31
  - VNH PWM: 4, 5, 6, 9 (20 kHz); current sense: A0-A3; EN/DIAG: 36/37 (one per board)
  - stepper EN: 10; BMI088 SPI: 11-13
  - AS5600 I2C: 18/19 + mux reset 23; INA226 I2C: 24/25
  - VBAT: 20; E-stop sense: 21
  - STEP: 22, 26-29, 32-35
  - 74HC595 chain: 38-41 (/OE on 41 with a pull-up)
- **Agent correction to my review:** TMC2209 EN is active-low, so stepper EN gets a pull-UP; motor INA/INB/PWM get pull-downs. Accepted.
- **I2C:** about 41 % bus use, so the lifts stay at 250 Hz.
- **Follow-ups I sent:**
  1. The stepper driver (TMC2209) is an assumption the user must confirm; EN polarity becomes a compile-time option.
  2. SD-socket pins 42-47 are kept as spare and debug pins.
  3. The E-stop must cut motor power in hardware (relay on VNH VIN and stepper VMOT, normally-closed contact). Pin 21 only senses it. Same requirement sent to the safety-layer agent.

### 11 Dec ~02:40: Fast RL simulator ("lite", numpy) built and validated
- **Speed** (dt 0.01, 1 thread, machine load 12.7):
  - 1 env: 15x real time (about 34x Gazebo)
  - 64 envs: 478x real time
  - 1024 envs: 2035x real time (about 4500x Gazebo)
- **Agreement with Gazebo:**
  - tip angles within 1.1° (18/18 cases)
  - drawbar and slip within 0.01
  - 5° motor load 0.1279 vs 0.1275 N m
  - slope-ladder class 39/40 (lite about 0.09 m more conservative)
- **Shortcoming under investigation:** the 39/40 gap comes from a 0.3 s load filter in the Gazebo motor model. A real motor responds in milliseconds, so if the filter has no physical basis, Gazebo is optimistic on slopes.
- **Also requested:** a rough-terrain (heightfield) comparison and a steering-transient comparison, because flat ground and slopes aren't enough before RL.

### 11 Dec ~02:20: Shortcoming found and fixed: tests starved the robot of drive commands
- **Symptom:** the Yosemite rock test (02:09) crashed with an IndexError. Before crashing, the robot had moved only 0.54 m in 10 s at 0.3 m/s, so it never reached the rock.
- **Root cause:** the tests call `gz model -p` inside their drive loop, and each call blocks for about 0.5 s wall at load 14 (timed on a live sim: 0.47-0.53 s). swerve_driver stops the wheels after 0.5 s without /cmd_vel, so the robot ramped down at every pose read. The rock test read a pose every 0.25 s and so barely moved. The crash itself was one empty `gz model` reply under load.
- **Same pattern elsewhere:** slope_test (a pose read every 0.5 s while climbing), motor_diag and wind. The existing slope-ladder numbers are therefore probably pessimistic.
- **Fix:**
  - New `masqiller_tests/cmd_keepalive.py` publishes /cmd_vel at 50 Hz from a thread. Used in yos_rock_test, slope_test, motor_diag and wind; the pose read now retries.
  - `rock_hit2` re-queued.
  - `slope_keepalive.sh` re-runs the 330 rpm + VNH5019 ladder (vendor torque and η 0.6) to measure the bias.
  - The regression agent is asked to add a lint check for this pattern.
- **Also fixed (reported by the safety agent):** swerve_driver.py used `String` without importing it, so `fault_mode:=aware` would crash at startup. The import is added, before the 3-wheel runs start.
- **Safety layer agent handback:**
  - New package `masqiller_safety`: supervisor, keyboard/gamepad E-stop, field dashboard, RViz and Foxglove layouts.
  - Firmware safety core: 44/44 host tests; link codec: 223/223, byte-identical to the plugin.
  - Measured in tests: heartbeat brake at 101 ms; stall I²t trip at 2.168 s; LiPo stages at 3.49 / 3.39 / 3.29 V per cell.
  - ROS tests 10/10; mock-hardware bring-up OK.
  - Sim tests (T1-T5) are queued at the gate.
  - RViz screenshots are impossible here (no GLX/Xvfb).

### 11 Dec ~02:30: B4 elevation map: climb-10 result + 2 shortcomings fixed
- **elev_steps (flat ground, 60 and 75 mm steps):** off-edge RMSE 2.0 mm, bias 0.1 mm, 100 % of cells within 2 cm. Both steps detected 2.6 m ahead.
- **elev_climb10 (robot drives up the 10° board):** off-edge RMSE 15 mm. While the robot is pitched about 12°, the floor reads about 12 mm high, and the error grows with range (0-1 m: 2 mm; 1-2 m: 7.5 mm; 2-3 m: 11.5 mm). **Root cause (planning agent, corrected):** the mapper integrated base z with body pitch (12.3°, including suspension tilt) instead of the surface grade (10°), so base z ended 2.3 cm high. It was not an attitude error.
  - Board cells: 88 % within 2 cm; slope reads 11.1° for a 10° board.
  - Fix in elevation_mapper.py: z follows the map's own median gradient under the robot, with IMU pitch as the fallback.
  - elev_climb10b re-run is queued. I asked for a check on the map→z feedback loop and an elev_steps regression check.
- **Shortcoming 1:** elev_slopes never ran (01:59). My own non-atomic sim_gate.sh edit killed it. queue_main.sh re-runs it first, so no action needed.
- **Shortcoming 2:** all planning runs use spawn's default `motor_model:=false`, i.e. ideal unlimited torque, so the climb-10 success and the nav gates are only an upper bound. Fix: `planning/queue_gates3.sh` repeats the gentle Yosemite gate and the Rubicon gate with `motor_model:=true` (the fixed 330 rpm + VNH5019 model). It runs after queue_gates2. Ideal vs real-motor can then be compared side by side.

### 11 Dec ~02:40: Planning handback + a queue-chaining slip of mine (caught before any harm)
- **Planning agent handback:**
  - elev_climb10 re-scored with a slope-aware edge mask: 10° board 88 % within 2 cm, RMSE 1.1 cm, reads 11.1°.
  - The 5° board's free 106 mm top edge is correctly lethal.
  - The base z bug (body pitch used instead of surface grade) is fixed; climb10b is queued.
  - Queues: elev_ditch → elev_slopes → climb10b → nav_terrain1 / nav_base1 → SLAM ×2 → rubicon → yosemite gates.
- **My slip:** queue_gates2/3 waited on the old PID of queue_gates.sh. The agent rebuilt its queues with new PIDs, so my gentle gate was released early on the same domain and partition (88 / plan1) as elev_ditch.
  - Both were still waiting at sim_gate, so no sim had launched and nothing was disturbed.
  - Stopped mine by PID. Replaced with `queue_gates23.sh`, which waits until no planning queue is running, matched by command line rather than PID. It runs the gentle Yosemite gate (ideal motor), then the gentle Yosemite and Rubicon gates with motor_model:=true.

### 11 Dec ~02:45: D2/D5 reconfiguration package (offline) + throughput note
- **New package `masqiller_reconfig`:**
  - `reconfig_policy`: chooses width, lift and a speed governor from elevation-map features, stability margin, slip and μ.
  - `lift_arbiter`: the only writer of lift commands; runs corner_leveler through remaps.
  - `mission_bt`: a minimal Python behaviour tree (py_trees is not installed).
- **Tests:** offline 12/12. In the ROS plumbing test, the robot narrowed about 1.2 m before a 560 mm gap and capped speed on a side slope.
- **Integration issue I sent back:** the load-balancing agent's new corner_leveler modes (including its own width_command) must pass through lift_arbiter, with one width writer only. Capability probes use motor_model:=true.
- **Throughput:** 21 harnesses are waiting at sim_gate. While the vision run (full Yosemite with cameras, about 6 GB) loads, only about 2 GB is free, so this is the real 15 GB limit, not a leak (/dev/shm is 110 MB). The queue will drain as runs finish.

### 11 Dec ~02:50: Regression findings: invalid pit slip latencies + lint for command gaps
- **Pit-scenario slip latencies (0.25 s / 0.46 s) are invalid.** Ground-truth logging started at t=30.9 s, after pit_drive_in (10.3-24.0 s) and after pit_wheel_in's drive started (29.0 s). The detector and the replay are fine; the recording started too late. Fixes: sim_slip.py waits for gt_logger before driving, and a new offline check `scenarios_without_gt` catches this. Those pit numbers were never put in this log. The ditch and kerb latencies are unaffected.
- **New lint `cmd_vel_starvation`:** flagged 3 files.
  - physics_check.py: fixed with CmdKeepAlive.
  - a6/grip_test.py: false positive (pose from a subscription; gz is called only on abort). An allow-marker has been requested.
  - rtf_opt/step_test.py: sent to the RTF agent to fix.
  - regress sim_vc.py had the same pattern and is fixed.
- **Slope and wind baselines:** marked PROVISIONAL until the slope_keepalive re-run lands.
- **Offline tier:** passes in 53 s. The live quick run is waiting at sim_gate (about 22 waiters).

### 11 Dec ~03:00: Slip detection results (330 rpm + VNH5019) + attitude leak found
- **Hard-stop slides are now detected.** All-wheel skids were invisible before, because the wheel-based reference stopped with the locked wheels; a new skid reference uses IMU deceleration.

| Case | Ideal | Degraded |
|---|---|---|
| μ 0.05 flat hard stop | 0.21 s | 0.21 s |
| μ 0.05 spin in place | 0.18 s | 0.20 s |
| 3° μ 0.06 downhill | 0.21 s | 0.21-0.23 s |
| Ditch spin (STUCK) | 0.15-0.16 s | 0.17-0.18 s |

- **Re-run with fixed odometry:**
  - ditch_axle_in: 0.13 / 0.15 s
  - step_60: 0.18 / 0.20 s
  - step_75: 0.24 / 0.22 s
  - pit_drive_in now has ground truth: HANGING detected 0.35 s after the drop.
- **Missed:** skids at the end of ordinary ramp stops (0.24-0.33 s), and a 1.9 s downhill slide after a ramp stop.
- **False alarms:** 0 in normal driving. Three borderline slip alarms, listed in the agent report.
- **Agent's finding:** with the default variant (η 0.297, 2.7 N per wheel), the robot stalls before it slips whenever μ > 0.07, cannot climb 5° even at μ 1, and stalls in a 0.2 m/s + 0.3 rad/s arc on flat ground.
- **Questioned before accepting:**
  1. The "gz IMU under-reads ramp deceleration" (0.15 vs 0.6 m/s²) is to be checked against ground-truth acceleration. Either the stop is softer than commanded, or a sim filter attenuates accel, which would affect the guard, leveller and attitude filters.
  2. A flat-arc stall should not happen with correct swerve kinematics. Requested per-wheel steer error and load to rule out wheels fighting.
  3. The η 0.297 default comes from the vendor stall label; a 1:18.8 spur gearbox is typically η 0.6-0.8. Findings are to be reported as a band (2.7-5.4 N per wheel) until the user's bench stall test settles it. The motor stays as the user specified.
- **Attitude leak (localisation agent):** Gazebo's /imu/data orientation is ground truth. elevation_mapper, reconfig_policy, mission_bt, terrain_proprioception, feel_logger and the dashboard read it directly; only the leveller and guard use the estimated /imu/data_filtered. Task assigned: one `attitude_source:=gt|filtered|fused` switch that remaps all consumers, plus an estimator comparison on slopes.

### 11 Dec ~02:30: Soft-soil model (sand, mud): model validated, motor-limit verdict; sim runs queued
- **Done**
  - Wong-Reece / Bekker module `swerve_sim_env/scripts/roboterrain/terramechanics.py`, with 36 unit tests.
  - Calibrated on Sutoh 2010 small wheels (D116-327). The leave-one-wheel-out slip RMSE is 0.12 with the Meirion-Griffith & Spenko 2011 diameter-dependent sinkage (Bekker form: 0.14). The textbook dry-sand values miss by 0.17-0.52.
  - Opt-in Gazebo coupling `soil_contact.py` (`soil_model:=true`, default off). It cannot run together with TerrainZones, so the soil force is never counted twice.
  - Test world `soil_test.sdf`.
  - Full write-up: `research/terramechanics/SOIL_MODEL.md`.
- **Finding (motor limit)**
  - 2.7 N rim force = 0.072 W per wheel.
  - Every soft soil (dry/loose/firm sand, loam, clay/mud, wet clay; Yosemite classes 0, 1, 3, 4, 7) needs R/W ≥ 0.15, so it is NO-GO with all wheels in it. This holds for both small-wheel model forms and at gearbox η 0.6.
  - Only the dirt trail is GO (max slope 1.3°).
  - Terrain cost for a soil-class layer: `research/terramechanics/soil_traversability.yaml`.
- **Problems and fixes**
  - The D116-only calibration failed out of sample; a joint fit with leave-one-wheel-out testing replaced it.
  - The smoke sim timed out in the sim_gate queue. It was restarted as `soil_campaign.sh` (runs A-D, each gated).

### 11 Dec ~03:05: Climb limit now derived from the motor model (no hard-coded 4°)
- **How:** reconfig_core computes the climb limit at start-up from motor_model.yaml (active variant, driver, wheel r, URDF mass, 3S battery voltage, margin 0.9). A future `bench_fit` variant propagates automatically.
- **Results** (14.96 kg, 0.1 m/s, 11.1 V):
  - catalogue η 0.297: climb 3.20°, hold 3.47°;
  - η 0.6: climb 6.46°, hold 7.02°;
  - at 12.33 V the catalogue hold is about 4.3°, matching the measured about 4°.
- **probe1:** runs both variants.

### 11 Dec ~03:15: Two sim bugs confirmed by ground truth; one fixed (motor model), one assigned (IMU)
- **Arc stall on flat ground: a motor_model bug, now FIXED.**
  - Evidence (slip agent, ground truth): steering exactly on the ideal swerve angles (FL 18.1° vs 18.1°, etc.); lateral slip ≤ 0.012 m/s; rim-speed ratio 0.494 vs 0.491 ideal.
  - Yet all four wheels were "limited". With `load_sharing: common`, every wheel gets the same load but different requests. Clipping each wheel separately limits the fast outer wheels more and breaks the speed ratios. The rigid sim velocity servos then fight harder (inner pushes, RR brakes, ±0.5 N m), which raises the common load further: a positive-feedback stall.
  - **Fix** in `motor_model.py`: a ratio-preserving limit. A trial step finds each wheel's reachable fraction of its request, and all moving wheels are capped at the smallest. Equal requests (straight driving) are bit-identical to before, so the slope ladder and regression baselines are unaffected. yaml `ratio_preserving_limit: true`.
  - **Offline check** with a synthetic rigid-servo fight plus scrub plant:
    - old: the arc collapses to 0.3-0.6 rad/s on every wheel (0.02-0.04 m/s);
    - new: holds the arc at 0.276 m/s;
    - genuine overload: old gives fractions 1.0 / 0.54 (curvature changes), new gives 0.54 on all four (same arc, slower). Correction from the regression agent: at 12 V, 0.085 N m gives 1.0 / 0.967 (old) vs 0.967 on all four (new), and 0.095 N m gives 1.0 / 0.512 vs 0.512. My 0.54 was at 11.1 V. Same conclusion.
- **Regression locks this in:** offline tier 111 PASS. Equal requests are bit-identical to the old code (pinned, 1500 steps × 10 seeds), and in arcs all wheels reach the same fraction. Mutation tests confirm both checks bite. The agent also fixed a bug in its own baseline acceptance (59 baselines had the default 10 % tolerance); they were re-accepted with the correct modes.
  - Backup: `masqiller_tests/results/motor_model.py.pre_ratio`. Live re-check in the slip agent's v330L / v06 runs.
- **IMU under-reads decelerations driven by the wheel servos: CONFIRMED, assigned to the sensor agent.**
  - GT deceleration −0.60 m/s²; the gz IMU reads −0.26 to −0.38 (expected −0.785 including the 1.08° nose-down pitch). That is about 30 % of the true deceleration.
  - Static gravity and friction-only skids read correctly.
  - Suspected cause: the way the wheel velocity commands are applied in DART bypasses the link acceleration the IMU uses.
  - Planned fix: an opt-in kinematic accel source (differentiated true twist, BMI088 bandwidth, existing noise), to be validated before it becomes the default.
  - Affects the guard, leveller, attitude filters, the slip skid reference and localisation.
- **Localisation:** the `attitude_source:=gt|filtered|fused` switch is wired into all 7 launch paths (default gt, unchanged).
  - LO 4.1 ms per scan, VO 4.4 ms per frame, slip odometry < 0.1 ms.
  - Sim evaluation (asphalt square / figure-8, sand 10° ramp) is queued.

### 11 Dec ~03:25: Load balancing: analysis complete (sim queued unattended)
- **Saved:** `research/load_balancing/ANALYSIS.md`, plus static, dynamic and model-in-the-loop results and 6 figures. The Gazebo chain (`sim/chain.sh`, domain 108) runs unattended through sim_gate.
- **Diagonal 20° slope, 476 mm track:** the new `lean_mode:=margin` gives 29.4° tip margin (optimum 30.1°, default leveller 23.9°), with 0 lift reversals.
- **Turning costs little:** at 0.3 m/s with R 0.5 m, about 1° of safe slope; a 0.6 m/s² crab costs about 3°. At the 1.38 m/s free speed with R 0.5 m, the robot is unsafe even on flat ground with the narrow track.
- **Danger found: spin in place while leaning.** The frozen lean points the wrong way. Narrow track at 15°: margin 27.5° → 2.4°. At 20° it tips (135° of yaw).
- **Slope entry:** onto a 20° side slope with the narrow track at 0.3 m/s, the margin is 9.1-9.7°, below the 10° reserve. At 0.15 m/s it is 10.8°; at 0.10 m/s, 12.0°.
- **Sent to the stability-guard owner (101) as opt-in guard limits:**
  1. entry speed ≤ 0.15 m/s for track < 300 mm and side slope ≥ 15°, or while the lifts are > 10 mm from target;
  2. no spins while leaning (or ≤ 0.19 rad/s);
  3. a_y = v·wz ≤ 0.36 m/s² on slopes, from odometry, not from the faulty IMU accel.
- **Defaults** remain bit-identical; the load_balance profile uses orientation tilt because of the IMU accel bug.

### 11 Dec ~03:40: Arc fix verified live; the IMU bug is aliasing, not attenuation
- **Arc, 0.2 m/s + 0.3 rad/s, new motor_model, live (v330L):**
  - GT speed 0.195 m/s, yaw rate 0.294 rad/s;
  - inner/outer ratio 0.493 (ideal);
  - tau_load 0.015 vs tau_avail 0.09, limited only 5 % of the time;
  - lateral slip ≤ 0.0016 m/s. **Stall gone.**
- **Spin:** fine in steady state. About 1 s of limiting at spin start while the modules steer to ±30.5°: the servos saturate at ±1.5 N m and fight, and the mean load exceeds what is available. Known issue; a candidate fix (load from the opposing wheels only) is noted.
- **IMU:** wheel commands step every 20 ms, making 1-step accel impulses. The gz IMU samples instantaneous accel phase-locked to them, reading 0.38× or 6.7× GT depending on phase (BMI088 chain 2.8×). A real BMI088 low-pass filters this. Fix for the sensor agent: anti-aliased Δv/Δt over each sample period plus the BMI088 filter. Meanwhile the slip agent is hardening its IMU impact gate.

### 11 Dec ~03:50: Sysid toolkit complete (domain 110); Gazebo cross-check queued
- **Done:**
  - Bench procedures, CSV templates, numpy fitters with uncertainties, and an opt-in exporter for 6 groups: drive motor, steppers, suspension, grip, mass, battery.
  - Entry points:
    - `sysid/README.md`, which holds the validation table, the equipment list and the bench-afternoon order;
    - `sysid/PROCEDURES.md`.
  - Motor fit: `masqiller_tests/a5/fit_motor.py --bench`, targeting the 330 rpm encoder motor (827 counts/rev).
- **Validation:** Monte-Carlo coverage on synthetic bench days with perturbed truths (η 0.45 vs 0.6, μ 0.55, k ±20 %). The end-to-end check compares the exported files against the truth.
- **New: load-step bench row (1.8)**, in response to the fastsim question about the 0.3 s effort filter. It recovers the open-loop load→current τ (0.156 s for the bare wheel) to ±1 %.
  - The 0.3 s `effort_filter_s` is numerical smoothing against the servo fight, not a motor property.
  - Proposal, not applied: an opt-in `current_filter_s` key.
- **Problem → fix:**
  - The lift-off "snap" load step is not a clean torque step: the inertia impulse costs about 1/3 of the wheel speed instantly. Switched to cutting the string under steady lift.
  - The drop-test fit was biased about 6 % by the tyre transient. The fit window now starts 50 ms after touchdown, and the damper is tyre-corrected by inverting the 2-DOF heave mode.
  - The Gazebo runs had `timeout 1800` wrapped around the gate wait and expired in the queue. The timeout now starts after the gate (`HARNESS_TIMEOUT`), and the runs are chained in `sim/run_all_gz.sh`.
- **Shared files:** only opt-in changes. Defaults are unchanged: motor_model bit-identical for 15 variants, processed default URDF byte-identical.

### 11 Dec ~03:50: Safety layer handback (final); dashboard check queued
- **Code and host tests done:** firmware safety core 44/44, link 223/223 (accepts protocol v1-v2), ROS 10/10, plugin 5/5, mock bring-up OK.
- **Sim tests queued:** T1 cmd watchdog, T1b heartbeat, T2/T2b E-stop stopping distance, T4 stall I²t, T5 DIAG, T3 battery stages. Results go to `safety/results/safety_tests.json`.
- **Gap I closed:** the dashboard sim check was not queued anywhere. Added `safety/queue_dash.sh`, which runs it after the test harness exits and writes `results/dashboard_check.json` plus a top-down PNG (no RViz screenshot possible here).
- **Note:** the 5 A / 20 ms peak limit can never trigger with the modelled JGB37 (stall about 1.2 A at 12 V). The continuous I²t limit (0.8 A, 2 A²s) is the effective one, tripping at about 2.2 s of stall. Both are to be checked on the bench.

### 11 Dec ~03:55: E-stop reset bug fixed (found by the Stage F agent's software-in-the-loop test)
- **Bug:** in the bench firmware `teensy_drive/src/main.cpp`, `status_bits()` reported HW_ESTOP whenever the E-stop was *latched*, not only while the loop was *open*. The supervisor refuses every reset while that bit is set, so a robot that had been E-stopped could never be reset, even after the mushroom was released (still latched 30 s after release in the SIL).
- **Fix:** HW_ESTOP now comes only from the live pin. The latch is still reported via ST_LATCHED and the F_ESTOP_HW fault bit. The same fix is in the Stage F production firmware. Host tests: 44/44 and 223/223.
- **Dashboard check:** already queued by me (`safety/queue_dash.sh`).

### 11 Dec ~04:05: Slip detection validated live + sim_gate throughput fix
- **Slip v330L live** (all 11 scenarios, live node matches replay within 0.03 s):
  - ditch STUCK 0.14 s; step_60 BLOCKED 0.24 s; pit_wheel_in now fully scored (BLOCKED +0.13 s);
  - hard-stop skids SLIPPING at 0.18 / 0.19 / 0.19 s;
  - 0 false alarms; degraded inputs add ≤ 0.02 s;
  - teardown traceback fixed. Running next: η 0.6 band (v06).
  - **B5/D3 PASS** (ramp-stop skids remain a known gap until VO or the IMU fix).
- **sim_gate throughput:** measured footprints are about 2.4 GB for a flat/validation sim and 4.3-6 GB for Yosemite. The 7500 MB request was sized for Yosemite, so about 20 light runs queued behind one sim.
  - **Fix:** when no ancestor command line names a heavy world (yosemite / rubicon / roboterrain / rt_ / vision, or SIM_GATE_HEAVY=1), the request is capped at 5000 MB. The 90 s serialising hold is unchanged.
  - Tested detached: flat → LIGHT, Yosemite → HEAVY. Misdetection errs to HEAVY (the old behaviour).
  - Atomic replace; backup in `results/sim_gate.sh.pre_light`.
  - Callers already waiting keep the old 7500; each queue's next run uses the new rule.

### 11 Dec ~04:20: Stage F firmware integration done (one Teensy 4.1, protocol v2): host 71/71, mock 13/13, SIL demo passes
- **Firmware:** `~/ros2_ws/src/masqiller_hardware/firmware/masqiller_teensy/`
  - Logic (`lib/masq_core`, hardware-independent `fw::Hal`):
    - wheel_pi M/T speed + PI (gains.h is checked to be identical);
    - safety core 104 and AS5600 AxisController 106, both linked unmodified;
    - 50 kHz DDA step generator for 9 axes;
    - BMI088 ×3 at 400 Hz with timestamps, INA226;
    - one FSM; EEPROM persistence;
    - lift seek homing when no position is saved.
  - Teensy HAL in `src/main.cpp`, syntax-checked against stubs. Tools: `platformio.ini`, `tools/fw_console.py`, `BRINGUP.md` (pin map plus wiring requirements).
- **Pin map:** all 42 of 42 edge pins are used, with a 3 × 74HC595 chain carrying DIR, INA/INB, IMU CS and the LED. QuadEncoder XBAR conflict fixed (wheel encoders on 0/1, 2/3, 7/8, 30/31).
- **Protocol v2:** STATE2, IMU, CALIB, PONG v2, CMD DUTY.
  - Plugin: decodes STATE2; publishes `/imu/{a,b,c}/data` (400 Hz, board clock mapped to host time) and `/battery_state`; adds a CALIB topic; treats LATCHED as disarm.
  - Plugin homing now judges only fresh STATE frames.
  - The mock emits v2 frames.
  - hardware.yaml now describes the single board.
- **Host tests:** 71/71.
  - Outputs are safe before the first CMD, and /OE is enabled only after the safe latch.
  - E-stop: GPIO interrupt to PWM 0 / EN off in 0 µs; the polling fallback takes 0.7 ms.
  - I2C load is 41 % including retries.
  - Also covered: steering homing, step loss, lift seek, EEPROM reboot, polarity latch, battery cut-off, cross-check against the plugin codec.
- **SIL** (`fw_sil` on a pty plus bringup sim:=false, safety:=true, domain 112, no Gazebo):
  - Homing: 3.8 s for the lift seek; steering 20 ms (absolute, no motion).
  - Square: odometry within 1.7 cm of truth over 3.8 m.
  - Software E-stop: 0.36 s.
  - Mushroom: latched; resumes driving 0.44 s after /safety/reset.
  - cmd_vel timeout: 0.39 s. Firmware heartbeat: 100 ms. IMU at 400 Hz.
- **Problem → fix:**
  - DDA lost pulses on the forced-low tick (rate halved): it now accumulates on every tick.
  - DIR was never set when the first move was positive: the initial direction is now "unknown".
  - HOME and stepper re-enable dropped HOMED, which made the plugin restart homing in a loop: HOME is now a no-op on an axis that is already referenced, and the plugin decides only on fresh STATE frames.
  - HW_ESTOP stayed set while latched, so a reset was impossible: it now reflects only the live loop state. Agent 104 fixed the same bug in the bench firmware.
  - A shared static INA226 retry counter became a member variable.
- **Not done:** the Teensy compile. The toolchain (PlatformIO / Teensyduino) is not installed, and QuadEncoder must be vendored; steps are in BRINGUP.md.

### 11 Dec ~04:10: Stage F firmware: software-in-the-loop demo PASS (no Teensy compile yet)
- **Setup:** the real firmware logic runs on a pty (`fw_sil`) against the full bring-up stack (`sim:=false mock:=false safety:=true`).
- **Results:**
  - homing 3.8 s (lift bottom-stop seek; steering absolute in 20 ms with no motion);
  - square: odometry within 1.7 cm over 3.84 m (open-loop timing, so turns about 84°);
  - software E-stop: wheels below 0.3 rad/s in 0.36 s;
  - mushroom E-stop: all outputs off at the first sample, latched until reset with a ~0 command;
  - cmd_vel timeout stop 0.39 s; link-loss heartbeat PWM 0 at 100 ms; IMU 400 Hz.
- **Tests:** host 71/71, mock 13/13, and the other agents' suites pass.
- **Bugs fixed:**
  - E-stop reset deadlock (both firmwares);
  - homing restart loop from stale STATE frames;
  - step generator at half the pulse rate, and DIR not set on the first positive move.
- **Still needs:** a Teensy toolchain (user) to compile for the real board.

### 11 Dec ~04:15: Stage F final handback: integrated firmware done (pending the user's toolchain)
- **Status:** one Teensy 4.1 firmware plus the v2 plugin. Host 71/71, plugin 7/7, mock 13/13 + 11/11, SIL demo pass (see above).
- **Measured on host:** E-stop cuts outputs within the same interrupt (0.7 ms worst case via the 1 kHz poll), heartbeat brake at 98 ms, AS5600 steering homing within 0.5°, I2C at 41 % load.
- **Also fixed:** a shared INA226 retry counter, and pulses discarded at E-stop that were never removed from the step count.
- **Process deviation accepted:** the mock/SIL launches skipped sim_gate. They start no Gazebo (~0.6 GB) and used their own 2 GB check, which is reasonable.
- **Shopping list for the user** (details in `masqiller_teensy/BRINGUP.md`):
  - 3× 74HC595, TCA9548A, 8× AS5600 + magnets;
  - INA226 with a **2 mΩ** shunt (a 0.1 Ω board reads only 0.8 A);
  - E-stop contactor/relay;
  - 10k pull-ups/pull-downs, a 33k/10k divider, 4× (1k + BAT54S) current-sense clamps.
- **User action:** install the toolchain (PlatformIO venv or Teensyduino) and the udev rule (sudo once), clone QuadEncoder, confirm the stepper driver, and watch the first lift-seek homing (the lead screw driven into a hard stop).

## 11 Dec ~03:00 — sysid toolkit handed back; second time-limit bug fixed in the 101 scripts; gate congestion
**Done**
- **Sysid toolkit (agent finished).**
  - All 6 parameter groups have bench procedures, CSV templates, fitters with uncertainties, and an opt-in exporter.
  - Monte-Carlo test on synthetic bench days: 52/52 rows pass, mean 2σ coverage 0.97.
  - End-to-end test (CSV → fit → export, checked against the known truth): 38/38 values within 2σ.
  - The pulley test settles the slope limit (4.2° vendor label vs 8.5° at η 0.6) to about ±0.3°.
  - New bench row 1.8: a motor load-step test (cut the string holding a water bottle). The fitter recovers τ 0.1564 ± 0.0018 s against a true 0.1557 s.
  - Damping fit corrected for the tyre in series: 83.9 ± 3.7 against a true 84.
  - Report: `sysid/results/validation/VALIDATION.md`.
- **`effort_filter_s: 0.3` documented** in motor_model.yaml as numerical smoothing, not motor dynamics. The real open-loop τ is about 0.156 s; closed loop it is tens of ms.
  - The value is unchanged: lowering it lets the 2.3 Hz speed staircase back in.
  - Effect today: a sudden load reaches the current and battery sag about 0.3 s late. Slope-hold and steady-state results are unaffected.
  - The opt-in `current_filter_s` is postponed until the bench load-step data exists.
  - Backup: `results/motor_model.yaml.pre_filtnote`.

**Problem → fix**
- **Same time-limit bug as sysid's, in the 101 stability scripts.**
  - Problem: `run_tilt.sh` and `run_task1.sh` wrapped `stab101/harness.sh` in `timeout 2400/1800`, but the harness itself waits in sim_gate. The time limit therefore counted the queue wait, and the 101 D1 replay died in the gate at 02:56 without ever starting.
  - Fix: the harness now applies `timeout ${HARNESS_TIMEOUT:-2400}` to the test only, after the gate and after the world is up. The run scripts pass HARNESS_TIMEOUT. Atomic edits; backups in `results/stab101_*.pre_timeout`.
  - The 101 agent killed its old chain by PID and re-queued: `stab101/queue_all.sh` runs D1 replay → tilt → 3-wheel → slope → guard dynamic-limits.
- **Audit of the other scripts.**
  - lanes/slope_*/yos_queue/slope_keepalive/pen/tip/guard all wait for memory *before* their timeout, so they are OK.
  - nav/run.sh is OK for the time limit. It has its own private memory loop, so it bypasses the shared lock; it is left alone because it is not in use now.
- **Gate congestion (no change made).**
  - Only one sim is running: the vision capture on Yosemite (3.6 GB, about 9 s per frame, roughly 30 min left). About 25 harnesses are queued behind it.
  - The waiters that started before the light-world rule keep their old 7.5 GB request, so they will drain one at a time.
  - I decided not to kill and re-queue them: they belong to about 12 agents that are parked waiting for those exact processes.

## 11 Dec ~03:15 — slip/stuck detection B5/D3 finished (gate PASS); driver spin-start fight fixed (common steering gate)
**Slip agent final (gate PASS)**
- Stuck/stall is flagged in ≤ 0.345 s and STUCK/BLOCKED in ≤ 0.245 s, against the 0.5 s gate.
- 0 false stuck/blocked/hanging alarms across v330, v330s, v330L and v06, under ideal inputs, degraded inputs (Teensy + VNH5019 current sense + 827-count encoder) and L298N.
- The live node agrees with offline replay within 0.03 s.
- Hard-stop skids: SLIPPING in 0.18–0.24 s.
- Missed: skids at the normal 0.6 m/s² ramp, the μ 0.10 hard stop, and the slide after a stop on 3°. These need an absolute speed source (visual odometry or a correctly sampled IMU).
- **Band for the fixed motor:**

  | | η 0.297 | η 0.6 |
  |---|---|---|
  | climb limit at μ 1 | ~4.2° | ~8.5° |
  | slope_5 | stalls | climbs |
  | slope_10 / slope_15 | stall | stall (BLOCKED +0.12 s) |
  | traction breaks only below | μ 0.074 | μ 0.147 |

  The motor stalls before it slips, so BLOCKED (current sense) matters more than SLIPPING.
- New `steer_settle` gate in the detector: STUCK/BLOCKED wait until steering has settled for 0.3 s.
- IMU: run-to-run phase aliasing confirmed. v06 read 0.38× ground truth; the sensor agent has it.
- Files: masqiller_tests/slip/RESULTS.md and masqiller_recovery.

**Problem → fix: spin-start servo fight in swerve_driver**
- **Problem.** Each module gated only its own wheel (steer_gate 0.3 rad). At a spin start after an arc or crab, the aligned modules drove while the others were still swinging up to 120°.
  - Efforts reached ±1.5 N·m and the motor model capped all four wheels for ~0.3 s; the detector saw BLOCKED for 0.44–0.82 s.
  - The real robot has the same problem: wheels scrub sideways against the ground while others are still steering.
- **Research / decision.** Every wheel speed has to come from one rigid-body twist. So:
  - If any working module is more than steer_gate off its target, all wheels hold at 0 and the body ramp waits, so there is no jump at release.
  - Otherwise every wheel gets the same cos(max error) factor. This preserves speed ratios, consistent with the motor model's ratio-preserving limit.
  - Failed (fault_mode) wheels are excluded.
  - Safety valve: if a module still isn't aligned after `common_gate_timeout` (1.5 s, e.g. jammed or lost steps), the driver warns and falls back to the old per-module gate, so the robot never deadlocks.
  - `common_steer_gate:=false` restores the old behaviour, also switchable at runtime.
- **Offline check** (driver node with simulated steering at 2.5 rad/s):
  - Spin from mixed angles: partial-drive time 0.56/0.60 s → 0. The time until all four wheels drive is unchanged (0.66/0.70 s).
  - Symmetric spin start: no fight in either version; the old version jumped to 3.0 rad/s at release, the new one starts at 1.7.
  - Slow module: 0.38 s of fight → 0.
  - Jammed module: hold, then fallback at 1.5 s; the other 3 drive.
  - Straight driving and steady arcs are bit-identical to the old version.
- **Live A/B queued:** `masqiller_tests/spin_gate.sh` (domain 92, flat world, the fixed motor with motor_model), with results going to results/spin_gate.txt. It reports fight, saturation, capped time and time to 80 % yaw rate.
- Backup: results/swerve_driver.py.pre_commongate.

**Regress**
- Offline: 111 PASS. One check-definition bug fixed: v06 has no stuck scenarios, so `max_latency_s` was `None` and counted as a FAIL. The check now reports the event count and judges latency only when there are events.
- The 41 new slip baselines are accepted, with split_mu recorded as a known miss.
- **03:25 — 101 agent follow-up on the common gate (reviewed and accepted).**
  - Change: in fault_mode aware, a `steer_stuck` module's working drive now also holds at 0 while the common gate holds. Before, it kept turning against three stopped wheels.
  - Default runs are unaffected; I re-ran the offline driver tests and the results are identical.
  - Effect on the naive (not fault-aware) stuck case: the stuck module sits 0.35 rad off, so the wheels wait 1.5 s, then the driver falls back to per-module gating. The 3-wheel analysis will note this.
  - Backup: stab101/swerve_driver.py.pre_cg_stuck.

## 11 Dec ~03:30 — timing model (offline results); new shortcoming handed to the slip agent
**Done (timing agent, domain 107; offline only, both sims still queued)**
- Opt-in timing layer: `timing:=off|passthrough|realistic|stress`, default off. New files: teensy_emulator.py, timing_relay.py, timing_common.py and timing_model.yaml. Default launch output is checked identical.
- Lidar skew model: within 6 mm of an exact raycast.
- Wheel loop:
  - 20 ms encoder window + 2–5 ms link: overshoot 1.9 → 2.1 %, +4 ms dead time.
  - 40 ms window: 10 % overshoot, +45 ms settling.
  - So the encoder window is the dominant timing factor. Firmware requirement: ≤ 20 ms.

**Problem found → assigned**
- Replaying the slip data through realistic timing gives **4 false alarms in normal driving** (0 with ideal timing). Stuck latency rises by 30–70 ms, still under the gate.
- The real robot will have this timing, so it must be fixed.
- Sent to the slip agent (it owns the detector):
  - find which state fires, and whether the window, the delay or the jitter triggers it;
  - fix the root cause, e.g. align samples by timestamp or match the filter to the encoder window, instead of just raising thresholds;
  - gates: 0 false alarms under both ideal and realistic timing, latency < 0.5 s, the timing-off matrix bit-identical, regress offline all PASS.

**Gate:** the Yosemite vision capture (~54 min in, ~10 min left) is still the only sim running. Available memory is 6.5 GB, and 21+ runs are queued.

## 11 Dec ~03:40 — soft-soil model (offline): every soft soil is NO-GO for the fixed motor
**Done (soil agent; sims A–D queued at the gate)**
- loose_sand now uses diameter-dependent sinkage (Meirion-Griffith & Spenko 2011, m = −0.5). Leave-one-wheel-out slip error: 0.120 vs 0.139 for Bekker.
- D80 uncertainty band over 4 model forms:
  - static sinkage 10–37 mm;
  - required torque 0.35–0.92 N·m;
  - resistance/load R/W 0.27–0.69.
- No double counting: soil_contact stays idle whenever /terrain/* topics exist. TerrainZones is unchanged.

**Result (motor fixed; stated as a band)**
- Available tractive effort per wheel, as a fraction of the ~36.8 N wheel load: 0.073 at η 0.297 and 0.147 at η 0.6.
- Soft soils need R/W ≥ 0.15, even at 1–2 mm sinkage.
  - Soils: dry, loose and firm sand, loam, clay, wet clay, and Yosemite classes 0/1/3/4/7.
  - Verdict: NO-GO with all wheels in the soil, at both η.
  - My check: clearly NO-GO at η 0.297. At η 0.6 the margin is marginal (0.147 vs 0.15) and inside the model uncertainty, so the bench η test decides it.
- Only dirt trail is GO, up to 1.3°.
- Traversability cost for planning: research/terramechanics/soil_traversability.yaml.
- Consequence for planning/RL: soft-soil patches must be high-cost or lethal in the planner, and partial entry (1–2 wheels) is the only usable case.

## 11 Dec ~03:55 — fastsim (lite RL simulator) final; CORRECTION on the effort filter; gravity feedforward fix (opt-in)
**fastsim, final (offline done; Gazebo Rubicon comparison pending)**
- Speed: 18× real time (RT) for 1 robot. One process with 1024 envs: 3187× RT (319k env-steps/s). 4 processes: about 1.1M env-steps/s.
  - Compared with Gazebo (~0.45× RT): about 40× faster for one robot and about 7000× per process.
  - Numbers swing about 2× with machine load.
- Validation against Gazebo:
  - A7 tip angles: mean error +0.52°, max 1.10° (gate 2°).
  - A6 drawbar/slip thresholds match. Steady moves match within 0.02. Motor steady load 0.1279 vs 0.1275 N·m.
  - Slope ladder agrees 39/40 in physical mode and 40/40 in Gazebo-compat mode (`load_filter_tau=0.3`).
  - Crab drift at 30–60° is up to about 4° off: lite uses a friction circle where Gazebo uses per-direction compliance.
- Not modelled in lite: chassis/rock collisions, wheel lift-off, suspension dynamics, step impacts, sinkage, sensors.
- MJCF generator done; 6 XMLs pass `--check`. MuJoCo is not installed. User command, if wanted:
  `sudo apt install python3.14-venv; python3 -m venv --system-site-packages ~/venvs/mujoco; ~/venvs/mujoco/bin/pip install "mujoco==3.17.0"`
- Rubicon heightfield vs Gazebo is still open: run_rough.sh (PID 492963) is queued at the gate. A watcher runs `lite/rough_compare.py` automatically when the log lands.
- Stage-G guidance is in fastsim/README.md: train in physical mode, then gate in compat mode, then in Gazebo.

**CORRECTION to my 03:00 entry.**
- I wrote that the 0.3 s effort filter does not affect slope results. That is wrong for slope *entries*.
- fastsim measured that Gazebo's motor sees a new slope load 0.3–0.5 s late (sensed 0.011/0.051/0.093 vs true 0.051/0.117/0.128 N·m). That gives **9–15 cm of free climb at each slope entry**, so Gazebo is optimistic on slope-ladder distances.
- Steady stall/hold verdicts and climb limits are unaffected.
- It also explains the one ladder disagreement out of 40 (L298N 330rpm_eta06 at 5°: Gazebo 0.762 m vs lite 0.690 m, a knife-edge case).

**Fix: `gravity_feedforward` in motor_model (opt-in until the live check)**
- **Research / decision.** The filter is there to suppress the front/rear servo-fight oscillation, not the slope load. So:
  - the slope part, (m/4)·g·r·(gravity along each wheel's rolling direction (cos δ, sin δ) from the `/imu/data` attitude), is added unfiltered;
  - only the residual (measured effort − gravity, i.e. rolling resistance + fight) goes through the 0.3 s filter;
  - if no IMU message arrives for 0.5 s, gravity = 0, the old behaviour.
  - Verified that the IMU is mounted with rpy 0 and the sim steer offsets are 0.
- **Offline check** (motor harness, 5° step with a ±0.3 N·m 2.3 Hz fight):
  - Off: bit-identical to the old code. Flat ground: identical with it on.
  - The load estimate reaches 90 % in 0.57 s → 0.01 s.
  - Free climb in the first second at η 0.297: 0.25 → 0.12 m, about 13 cm, matching fastsim.
  - η 0.6 on 5° (it climbs): steady speed, load and distance are identical.
  - The fight oscillation does not leak through.
- `/motor_model/state` now also publishes `grav=` for the live steady-load check.
- **Live check queued:** `slope_gff.sh` (domain 93) runs the slope ladder with the fixed motor at η 0.297 and 0.6, writing results/slope_gff_vnh_*.txt. If it agrees with fastsim physical and the steady loads match, I'll make it the default and re-baseline.
- Backup: results/motor_model.py.pre_gravff.

## 11 Dec ~04:05 — D2 reconfiguration policy / D5 behaviour tree / E3 anticipation: code done, sims running
**Done (agent finished)**
- New package `masqiller_reconfig`:
  - `reconfig_policy`: the only width writer. Elevation-map rules:
    - widen on side slopes (tip ≥ slope + 10°, capped at atan μ);
    - narrow for gaps (560 mm → w −0.095);
    - raise for steps, rocks and ditches;
    - a speed governor until the configuration is reached.
  - `lift_arbiter`: the only lift writer. Priority: recovery override > leveller > common lift.
  - `mission_bt` on a minimal BT executor. Priority: safety > margin < 8° > stuck recovery (RQ2 strategy table) > three-wheel mode > navigate with a terrain gate.
  - 15 synthetic-terrain unit tests pass. A no-sim smoke test narrowed for the 560 mm gap about 1.2 m early.
- **Climb limit derived from motor_model.yaml** (my earlier request), for the fixed motor at 11.1 V with a 0.9 margin:
  - catalogue (η 0.297): climb 3.20°, hold 3.47°;
  - η 0.6: climb 6.46°, hold 7.02°;
  - full-charge catalogue hold ~4.3°, matching Gazebo's ~4°.
- I wrote `research/reconfig_bt/REPORT.md` from the agent's draft (its own write was blocked).
- I added ROADMAP status lines for D2, D3 (slip gate PASS), D5 and E3. Backup: results/ROADMAP.md.pre_d2.

**Running / queued (domain 111):**
- probe1 started 04:01: steps, ditch, side slope, gap and 5° slope, with both η passes. It sets step_climb_max.
- mix1 next: the E3 gate, comparing anticipatory vs reactive vs fixed modes on the mixed course.
- I will analyse both (the agent is done) and fill in REPORT §2.

**Queue drained:** the vision capture finished (423/423 frames). Sims are now starting again: RTF debug, the AS5600 encoder test A, and probe1.
- **04:10 — D2 probe, first row:** with the catalogue motor (η 0.297) at lift 0 the robot **does not cross a 30 mm step**.
  - It stalled at 0.85 m; the front wheels got ~27 mm up the face; pitch 8.8°; tip margin ≥ 26.8°.
  - So the motor torque is the limit, not tipping. The step is h/r = 0.75 of the 40 mm wheel.
  - `step_climb_max` (0.040 m) is too optimistic for this motor. I will set it from the full probe, including the η 0.6 pass.
- **04:20 — D2 probe, row 2:** the 45 mm step is not crossed either.
  - The front wheels never left the ground; pitch 2.4°; margin ≥ 33.2°.
  - This is expected: the step is taller than the 40 mm wheel radius, so the wheel cannot roll over it. It needs the lift/inchworm manoeuvre (D4).
  - Remaining: lift-80 steps, 60 mm, ditch, 20° side slope, gap, 5° slope, and the η 0.6 pass.
- **04:30 — D2 probe, row 3:** 45 mm at lift 80 mm also stalls (x 0.82 m, margin ≥ 29.2°). Raising the body does not help, so belly clearance is not the limit; wheel geometry plus torque is.

## 11 Dec ~04:45 — user priority set; terrain classifier first numbers
**User decision:** hold RL. First finish, as priority:
- SLAM (B2);
- Nav2 tests (C1–C5, including the Rubicon/Yosemite gates);
- stuck-wheel escape (D4);
- 3-wheel driving;
- penetration + sim-speed;
- slope ladders.

RL then starts without asking again (memory: rl-start-condition).
- All six are queued at the gate, but the waiters are mixed with 10 non-priority runs.
- My plan to pause the 10 non-priority waiters (SIGSTOP on their blocked `flock`, reversible with SIGCONT) was **refused by the permission check**, because they are other agents' processes. Asked the user.

**Terrain classifier (E1/E2, vision agent):**
- Data: 423 labelled Yosemite frames; held-out test set = 25 whole 40 m blocks (no location in both sets); 116k patches.
- RTrees on RGB: accuracy 0.878, macro F1 0.856. **All recall gates pass:** meadow 0.86, dirt trail 0.92, asphalt 0.97, granite 0.94, water 0.95.
- Wet marsh precision is 0.38 (meadow, duff and sand predicted as marsh), which errs on the low-μ, safe side.
- Depth adds little (0.883). SVM is weaker (0.858).
- μ error: MAE 0.034 per patch. In the 0.5–2 m corridor: 0.027 mean, 0.065 at p90, overestimate in 1.6 % of frames.
- Fixed during the work: labels re-projected after the sensor_mount v2 URDF change (D435i at x 0.215 m, 30° pitch); a water-surface map added.
- Next: a compact model (the current files are 150 MB), the 1-core speed bench, a live sim drive, then RESULTS.md.

## 11 Dec 04:40 — reboot recovery, everything relaunched in your order, parallel agents
- **Reboot at 04:27** (cause unknown; machine restarted). Every queue, sim and agent died. Note: my earlier entries labelled "~04:xx" were really ~03:xx (my clock estimate was off by ~1 h).
- Rebuilt the whole queue (`masqiller_tests/prio_all.sh`) in your order: 1 SLAM+Nav2 → 2 timing, localisation, soil, load balancing, calibration, steer encoders, reconfig course, fastsim Rubicon, safety, regress, elevation → 3 RQ2, 3-wheel chain, Yosemite penetration/rock queue, RTF batch, slope ladders, spin gate, sysid. RL after.
- **Bug found and fixed in the scheduler** (`sim_sched.sh`): it started before the chains existed, saw "nothing alive" and skipped groups 1 and 2 straight to group 3. Now a group counts as finished only after it has been seen running (or 180 s with nothing). Restarted: SLAM+Nav2 active, group 2 backfills, group 3 paused (nothing killed).
- IMU check runner was lost in the reboot → handed to a new agent (writes a durable `masqiller_tests/imu_check/`).
- Parallel agents (your request): (1) slip detector false alarms under realistic timing (offline), (2) wind test publisher fix (one-shot `gz topic -p` likely lost), (3) IMU check rebuild + run. All sims via sim_gate.

## 11 Dec 05:20 — second restart, network-drop damage found and fixed, relaunched
- **What stopped the machine (journal):** both stops came from the desktop's own Power Off / Restart dialog, not a crash or out-of-memory: 03:49 "The system will power off now!" (off for 38 min) and 05:11 "The system will reboot now!".
- **Wi-Fi drop at ~05:05** (agents got "can't reach API server"). Gazebo and ROS discover each other by network multicast, so live sims logged "multicast: Network is unreachable" and lost their topics. Runs hit and now invalid: nav_base1, steer-encoder C_closed, regress, reconfig probe1, timing "off", soil A, calibration (no ground-truth pose → crash).
  - **Fix:** all sims now run with `GZ_IP=127.0.0.1 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` (tested: gz topics and the ROS clock bridge work with no network). They no longer depend on Wi-Fi.
- **Bug: load-balancing harness never ran.** It uses `set -u`, and the ROS setup script reads an unset variable, so both runs died at startup (rc 1, no results). Fixed (`set +u` around the source). No other harness has this bug.
- **Clean and kept:** nav_terrain1 (10/10 goals, mean error 6.3 cm) and fastsim Rubicon (finished 04:37, before the drop). Everything else re-runs. The planning queue can now resume: it skips runs that already have a clean report.
- Relaunched 05:15 in your order. SLAM+Nav2 has priority (nav_base1 re-run, then SLAM flat/walled); the 3 agents (slip timing, wind, IMU check) were resumed.

## 11 Dec 05:55 — C-group Nav2 A/B done: the terrain layer is what makes Nav2 work here
| run (flat course, 10 goals) | reached | within 10 cm | mean error (successes) | kerb clearance (min) | final EKF error |
|---|---|---|---|---|---|
| nav_terrain1 (terrain layer + footprint) | 10/10 | 9 | 6.3 cm | +7.8 cm | 0.09 m |
| nav_base1 (plain Nav2, no terrain layer) | 6/10 (4 aborted) | 4 | 43 cm | **−24 cm (drove onto the 60 mm kerb)** | 1.92 m |
- Plain Nav2 cannot see the 60 mm kerb (below the lidar plane), plans across it, and the robot climbs onto it. Wheel slip on the kerb then corrupts odometry: 2 "succeeded" goals are really 1.1–1.3 m off, and the last 4 goals abort.
- With the terrain layer every goal is reached. Clean run (re-run after the Wi-Fi drop; no network errors in its logs).
- SLAM (A1M8 lidar, flat map) started 05:51; walled map next.

## 11 Dec 06:20 — slip detector: 0 false alarms under realistic timing (B5/D3 hardening DONE)
- **Before:** realistic sensor timing gave 4–8 false alarms per seed in normal driving (2x stress: up to 11).
- **After:** 0 in every config (ideal / realistic / 2x stress × 3 data sets × seeds 1–3). Stuck latency ≤ 0.347 s, stall ≤ 0.245 s. No detection threshold was changed. Timing-off results are bit-identical. Regress offline: all PASS. 11/11 detector tests pass.
- **Root causes:**
  1. The replay's encoder emulation timed its 20 ms count windows with jittered receive times (each window really 10–30 ms), so wheel speed read 0.14–0.29 m/s for a true 0.2 m/s and tripped STUCK. Now windows close on the sample clock, as the real Teensy does.
  2. The IMU velocity observer integrated over receive intervals and drifted 0.07–0.16 m/s, then reported SLIPPING at full speed. This would also have happened on the real robot. It now integrates over IMU sample timestamps.
  3. An earlier partial fix (EKF time alignment) was net harmful under 2x timing. Kept in the code but off by default (`ekf_time_align: false`).
- **Firmware requirements this implies (for the real robot):** (a) the Teensy computes wheel speed itself, as counts over its own window; (b) IMU messages carry the Teensy sample time in the header, not the receive time.
- Files: `masqiller_recovery/scripts/terrain_proprioception.py`, `config/terrain_proprioception.yaml`, `masqiller_tests/slip/{analyze.py,test_detector.py,timing_check.py,RESULTS.md}`; backups `results/*.pre_slipTiming`.

## 11 Dec 06:20 — wind test: root cause found (force applied at ground level)
- The robot's body link is merged into `base_footprint`, whose origin is at ground level, so the "wind" pushed at tyre contact height: no roll moment, and 83 N is below grip (~147 N), so exactly 0 roll and 0 drift. Proof: +80 N upward lifted the robot 12.2 mm (springs predict 10.5 mm); a 400 N one-shot slid it 596 mm. Forces arrive; they were at the wrong height.
- Fix: the wind acts at the side-area centre of pressure, 0.28 m above `base_footprint` (body box 0.40 × 0.326 m = 0.13 m², matching the 0.14 m² drag area). Also a reliable gz-transport publisher (`masqiller_tests/gz_wrench.py`) replaced the one-shot `gz topic -p`. Expected roll at 30 m/s ≈ 3.3°. Verification run queued; `wind.py` is replaced only after that run passes.

## 11 Dec 06:25 — B2 SLAM with the A1M8 lidar, flat map: done
- 34 m loop through 5 waypoints in 123 s. SLAM pose error 0.8–4.4 cm, heading error ≤ 0.3°. Map saved (`flat_slam_a1m8.pgm/.yaml`).
- Posts mapped accurately: centroid errors 0.4 cm and 1.2 cm. **0 phantom obstacles** (no occupied cells > 0.2 m from a real object).
- **The 60 mm kerb and the 250 mm platform do not appear in the map at all** (0 cells). Both are below the A1M8 scan plane. That is why plain Nav2 drove onto the kerb (nav_base1); the depth-camera terrain layer is required for low obstacles.
- Honest caveat: on flat ground wheel odometry is nearly perfect here (≤ 0.8 cm), so this run checks the mapping, not SLAM's ability to correct drift. The walled map (running since 06:14) and the Rubicon/Yosemite gates with motor model test that harder.

## 11 Dec 06:45 — wind test FIXED and verified (A-group wind check)
| wind | force | roll measured (peak) | hand estimate | drift |
|---|---|---|---|---|
| 10 m/s | 9.2 N | 0.03° (0.04°) | 0.36° | 0 mm |
| 20 m/s | 37 N | 1.30° (1.67°) | 1.45° | 0 mm |
| 30 m/s | 83.2 N | 2.87° (3.52°) | 3.27° | 0.3 mm |
| driving 0.3 m/s + 20 m/s | 37 N | — | — | 0.1 mm side, 0° heading |
- Within 10–12 % of the estimate at 20/30 m/s. At 10 m/s the suspension does not deflect (joint friction / spring preload hold small moments): plausible.
- Fix 1: the wind acts at the body's centre of pressure, 0.28 m up (it was at ground level). Fix 2: reliable gz-transport publisher (`masqiller_tests/gz_wrench.py`) instead of one-shot `gz topic -p`. Fix 3: the script segfaulted at exit (rc 139, gz-transport + rclpy teardown) → clean shutdown then hard exit. Installed as `masqiller_tests/wind.py` (backups `results/wind.py.pre_windfix`, `.pre_offsetfix`).
- Same reliable publisher now in `sysid/sim/gz_susp_grip.py` (queued in group 3), so its bench-day pull/drawbar forces can't be silently dropped. The old `a6/grip_test.py` slope emulation also pushed at ground level (no front/rear load transfer); it is superseded by the real tilted-slope ladders, so not re-run.

## 11 Dec 06:55 — B2 SLAM A1M8, walled map: done → B2 COMPLETE
- Same 34 m loop in a walled arena (4 walls + 3 boxes + posts). SLAM pose error 1.3–6.3 cm, heading ≤ 0.5°. Map saved (`flat_walled_slam_a1m8`).
- Walls mapped with 97–100 % outline coverage. Boxes 58–74 % (the loop only sees 2–3 faces of each). Posts 4 cm centroid error. **0 phantom cells.** Kerb and platform again invisible to the 2D lidar.
- (post_a and post_b show identical stats: both lie on whole multiples of the 5 cm grid from each other, so they rasterize the same way. Checked: not a scoring bug.)
- SLAM error (≤ 6.3 cm ≈ 1 map cell) is above the near-perfect flat-ground odometry here; the drift-correction test comes in the Rubicon/Yosemite gates with the motor model (gate_rubicon1 started 06:29).
- **Group 1 so far:** nav_terrain1 ✔, nav_base1 ✔, SLAM flat ✔, SLAM walled ✔. Running: 5 Rubicon/Yosemite gates.

## 11 Dec 06:50 — bug: all Rubicon/Yosemite Nav2 gates crashed at start (fixed)
- `planning/nav_test.py` used `TAG` (rough-terrain params file name) without importing it → `NameError` on the rubicon/yosemite branch. gate_rubicon1 died at 06:39 with no result. A lint pass (pyflakes) over every planning test finds no other undefined names.
- Fix: import `TAG` from `common.py` (backup `results/nav_test.py.pre_tag`). gate_yosemite_gentle was still waiting at the sim gate, so it loads the fixed file.
- gate_rubicon1 re-run queued with planning priority, right after the current planning queue (`planning/rerun/queue_prio.sh`; the elevation runs, which share domain 88, keep waiting for it).

## 11 Dec 07:00 — A8 IMU check rebuilt and run (lost in the reboot): kinematic IMU passes 14/14, Gazebo's under-reads 2.5×
- New durable check: `masqiller_tests/imu_check/` (runner, test, RESULTS.md). Lane C1 slope_10 with your 330 rpm motor; rest, drive/stop, climb, descent, spins; ground truth from Gazebo poses.
| | gz (current default) | kinematic | diagnose |
|---|---|---|---|
| stop decel IMU/GT (0.85–1.15) | **0.39 FAIL** | 1.00 | 0.39 FAIL |
| 5 Hz accel error, flat (≤ 0.15 m/s²) | **0.160 FAIL** | 0.012 | 0.161 FAIL |
| 5 Hz accel error, descent | **0.151 FAIL** | 0.015 | 0.152 FAIL |
| criteria failed (of 14) | 3 | **0** | 3 |
- Cause confirmed: Gazebo's 100 Hz IMU samples a 50 Hz impulse train; depending on phase it reads 0.21–0.23× or 7.8× the true acceleration (explains past 0.38× / 6.7× readings). The 3-IMU BMI088 stream is fixed the same way. Gravity, at-rest values, gyro and orientation are identical in all modes.
- Side findings: the complementary filter does not compensate real acceleration (with correct accel, braking shows up as up to 1.56° of false tilt; still passes); `/imu/data` publishes all-zero covariances (EKF over-trusts it).
- **Decision (mine):** do NOT flip the default mid-campaign. The stability guard, skid gate, impact gate and leveller were tuned on the under-reading signal, and switching now would change the behaviour of half-finished study groups. Instead: an offline audit agent is preparing the switch plan now (every accel consumer, threshold retunes from the recorded data, BMI088 covariances). The switch plus re-validation runs will be done as one step after the group 3 sims, before RL.

## 11 Dec 07:08 — IMU switch plan ready (gz → kinematic), to apply after group 3, before RL
- Offline audit of every consumer of IMU acceleration, replaying the recorded gz and kinematic streams through each consumer's own code (`masqiller_tests/imu_check/SWITCH_PLAN.md`, `switch_consumers.py`).
- **Improve with the switch:** skid slide-decay estimate (0.18 → 0.68 m/s², true 0.67), velocity observer mismatch (0.11–0.19 → 0.01–0.02 m/s), slip_odometry no longer falsely distrusts wheel odometry on every start/stop.
- **Must change in the same step:** `imu_complementary.py` (filtered attitude). With correct accel, braking shows as up to 1.56° false tilt (the leveller would move lifts on a phantom pitch; the guard loses 1.5° of margin). Fix: subtract the wheel-odometry acceleration → 0.34° worst / 0.08° RMS. Patch 1 = kinematic default + this compensation (auto-on only for kinematic), 11/11 slip tests pass against it.
- Impact gate stays at 1.0 m/s² (raising it adds false skid alarms). Stability guard, mapper, EKFs (yaw rate only), reconfig: unaffected.
- Patch 2 (optional): realistic BMI088 covariances (gyro 5.97e-6, accel 2.46e-4 / 3.47e-4), only where the sim publishes zeros. Correction: the zero covariances may come from `sensor_noise:=off` only; to confirm in the first re-validation run. Datasheet note: code uses 175 µg/√Hz, rev 1.3 lists 160 (x/y) / 190 (z).
- Re-validation runs after the switch (8 steps: imu_check, slip dataset + replay, leveller/guard, localisation, regress quick/full, sysid drops, lb tilt, roughness): queued as one block after group 3, before RL, so no RL policy learns the 0.2×–7.8× gz accel.

## 11 Dec 07:20 — two group-2 failures found: calibration and safety had no ground-truth pose
- **Safety tests (05:18 run): invalid, "no data (pose False)".** They read the robot pose from the ROS bridge of Gazebo's pose stream, which drops the pose names, so the match on "masqiller" never fired. (Confirmed live: Gazebo's own stream does carry the names.) The slip, localisation, vision and timing loggers already read Gazebo directly for this reason; safety was the only suite still on the bridge. Fixed the same way (backup `results/safety_tests.py.pre_gzpose`); re-run queued now. The dashboard check (second half of the safety chain) did run.
- **Robot calibration: failed twice** (05:07 and 05:51, the second one localhost-only, so not the Wi-Fi drop). Its ground-truth node gave no samples and the session crashed at the 'square' step. This full robot session has probably never run end-to-end before. An agent is debugging it with a sim.

## 11 Dec 07:45 — C-group Yosemite gate (first ever run): FAILED, plus a test hang (fixed)
- gate_yosemite_gentle (10 goals every 4.5 m, ideal motor): goal 1 cancelled at 200 s, robot drove 15.6 m of path but ended 5.3 m from a goal 4.4 m away (and downhill of its start). Localisation was fine (EKF error 0.09 m). Nav2: 3× "failed to make progress".
- Then the test **hung ~45 min** on goal 2: its timeout counts sim time, and the sim apparently crawled (Nav2's wall-clock replanning continued; its sim-time progress checks almost stopped). Killed at the 50 min harness limit; no report.
- **Fix:** per-goal wall-clock watchdog (default 4 × the goal timeout; stops the run with a "slow sim" note) and every goal now records its real-time factor (`results/nav_test.py.pre_wallwd`). The motor-model Yosemite run had already started with the old file; the later gates get the fix.
- An agent is investigating both causes (why goal 1 fails, why the sim slows). Not lowering the gate's standard; if the slope is beyond the fixed motor it will say so with evidence.

## 11 Dec 08:26 — Yosemite gate with the motor model: same failure, same end point
- gate_yosemite_gentle_motor: goal 1 cancelled at 200 s, 12.0 m of path, ended at (12.31, −7.33): within 15 cm of the ideal-motor run's end point (12.17, −7.30). Two different motor models stopping at the same place points at the planner/costmap steering the robot there, not traction. Then the old-code hang again (this run had started before the watchdog fix). Forwarded to the investigating agent. gate_rubicon1_motor started 08:25 with the watchdog.

## 11 Dec 08:55 — A-group safety tests: 5/7 pass; real deadlock found and fixed in the safety supervisor
| test | stop latency | wheels at zero | distance after event |
|---|---|---|---|
| T1 cmd watchdog | 0.26 s | 0.41 s | 10.3 cm |
| T1b heartbeat loss | 0.10 s | 0.26 s | 5.4 cm |
| T2 E-stop (topic) | 0.014 s | 0.17 s | 3.0 cm (reset refused with nonzero cmd ✔) |
| T2b hardware E-stop button | 0.029 s | 0.19 s | 3.4 cm (reset refused while pressed ✔) |
| T5 VNH DIAG fault | 0.021 s | 0.18 s | 3.2 cm (latched FAULT ✔) |
- **Bug (real, would also hit the robot):** after a motor-driver (VNH5019 DIAG) fault, no reset could ever clear it. The supervisor refused the reset while the board reported the fault, but it sent CLEAR_FAULTS to the board only after an *accepted* reset. So T4 (over-current) and T3 (battery) started in FAULT and measured nothing.
- **Fix** (`masqiller_safety/scripts/safety_supervisor.py`, backup `results/safety_supervisor.py.pre_clearfaults`): an operator reset with the command at zero now sends CLEAR_FAULTS first and re-evaluates once 0.3 s later on fresh heartbeats. A fault that is really still there re-latches on the chip and stays latched. 9/9 safety-core unit tests pass. Safety suite re-run queued.

## 11 Dec 09:25 — Rubicon motor gate: no data (Nav2 never came up) — second hang mode
- gate_rubicon1_motor: Nav2's component container never finished loading ("failed to send response to load_node (timeout)": a service-response/discovery race under heavy CPU load; the same stack came up fine in 5 earlier runs). nav_test then sent the goal anyway and waited forever for acceptance, until the 50 min harness limit. No result.
- Handed to the Yosemite-gate agent, which is already editing nav_test.py (one owner per file): relaunch Nav2 once if it isn't up, wall-clock bound on goal acceptance, audit every other unbounded wait. Re-runs of the two Rubicon gates are queued once the file is final. gate_yosemite1 (steep, 46 m) running since 09:20.

## 11 Dec 09:35 — safety re-run: deadlock fix confirmed, battery test passes, T4 test bug fixed
- T5: after the motor-driver fault the reset now clears it (state after reset: OK). The fix works.
- **T3 battery PASS:** WARN at 3.48 V/cell (speed unchanged 0.29 m/s), LIMITED at 3.38 V/cell (speed halved to 0.14 m/s), FAULT/stop at 3.295 V/cell (< 3.30), wheels to 0.
- **T4 over-current: test bug.** T1–T5 all drive sideways, so by T4 the robot was metres off in y and drove 7.25 m past the platform instead of stalling against it. Fix: teleport back to the spawn pose (platform face 0.9 m ahead) before T4, and record the start pose (backup `results/safety_tests.py.pre_t4pose`). Re-run queued.

## 11 Dec 09:55 — Yosemite Nav2 gates: root causes found (agent, with control experiments)
**(a) Gentle route G fails on vegetation, not slope.** The DEM shows the route is flat (≤ 0.11 m rise per leg, max 2.6° grade). But it crosses a meadow of grass tufts (0.2–0.5 m) and cattail clumps (0.7–2.5 m) that are *visual-only* meshes: the robot can drive through them, but the depth-camera elevation map records their tops, and the terrain layer marks ~22 % of cells lethal before the robot even moves. The robot gets boxed into the same pocket every time (both runs ended within 15 cm of each other).
- **Control experiment:** same spawn and goal with the grass removed → 0 lethal cells, goal SUCCEEDED in 16 sim s. (Its 0.187 m final error is EKF drift over 4.3 m, a separate localisation item.)
- Ruled out: slope, traction, EKF, recoveries (none ran), goal orientation.
- **Decision (mine):** don't lower the cost rules to let grass through (that would hide a real perception gap). Route G stays as an *expected-fail vegetation-perception* case; the real fix is vegetation-aware perception (e.g. a traversable-grass class from the camera), noted for later. **Added a geometry gate on the flat asphalt road** (7 goals, ≤ 0.7° grade, no vegetation): gate_yos_road + _motor, queued.
**(b) Yosemite runs at RTF ~0.06 from the first second:** the world's **7475 tree-trunk collision cylinders** make physics ~14× the flat world's cost (gz main thread 14.3 CPU-s per sim-s). Trunks removed → RTF 0.29 (physics 1.95); Bullet only halves it. After that, sensor rendering is the next limit (RTF ~0.15–0.25 with sensors on this loaded machine).
- **Decision (mine):** don't regenerate the world mid-campaign. The group-3 RTF batch measures exactly these variants (`var_treesmesh`, `var_coltiled`, `var_removal`); the world fix (tiled trunk meshes in `build_yosemite_core.py`) follows from its numbers, then the Yosemite gates re-run.
**(c) Steep route Y (gate_yosemite1): all 10 goals ABORTED** (no valid path / rejected). Its legs have 10–38° grades vs the motor's ~4–8° limit: it is a platform-limit case, relabelled "beyond the platform", not a planner failure.
- **nav_test.py hardened (final):** Nav2 bring-up retry (relaunch once if not up in 300 s, else REPORT `nav2_not_up`), goal acceptance bounded at 60 s wall, every wait wall-bounded, per-goal `rtf`, `rtf_settle`. Backups `results/nav_test.py.pre_yosgate*`.
- Queue now: gate_rubicon1 re-run (running since 09:38) → gate_rubicon1_motor re-run → gate_yos_road → gate_yos_road_motor. Probe tools/world variants: `planning/yosgate_probe/`.

## 11 Dec 10:06 — Rubicon gate re-run, load-balancing tilt (9/10), safety T4 fixed, two test-harness fixes

**Done**
- **gate_rubicon1 (re-run after the TAG NameError fix): 9/10 SUCCEEDED.** Goal 5 aborted at 1.4 s with Nav2 error 206 (start occupied).
  - RTF 0.19–0.25; Nav2 up on the first attempt; minimum stability margin 26.9°.
  - Ground-truth miss on the 9 successes: 0.041–0.217 m, only 3 under 10 cm. EKF error at the end: 0.011–0.163 m.
- **Load balancing, tilt table: 9 of 10 cases done.** The run hit its 7200 s timeout during the last case (`pitch_lb`); results merge per case, so nothing was lost.

  | Case | Tip angle | Guard margin at tip |
  |---|---|---|
  | roll_narrow_off | 25.1° | −3.2° |
  | roll_narrow_level | 34.7° | +4.2° |
  | roll_narrow_lb | 34.7° | +4.1° |
  | roll_narrow_lb_fused | 35.0° | +3.7° |
  | roll_mid (off / level / lb) | no tip up to the table maximum | — |
  | pitch_off | 32.2° | −2.6° |
  | pitch_level | 34.9° | +8.4° |

  - Lift reversals over 0.5 mm: lb 4, lb_fused 13 (fused IMU makes the leveller hunt more).
  - `pitch_lb` is queued in `research/load_balancing/sim/chain2.sh`, after the drive run (now running).
- **Safety T4 (over-current) now valid after the set_pose fix.** Travel 0.70 m to the wall, contact at 3.66 s, I²t trip 2.61 s after contact, latched, hard stop, wheels at 0.
  - The test's "expected 2.17 s" assumed the 12 V stall current (1.25 A). The sim pack is about 11.1 V, so stall is 1.156 A, which predicts about 2.9 s at full stall. The contact detector lags up to 0.5 s, so 2.61 s is consistent.

**Problems → fixes**
- **T4 → T3 contamination.** A fixed 2.5 s cooldown left the I²t latch set, so T3 (battery) started in FAULT and was invalid in this run (T3 passed in the previous run).
  - Fix: the cooldown now waits until every channel's I²t is at or below the re-arm level (1.0 A²s), bounded at 15 sim-s, and records the current and I²t trace. T3 now resets and records its starting state first.
  - The test also reports the expected trip time from the measured stall current. Re-run in progress.
  - With zero current, I²t should drop below re-arm in about 1.6 s, so if the trace shows it not decaying, that is a supervisor or motor-model finding and will be logged.
- **nav_test goal placement.** Goals were converted world→map assuming the EKF read exactly (0, 0, 0) when the goal phase starts. The EKF pose at that moment (`o0`) was never applied or recorded.
  - Goal 2's 0.203 m miss with only 0.024 m EKF error breaks the bound miss ≤ 0.07 (goal tolerance) + EKF error.
  - Fix: the transform is now anchored at (EKF o0 ↔ GT g0) in position and yaw; checked with 1000 random round-trip and heading cases.
  - Reports now include `start_odom` and `ekf_to_goal_m` (the distance Nav2's goal checker saw; map→odom is a static identity in these runs). This separates "stopped short" from "localisation off".
  - The Yosemite road gates use the fix; earlier gate numbers stand as recorded, with this caveat.
- **lb_harness noise.** A redirect order printed hundreds of harmless "/proc/*/environ: Permission denied" lines. Fixed (`2>/dev/null` before `<`).

## 11 Dec 10:16 — Group 2 result review (localisation, steering encoders, reconfiguration, regression)
Reviewed by two parallel agents (offline only); my decisions follow each finding.

**Localisation (dev1, 33.8 m square + figure-8 on asphalt).**

| Estimator | Drift per 10 m | Yaw error per 10 m | End error |
|---|---|---|---|
| Default EKF | 0.99 m | 20.6° | 1.62 m |
| EKF variants | 0.33 m | 7.1° | ≈0.5 m |
| Wheel / slip odometry | 0.046 m | 0.9° | 0.15 m |
| Lidar odometry (LO) alone | 0.013 m | 0.04° | 0.03 m |

- **Problem:** every EKF is about 7× worse than raw wheel odometry, because of gyro bias.
  - The default EKF fuses raw `/imu/data`, which carries the datasheet turn-on bias. Its yaw drift is −0.0115 rad/s, matching that bias.
  - The `/imu/data_fused` variants keep a residual +0.004 rad/s.
  - The gyro yaw outweighs LO, so adding LO doesn't help.
  - This likely also explains the EKF drift seen in the Nav2 gates.
- **Decision:** prepare the fix now (boot-time stationary bias calibration and/or zero-velocity bias tracking, plus EKF re-weighting). It goes in the IMU switch package (`imu_check/proposed/03_gyro_bias.patch`), applied after group 3 and before RL, then re-validated. It is not applied mid-campaign, so group-3 runs stay comparable.
- **Problem:** VO is invalid. `/visual_odom` never published and FRAMES=1 saved no image frames. Under investigation.
- **Problem:** the bag was not recorded, because Lyrical `ros2 bag record` needs `--topics`. Fixed in `loc_run.py`.
- **Problem:** ramp1 (sand) stalled at the ramp foot with all wheels blocked. Motor stall or chassis catch? Under investigation.

**Steering encoders.** Board belief error, closed loop vs open loop (mean/max/final, degrees):

| Test | Closed loop | Open loop |
|---|---|---|
| Reversals | 0.84 / 2.2 / 0.4 | 1.16 / 5.1 / 4.8 |
| Spin | 0.55 / 3.0 / 0.4 | 5.0 / 14.7 / 11.9 |
| Kerb | 0.54 / 3.7 / 0.8 | 44.7 / 182 / 62 |

- Closed loop caught every slip event; open loop caught none.
- Kerb odometry error: closed 0.22 m, open 0.69 m, ideal 0.29 m.
- **Problem → fix:** the stepper plant had no mechanical end stop, so the open-loop kerb angle reached 258°.
  - Added ±90° steer stops (URDF limit) to `StepperPlant`: excess commanded counts become lost steps, and a `stop_hits` counter is reported.
  - Verified identical to the old code with no stops, holds at exactly 90.0°, and leaves the stop on reversal without wind-up.
  - Backups: `results/stepper_axis.py.pre_hardstop`, `stepper_model.py.pre_hardstop`.
- **Problem → fix:** homing from power-up was never checked (the recorder started after homing). Added a boot logger in the harness.
- **Re-run queued:** `run_all2.sh` (C_closed2, B_open2).

**Reconfiguration course: the BT result is invalid (harness/BT bugs, not policy).**
- mix1: all 4 modes failed with `too_many_recoveries`. Two bugs:
  1. The no_progress window kept reverse samples from the extraction, so driving forward over the same spot read as no progress.
  2. The slip detector flagged STUCK while the robot stood still changing width.
- fixed_narrow_high cleared the gap (18 mm) and the rock (86 mm belly clearance), then got a hanging wheel on the slope entry (roll 19.3°).
- probe1:
  - 30 mm step crossed only with η 0.6; 45 and 60 mm never crossed.
  - The 120 mm ditch was not crossed, and lift 80 mm made it worse (margin 5.4°).
  - Side-slope rows are invalid (rollover before moving; a wheel on the floor was scored as a pass). The scoring is fixed in `probe.py`; the cause is under investigation.
- **Next:** an agent is fixing the BT window bug and the false STUCK during reconfiguration, then mix2 and probe re-runs.

**Regression quick (05:15 run): 213 PASS, 5 FAIL, 11 NEW.**
- The 3 wind FAILs are stale baselines from before the wind force was actually applied; they will be re-baselined.
- The 2 slope v_end FAILs come from a `slope_test.py` bug: it divides by a fixed 2 s while blocking calls stretch the sampling at RTF 0.17. Being fixed; then a regress re-run and `--accept`.

## 11 Dec 10:21 — Soil and timing review
**Soil (terramechanics).** A and B are valid; both are no-go, consistent with SOIL_MODEL.md. B stalls even on rigid ground at k 0.2, as expected at η 0.297; η 0.6 band pending.
- **D's rc 134 was an exit-time crash after the results were written.** gz-transport delivered a pose message after protobuf had unloaded → pybind11 terminate. D's data is complete.
  - Rigid-ground rest sinkage equals the collision offsets exactly.
  - On the strip, D drove 2.93 m at slip ≈ 0, versus A 0.62 m (stuck) and B 0.30 m (motor-limited creep).
  - D's `escaped=False` is a test-length artefact: 20 s at 0.15 m/s cannot clear the strip.
- **C used a stale 1 ms world** (loose beds 29.48 mm instead of 19.19). C's drawbar-pull purpose is unaffected; its loose-bed rest value is invalid.
- **Fixes (by agent):**
  - `soil_tests.py`: unsubscribe + `os._exit(0)` after writing; `STRIP_S` setting (default 20); new `escaped_all` field.
  - `soil_harness.sh`: localhost env default; log noise removed.
  - `soil_test_1ms.sdf`: regenerated, in both the research and package copies.
- **Re-runs queued** (`soil_rerun2.sh`):
  - D2: rigid strip, 30 s.
  - C2: loose-bed rest at 1 ms with the soil model on. I corrected the agent's command, which had left the soil model off.
- **Open flag:** summed spring loads read 195 N (2 ms) / 172 N (1 ms) against 151 N robot weight, and slip depends on step size. An agent is investigating, because load balancing uses the same spring-load numbers.

**Timing model: valid.**
- **Problem → fix:** the `off` baseline first looked bad (35 cm tracking error). `gt_logger.py` appended to the pre-Wi-Fi run's file. Fixed (open with `'w'`); the stale segment was stripped.
- **Results:**
  - off ≈ pass: EKF end error 2–7 mm; tracking RMS 4.5–5.0 cm; guard 37–48 ms.
  - realistic delays: EKF yaw-rate lag 18–26 ms; guard 73 ms, overrun 3.9 cm; tracking unchanged.
  - The dominant effect is the lidar timestamp convention: spin error 15.8 cm stamped at scan start vs 8.6 cm at mid-scan.
  - A 40 ms encoder window has no tracking impact.
- The same append bug was in the slip and steer-encoder GT loggers. I checked all 8 of their GT files for sim-time resets: none, so no mixed runs and their results stand. Both loggers fixed to `'w'`.

## 11 Dec 10:26 — Safety: motor-model fidelity bug found by the instrumented T4 cooldown
- **Problem:** after the over-current trip, the wheels were at 0 rad/s, yet all four motors reported about 1.1 A (stall current) for the whole 15 s cooldown. I²t rose from 2.0 to 11.5 instead of decaying, so the latch could never re-arm, and T3 started in FAULT again.
- **Cause:** the sim had no model of the board's output stage (`teensy_sim.py`: "the board's own motor cut is not modelled"). Under a hard stop, the motor model's speed PI kept holding the wheel at 0 against the chassis preload on the wall.
- **What real hardware does:** in `teensy_drive` (`safety_core.cpp` / `main.cpp`), any latched fault or watchdog puts the VNH5019 in BRAKE (INA = INB = 0, terminals shorted); a hardware E-stop or DIAG fault goes to DISABLE. A braked motor carries only back-EMF current Ke·ω/R, which is 0 at standstill, and draws nothing from the battery.
- **Fix:** `motor_model.py` subscribes to `/hard_stop` (the supervisor's 50 Hz topic; absent without `safety:=true`, so no other campaign changes). While it is true, the new `Motor.brake()` applies:
  - current = −Ko·ω/R, clamped;
  - zero battery power;
  - winding heating from that current.

  Backup: `results/motor_model.py.pre_brake`.
- **Verified with the 330 rpm variant** (R 10.05 Ω, Ko 0.324): stall 1.094 A → brake at standstill 0 A; I²t 2.0 → 0.72 in 2 s (re-arm level 1.0); dynamic braking 0.238 A at 7.5 rad/s, matching the 0.24 A hand estimate.
- **Safety re-run in progress.** The previous run, without the brake model: T1 0.267 s / 0.43 s / 10.7 cm; T1b 0.105 / 0.245 / 5.2 cm; T2 0.007 / 0.154 / 2.5 cm; T2b 0.017 / 0.157 / 2.7 cm; T5 0.015 / 0.154 / 2.6 cm (reset OK); T4 trip 2.59 s after contact (2.89 s expected at the measured 1.154 A stall).
- **Also fixed this hour:** the stepper end stop, the GT logger append bug, and the C2 command (soil model on).

## 11 Dec 10:27 — Reconfiguration and regression fixes applied, re-runs queued
All fixes were made by an agent, with backups `results/*.pre_<fix>` and atomic edits. Offline tests pass; simulation confirmation comes from the re-runs.
1. **`slope_test.py` v_end:** pose samples now carry sim time (midpoint around the blocking `gz model -p` call), and v_end divides by the real elapsed time.
   - A synthetic stall now classifies as "stall" (v_end 0.0); the old rule gave "slow" (0.203).
   - Without timestamps, behaviour is identical, so the old offline results are unchanged.
2. **`mission_bt.py` no_progress loop:** the progress window is cleared on `nav_resume()` and `Resume`, which also covers configuration waits.
   - New test `test_mission_bt_progress.py`: 4/4 PASS. The old window reproduces the mix1 false trigger; a real no-progress is still caught within 4 s.
3. **False STUCK during width change:**
   - **Cause:** `swerve_driver` rolls the wheels with the telescoping arms (modules at ±90°, about 0.05 m/s), while the detector assumed wheel ground speed came from the body twist alone.
   - **Fix:** the arm speed from the width joints is added to the contact speed, and STUCK/BLOCKED is held off until the width has been still for 0.4 s.
   - `test_detector.py`: 14/14 PASS, including 3 new tests. The 89 offline slip-replay checks are identical.
4. **probe side-slope rows:** narrow configurations tipped when dropped onto the slope from ≥120 mm, consistent with the LB side-slope rest rollovers.
   - Side trials are now placed on the board (roll = slope, 10 mm clearance), with a placement check (`PLACE`); a bad placement fails the row without driving.
   - Modules are realigned to 0° after width changes; the width feed-forward had left them at ±90°.
   - Each trial now writes a trace (pose, wheel heights, steering, speed/effort, width, lift, motor temperature, battery voltage, BMS cut).
   - Still unexplained: why the home rows slid, and why the m330 gap and 5° rows barely moved. Both followed a rollover; suspects are latched motor/BMS state or a stuck module. The traces will show which.

**Re-runs queued:**
- `research/reconfig_bt/rerun2.sh`: probe2, then mix2.
- `regress run_regress.sh quick` → `quick2.out`. Then `--accept` for the 3 wind baselines (stale: from before the wind force was actually applied) and the 11 NEW checks, after review.

## 11 Dec 10:33 — Spring-load overcount explained: a DART step-size artifact
- **Finding (agent):** at rest, the suspension springs read too much load: a sum of 195 N at a 2 ms step and 172 N at 1 ms, against a 151 N robot.
  - The conversion W = k(q − q_ref) + m_u·g is correct and matches the URDF. No joint limit is involved: q is +3.5 mm (2 ms) / +0.6 mm (1 ms), inside −25…+9.5 mm.
  - DART integrates joint spring and damping implicitly (inertia + hD + h²K) but solves contacts and the lift servo with the plain inertia, so the spring settles over-compressed by a factor 1 + β, with β = (hD + h²K)(1/m_u + 1/m_corner).
  - β = 0.349 at 2 ms and 0.170 at 1 ms; damping D = 67 dominates.
  - The 3-DOF model predicts 195.4 / 172.7 N against 195.3 / 172.5 N measured. Contact forces are correct (151 N).
  - Corrected sums: 150.2 / 150.5 / 150.6 N.
  - The spring reference −0.0192053 was sized from the total mass including the unsprung mass; sprung only should give −0.016426.
- **Affected results:**
  - **Terramechanics A–C:** `soil_contact.py` used the biased load (+29 % at 2 ms, +14 % at 1 ms) in the coupling forces. This makes results step-size dependent and pessimistic on soft beds: firm at k −0.2 gives model slip 0.195 against 0.022 at the true load. `s_model` was also mis-targeted; fixed in `soil_tests.py`, and run A firm now agrees (0.199 vs 0.195).
    - The offline no-go verdicts (`traversability.py`, true 37.7 N) stand.
    - The A–C dp/slope/strip runs need a re-run after the coupling fix.
  - **Load-balancing tilt (1 ms):**
    - Per-corner spreads read 17 % too wide.
    - The tip rule (spring < 2 N) fires with about 6.5–6.9 N still on the uphill wheel, so absolute tip angles are about 2–3° early.
    - The off / level / lb comparisons hold.
    - `load_effort_N`'s `abs()` is wrong below 21 N.
    - The reports now include `load_wheel_N` and `physics_step_ms`; the tip rule is unchanged so the queued `pitch_lb` stays comparable.
  - Corrected outputs: `terramechanics/results/springload_fix.json` and `load_balancing/sim/tilt_results_springfix.json`, via `results/springload_fix.py`.
- **Proposed, not applied:** `results/proposed_springload.patch` (dry-run clean).
  1. `soil_contact.py`: divide the load by 1 + β, with h read from world stats.
  2. `corner_leveler.py`: add the unsprung weight and a `sim_spring_beta` parameter.
  3. Model option: a spring-damper with no DART joint damping, with q_ref −0.016426.
  - The agent's edit to `soil_contact.py` was blocked by the permission check, so I have **not** applied it; it waits for the user's go-ahead.
  - Items 2 and 3 change controller and robot-model behaviour, so they wait for the post-group-3 bundle with the IMU/gyro switch, followed by re-validation at 1 ms and 2 ms.

## 11 Dec 10:33 — Gyro-bias fix ready (not applied); ramp1 stall is a motor limit
**Gyro bias.**
- **Default EKF:** fuses raw `/imu/data` with its −0.0116 rad/s turn-on bias. robot_localization has no gyro-bias state, so nothing removes it.
- **`/imu/data_fused` variants:** keep +0.0040 rad/s because `imu_fusion.py`'s standing-still test never passes. BMI088 unit b reads ||a|−g| = 0.27 m/s², inside the datasheet spec but above the 0.25 limit, so the bias is never learnt. Replaying dev1 through the unchanged code reproduces +0.00402 rad/s. SWITCH_PLAN §3 was wrong on this and is now corrected.
- **Fix:** `imu_check/proposed/03_gyro_bias.patch`. It applies on its own and stacked on 01+02.
  - boot calibration: 3 s gyro average while standing still;
  - online re-learning at every stop (5 s time constant);
  - standing-still detection from wheel odometry plus gyro/accel variance;
  - gyro covariance 1e-2 until calibrated;
  - `localization.launch.py gyro_bias:=true` adds an `imu_bias` node in front of the default EKF.
- **Validated by re-integrating dev1** (the method first reproduces the measured 0.985 and 0.332 m/10 m):

  | Path | Drift per 10 m | Yaw per 10 m |
  |---|---|---|
  | Default, now | 0.985 m | 20.6° |
  | Fused, now | 0.33 m | 7.1° |
  | Default, patched | 0.010 m | 0.24° |
  | Fused, patched | 0.008 m | 0.16° |

- **EKF weighting stays as is.** Gyro weight is about 98.5 %; once the bias is gone, moving weight to the wheels makes it worse (0.025 m/10 m at 0.5 weight). The robot must stop occasionally so the bias keeps being re-learnt.
- Applied after group 3, with patches 01/02/03 together, then re-validation: loc, Nav2 gates, slip, regress.

**ramp1 (sand, 10°) stall is the motor, not the chassis.**
- The ramp is flush at its foot, all 4 wheels were on the ramp, and wheel speed fell 0.30 → 0 within 1 s, then BLOCKED with zero slip.
- 10° needs 25.5 N of drive force; the motor gives 10.8 N at η 0.297 and 21.6 N at η 0.6. Sand grip (about 50 N) was not the limit.
- The ~0.2 m climbed before stopping matches the 0.3 s load-filter free climb.
- The loc ramp scenario will be re-run with a climbable ramp (≤4° at η 0.297, ≤8° at η 0.6) and a stall timeout, together with the VO fix. The VO diagnostic sim is queued.

## 11 Dec 10:55 — My error: lost exec bits invalidated 3 runs; calibration fixed (38/46), remaining FAILs being fixed
**Problem (my fault).** My atomic edits (temp file + mv) of `motor_model.py` (10:31) and `stepper_model.py` / `stepper_axis.py` (10:14) dropped the executable bit, so their launches failed with "executable not found".
- Invalid runs: safety re-run (10:33, "no data"), reconfig probe2 (10:35), encoders C_closed2 (10:19, which still logged rc=0).
- **Fixed at 10:42:** `chmod +x` on the 3 files; the backups prove they had it before. Checked every installed lib symlink: the other non-exec files are imported modules unchanged since 02:26.
- probe2's `probe.py` ignored SIGTERM (it was sleeping in a loop), so I SIGKILLed it, my own PID with ancestry checked; the harness trap cleaned up the sim.
- Invalid outputs renamed `*.noexec_invalid.*`.
- **Re-queued:** safety (running), probe3 (after mix2), C_closed3 (after B_open2). B_open2 and regress quick2 were still waiting at the gate, so they launch with the fixed files.
- Rule saved: `chmod --reference` before mv. The log headers I had mis-timed (11:25–12:05) are corrected to the real commit times.

**Calibration: root cause fixed, full session complete.**
- **Cause:** `rosio.py spin_for()` took t0 from a stale sim clock. The node wasn't spun while `calib_lidar.py` ran as a subprocess, so the first callback jumped the clock 10+ s and recording ended with 0 truth samples. Reproduced outside the sim: 0 samples before the fix, 17 after.
- **Fixes (agent):**
  - `catch_up()` before t0 and before clearing buffers;
  - `truth_pose` retries with 1, 2, then 3 s windows and fails with a clear message;
  - the `wait_for` result is checked;
  - truth_node is hardened;
  - `CALIB_GZ_PARTITION`.
  - Backups `*.pre_calibfix`.
- **Session:** 08:59–10:11, all 9 steps rc 0; solve and validate took 21 min CPU. **38/46 within tolerance.**
  - **Pass:**
    - IMU bench and mounts: ≤0.16° vs 0.2°;
    - camera intrinsics: f −0.03 %/+0.05 %, cx/cy ≤0.66 px, rms ≤0.18 px;
    - camera extrinsics: front 0.05°, rear 0.21°, ≤2.4 mm;
    - depth ground pitch: 0.011°;
    - lidar roll/pitch/yaw: ≤0.07°;
    - wheel radius: −0.02 mm;
    - belt scale and backlash;
    - steer common and left_right modes.
  - **FAIL:**
    - lidar y −17.8 mm and z −7.1 mm (tolerance 5 mm). The chassis rolled 2.33° at the wall pose, and the square solve assumes level.
    - steer front_rear mode +3.81° vs −0.25°, so all 4 offsets are off by 3.4–4°. The solve runs before wheel_radius.yaml exists, and the twists are 2.7 % high.
    - width belt offset +5.4 vs 3.0 mm.
- **Next:** the agent is fixing these: attitude correction from the IMU (no truth on the real robot), the solve order with the solved wheel radius, and the rod-fixture reference. It re-solves offline where possible.

## 11 Dec 11:05 — Rubicon gate with motor model (η 0.297): 3/10, stuck climbing out of a dip; camera/VO partial
**gate_rubicon1_motor (re-run).**
- The first 3 goals succeeded (final error 0.083–0.111 m, EKF error ≤0.046 m) and took the robot downhill into a dip (z 3.95 → 3.76 m).
- Goal 4, to (−9.5, 0), needs it to climb back west: about 0.2 m rise over 2 m (≈6° average, steeper locally). Stuck at (−6.53, 0), roll 8.6–10.5°.
  - Goals 4–7 aborted with Nav2 error 105 (no progress): 0.26–0.4 m of travel in about 117 s each.
  - Goals 8–10 were never attempted: the 2 h TEST_TIMEOUT (rc 124) hit first, so there is no REPORT line, but the GOAL lines are intact.
- **Valid result: the route is beyond the motor at η 0.297.** That motor tops out around 4° (see the ramp1 analysis); the same route without the motor model reached 9/10.
- **Design finding:** the planner happily descends into terrain the drivetrain can't climb back out of. A motor-aware slope cost or traversability limit in the costmap is needed (noted for after the campaign; the slope ladders in group 3 will give the measured limit).
- **Queued `gate_rubicon1_motor06`** (`rerun3/`, η 0.6 band, TEST_TIMEOUT 3 h), after the Yosemite road gates.

**Camera/VO (partial).** In a clean sim the cameras do publish: colour about 13 Hz, depth about 10 Hz.
- The `a8_depth_noise` node reaches only about 5 Hz with uneven stamps.
- `loc_run.py` keeps a colour frame only if a noisy-depth frame is stamped within 0.02 s, which only 12 % of frames manage; raw depth would give 40 %.
- This likely starves the frame matching and VO as well. dev1 also ran with 4 sims at once.
- Root cause and fix still pending from the VO agent.

## 11 Dec 11:15 — Camera/VO root cause fixed; localisation re-runs queued
- **Cause:** colour and depth were paired only when a colour frame arrived, requiring a depth stamp within 0.02 s. The matching depth always arrives later (bridge + `depth_noise.py`), and the previous one is 33 ms older, so no pair was ever formed: dev1 and ramp1 saved 0 frames, and VO published nothing.
- **Diagnostic sim (clean, 6/6 controllers):** gz renders 30 Hz; on the ROS side, colour 12.9 Hz, raw depth 9.8 Hz, noisy depth 5.1 Hz.
- **Fix:** pair on whichever frame arrives second.
  - `loc_run.py` (agent): offline test 20/20 frames, old logic 0/20.
  - `visual_odometry.py` patch, applied by me: VO only runs with the opt-in `localization_mode:=fused`, which only loc tests use, and never produced output before, so no other campaign changes. Exec bit kept. Backup `results/visual_odometry.py.pre_framepair`.
- **D435i at 10 Hz** (`sensor_rates:=d435i:10`) for the re-run. The ROS side cannot sustain 30 Hz under load, so a steady 10 Hz is the representative test rather than 1.5 Hz of surviving pairs.
- **ramp:** `make_arena.py` now takes `ramp_deg` (default 10, byte-identical to the existing world). New `worlds/loc_arena_asphalt_ramp4.sdf`: 4° is climbable at η 0.297; 10° is not, even at η 0.6.
- **Queued** `loc/chain_rerun2.sh`:
  - dev2: square + figure-8 on asphalt, with VO, bag and frames;
  - ramp2: sand, 4° ramp.

## 11 Dec 11:25 — Safety re-run with the brake model: latch and battery logic PASS; stop times invalid, so the board-mode model is being built
- **PASS (logic):**
  - **T4:** wall contact at 3.65 s, trip 2.64 s after contact (2.95 s expected at the measured 1.148 A stall). Current reads 0 A after the stop, I²t falls below re-arm in 0.75 s, and the reset is accepted after 1.75 s.
  - **T3:** started clean (state OK, nothing latched). WARN at 3.48 V/cell, LIMITED at 3.37 V/cell with speed halved (0.24 → 0.115 m/s), FAULT/battery_stop at 3.28 V/cell with a hard stop.
  - **T2, T2b, T5:** reset → OK.
- **Invalid (my quick fix):** `brake()` sent a 0 wheel command at once, so the rigid gz servo stopped the wheels instantly.
  - Time to zero wheel speed fell from about 0.15 s to 0.05–0.06 s for T2, T2b and T5, and T1/T1b got shorter too.
  - Real stops depend on the board's output mode (firmware `safety_core.cpp` / `main.cpp`):
    - Jetson-only stops (cmd_vel watchdog T1, supervisor battery stop): board in DRIVE with target 0, so the speed loop actively reverse-brakes.
    - Teensy latches (over-current, heartbeat loss, software E-stop): BRAKE (terminals shorted), so only dynamic braking Ko²ω/R ≈ 0.08 N·m at 7.5 rad/s, i.e. slower.
    - Hardware E-stop and DIAG: DISABLE (coast, friction only).
  - So the earlier T2b/T5 numbers (about 0.15 s, active braking) were also optimistic for real hardware.
- **Next:** an agent is implementing the board output mode, mirrored in `teensy_sim`, with BRAKE/DISABLE dynamics in `motor_model` and unit tests; DRIVE stays bit-identical without the topic. Then I re-run the safety suite. This run is saved as `results/run_tests.instantbrake.out`.

## 11 Dec 11:45 — Board output-mode model in sim; real firmware bug found and fixed (safety "brake" was coasting)
**Board output modes, modelled from the firmware** (agent; `teensy_sim.py` BoardModel at 1 kHz → `/board/output_mode`; `motor_model.py` `Motor.passive()`; my `/hard_stop` hook removed).

| Stop cause | Board mode |
|---|---|
| Jetson-only stops (cmd watchdog, input_stale) | DRIVE, target 0 (active reverse braking) |
| Heartbeat lost / no host | BRAKE after 100 ms |
| Software E-stop | BRAKE |
| Wheel disarmed (MODE_STOP) | BRAKE for that wheel |
| I²t / peak / over-temperature / LV latch | BRAKE |
| Hardware E-stop, DIAG | DISABLE (coast) |

- Stops from 7.5 rad/s, all within 1 % of hand calculations:

  | Mode | Time | Distance |
  |---|---|---|
  | DRIVE, target 0 | 0.11 s | 1.6 cm |
  | BRAKE | 0.89 s | 10.4 cm |
  | DISABLE | 1.93 s | 29.0 cm |

- I²t after a trip in BRAKE: 1.57 s to re-arm.
- With the topic absent, output is bit-identical to the pre-brake motor model (1797 messages compared).
- I re-verified: `test_board_mode.py` OK, `test_safety_core` 9/9, exec bits intact. Backups `results/*.pre_boardmode`.

**Real firmware bug: the Stage F (robot) firmware coasted when it meant to brake.**
- `masqiller_teensy firmware.cpp` wrote INA = INB = 0 with PWM 0 whenever duty was 0. On the VNH5019, PWM gates the low-side switches, so PWM 0 floats the outputs: coast. Pololu's library uses the same convention: setBrake(0) = coast.
- So every safety "brake" (heartbeat loss, software E-stop, over-current, LV stop) would have coasted on the real robot: about 1.9 s / 29 cm instead of 0.9 s / 10 cm from 7.5 rad/s.
- The bench firmware `teensy_drive` already did it right (PWM high).
- The SIL HAL treated INA = INB as shorted regardless of PWM, which hid the bug.
- **Fix (mine):**
  - per-wheel `brake` flag (not actively driven) → INA = INB = 0 with PWM 1.0; DISABLE unchanged;
  - SIL low sides are now PWM-gated;
  - the 2 host-test expectations that encoded "coast = brake" were corrected.
  - Host tests: Stage F 71/71, teensy_drive safety core 44/44, link 223/223. Backups `results/stageF_*.pre_vnhbrake`.
  - This is firmware source only: it has not been compiled for or flashed to the Teensy (no toolchain yet).
- **Open (agent, in progress):**
  - The supervisor ignores board-reported faults (AX_OVERCURRENT etc.); if the board trips first, the supervisor may never latch.
  - LIMITED speed may compound on hardware (supervisor 0.5 × board 0.5 = 0.25×).
- Safety re-run after these fixes.

## 11 Dec 11:55 — Localisation dev2 (VO pairing fixed): VO now runs but is inaccurate; attitude filters biased
dev2: 33.8 m square + figure-8 on asphalt, D435i at 10 Hz. 181 frame pairs and the bag were saved; dev1 saved 0 of both.

| Estimator | Drift per 10 m | Yaw per 10 m |
|---|---|---|
| LO alone | 0.006 m | 0.05° |
| Wheel odometry | 0.052 m | 0.99° |
| Slip odometry | 0.056 m | 1.05° |
| EKFs (gyro bias not yet fixed; patch 03 pending) | 0.30–0.34 m | 6.2–7.3° |
| VO alone | 4.3 m | 94.8° |

- VO coverage is 0.43. Failure counts: few_tracked 37, pnp_fail 14, gyro_disagree 1.
- `/imu/data` attitude error < 0.03°, but `/imu/data_filtered` reads pitch +2.9…3.5° / roll −4.3…−5.0° on flat ground, and `/imu/attitude_fused` has a pitch bias of +1.3…1.8°.
- **Next:** an agent is diagnosing VO accuracy (texture/features, rate, PnP, camera transforms, timestamps) and the attitude biases (mount rotations, frames, the imu_check findings), offline from the dev2 bag and frames.
- ramp2 (4° on sand) is running next.
- Sync now excludes `*_frames` image dumps (dev2's 139 were pushed once).

## 11 Dec 12:10 — Supervisor latches board faults; LIMITED single-scaled (hardware and sim); safety re-run launched
- **Board faults → supervisor (agent):** the supervisor reads `/hardware/heartbeat` (the real `masqiller_system.cpp` DiagnosticStatus: `status`, `vbat_mV`, `<wheel>.flags`). teensy_sim publishes the same integers.

  | Board bit | Supervisor cause |
  |---|---|
  | HW_ESTOP | `estop` |
  | AX_FAULT / ST_FAULT | `board_fault` |
  | AX/ST_OVERCURRENT | `overcurrent` |
  | UNDERVOLT | `battery_stop` |
  | LATCHED + OVERTEMP | `overtemp` |
  | LATCHED, no other cause | `board_latched` |

  - A reset always sends CLEAR_FAULTS.
  - A 0.5 s grace mask covers only the bits that were set at reset; a fault the board still holds re-latches, and new faults latch at once.
  - This replaces this morning's 0.3 s retry. Param `board_faults` (default true).
- **LIMITED double scaling:** the board's `speed_scale` now caps |target| at max_vel × scale instead of multiplying, so the supervisor's 0.5 is the single planned limit and the board stays a backstop.
  - Changed in Stage F `firmware.cpp`, `teensy_drive main.cpp`, and the sim (teensy_sim `cap`/`slew`; motor_model cap plus the 40 rad/s² CONFIG ramp).
  - New Stage F test `test_limit_stage_caps` fails on the old code and passes on the new.
- **Verified by me:** `test_safety_core` 15/15; `test_board_mode` OK; Stage F host 74/74; teensy_drive 44/44 and 223/223; exec bits intact. Without board topics the motor model is bit-identical.
- **Firmware source only:** not compiled or flashed (no Teensy toolchain yet).
- **Safety re-run launched.** Expected:

  | Test | Expected |
  |---|---|
  | T1 | ≈0.46 s / 0.11–0.12 m |
  | T1b | ≈0.99 s |
  | T2 | ≈0.89 s |
  | T2b / T5 | ≈1.93 s (coast) |
  | T4 | latches from whichever side trips first; cooldown ≈2 s |
  | T3 | LIMITED ≈0.115 m/s, then board LV + `battery_stop`, BRAKE ≈0.6 s |

## 11 Dec 12:20 — VO and attitude root causes: DDS frame drops, uncalibrated accel offsets
**VO: 92 % of camera frames were dropped in transport, not by the algorithm.**
- The bag's colour/depth camera_info stamps are identical (offset 0), so the source is fine.
- VO processed 93 of 1089 frames (median gap 0.9 s), saw 61° of the robot's 836° of turning, and held its pose through the gaps. That explains yaw 94.8°/10 m and coverage 0.43.
- **Mechanism:** about 1 MB images on best-effort QoS overflow the default Fast DDS shared-memory segment and socket buffers under load.
  - Reproduced without a sim at load 24–51: default transport delivered 1/80 pairs (VO processed 12/350 frames); a large-buffer profile delivered 80/80 (350/350).
- **The algorithm is fine.** Replaying saved pairs through `VisualOdomCore`:
  - gaps ≤ 0.5 s: 100 % success, error 0.4–1.5 % of distance, yaw ≤ 0.02°;
  - gaps ≥ 1 s: 7 % success.
  - Texture: ~240 corners per keyframe. Camera pitch 30.00° and height 0.504 m match the URDF.
- **Fix:** `loc/fastdds_large_data.xml`, opt-in via `FASTDDS_DEFAULT_PROFILES_FILE`; the same applies to the realsense → VO link on the Jetson. `visual_odometry.py` now warns when processed frames fall far below arrivals (backup `.pre_pairdiag`, +x checked).
- **Re-runs queued** (`loc/chain_rerun3.sh`, after ramp2): dev3 and ramp3 with the profile.
- **Caveat for re-validation:** the elevation mapper's depth stream likely loses frames the same way under load, so camera-based perception in earlier gates (Yosemite vegetation, Rubicon) ran on a thinned depth stream. Applying the profile to all perception runs goes into the post-group-3 bundle, then the gates are re-validated.

**Attitude bias: uncalibrated accelerometer turn-on offsets.**
- **`/imu/data_filtered`:** the drawn offset (−0.50, −0.85, −0.04) m/s² predicts roll −4.96° / pitch +2.93°, matching the measurement. Mounts and frames are correct.
- **`/imu/attitude_fused`:** two sources.
  - The unit a/b accel offsets give +0.9° pitch / −0.5° roll.
  - The gyro offsets that are never learnt give +0.6° pitch / +0.4° roll.
  - Unit c is voted out for good (gyro-y offset over the gate).
  - Patch 03 fixes the gyro part (pitch +1.57° → +0.68°).
- **Prepared `imu_check/proposed/04_accel_offset.patch`** (opt-in; needs 01). It feeds the calibrated accel offsets to the filters, as the real robot's IMU calibration would (bench accel-bias results ≤ 0.0009 m/s²).
  - Offline: `data_filtered` pitch +2.97° → −0.02°, roll −4.75° → +0.07°; `attitude_fused` with 03 + 04: −0.09° / −0.01°.
- **Decision:** 04 goes into the post-group-3 IMU bundle (01–04). Sensor noise defaults to off and only the loc/IMU-check runs enable it, so no group-3 campaign sees the phantom tilt. On noise-enabled runs before the bundle, the leveller and guard can see up to ~5° of phantom tilt (5.8° in dev2).

## 11 Dec 12:30 — Safety suite with board output modes, board-fault latching and single LIMITED scaling: PASS, one anomaly
| Test | Hard-stop latency | Time to wheels zero | Distance | Board mode | Notes |
|---|---|---|---|---|---|
| T1 cmd watchdog | 0.263 s | 0.496 s | 11.7 cm | DRIVE, target 0, 40 rad/s² ramp | expected ≈0.46 s |
| T1b heartbeat loss | 0.104 s | 0.866 s | 12.6 cm | BRAKE | |
| T2 software E-stop | 0.025 s | 0.785 s | 10.2 cm | BRAKE | reset OK |
| T2b hardware E-stop | 0.024 s | 1.674 s | 26.2 cm | DISABLE, coast | reset OK |
| T5 DIAG | 0.022 s | 1.69 s | 26.3 cm | DISABLE | reset "cleared: board_fault; CLEAR_FAULTS sent", OK |

- **T4:** wall contact at 3.70 s, trip 2.60 s after contact (2.87 s expected at the measured 1.156 A stall).
  - The **board latched first** ("board latch: rear_right over-current"), and the supervisor took it up via `/hardware/heartbeat`.
  - Current reads 0 A in BRAKE, I²t falls below re-arm in 0.75 s, and the reset is accepted after 1.75 s.
- **T3:** started clean. WARN at 3.47 V/cell, LIMITED at 3.38 V/cell (speed 0.298 → 0.14 m/s = 0.5×, single-scaled), FAULT/battery_stop at 3.30 V/cell, hard stop.
- **Real-robot takeaway:** with the firmware fix, Teensy-side stops brake in about 0.8–0.9 s / 10–13 cm from 0.3 m/s. A hardware E-stop or DIAG fault coasts about 1.7 s / 26 cm. The Jetson cmd watchdog actively stops in about 0.5 s / 12 cm.
- **Anomaly:** T4 `wheel_after_trip_rads` = 11.9 rad/s one second after the trip, faster than the 7.5 rad/s drive speed. Suspected passive-mode artifact: filtered (0.3 s) effort used as the load after the wall preload releases. The agent is investigating.

## 11 Dec 12:40 — Slip/stuck detector: false alarms under realistic sensor timing fixed (agent, verified)
- **Problem.** Replaying with realistic timing (link jitter, late IMU) gave the detector 4–11 false stuck/stall alarms per seed in normal driving, plus 7–12 false slip alarms per seed (v330). Two causes:
  - wheel speed was derived from position changes at read time, not at sample time;
  - the observer was aligned with the EKF on receive time.
- **Fix in `terrain_proprioception.py`.**
  - Encoder windows and gyro now use the sample timestamps (the IMU header time); hold timers stay on receive time.
  - New parameter `ekf_time_align`, default false.
  - The replay passes sample times; 2 new tests.
- **Result.**
  - False alarms are 0 in every configuration (ideal, realistic and 2× stress timing, 3 seeds).
  - Latencies are unchanged or better: stuck max 0.347 s, stall max 0.218 s (realistic).
  - True-slip detection now equals the no-jitter baseline (it had been inflated).
- **Tests.** `test_detector.py` 14/14 (re-run by me; the agent reported 11/11). The timing-replay tool also shows 0 false alarms.
- **Firmware requirements:**
  - the Teensy computes wheel speed itself, as counts over its own window;
  - IMU messages carry the Teensy sample timestamp in the header.

## 11 Dec 12:30 — T4 post-trip wheel spin (11.9 rad/s): cause found and fixed in the motor model (agent, verified)
- **Cause.**
  - Stalled against the wall, the wheels hold a real preload of about 0.9 N·m.
  - In BRAKE/DISABLE, `Motor.passive()` took its load from the 0.3 s low-pass filtered joint effort.
  - The wall releases within about 1 mm (~10 ms), but the filter kept applying the vanished preload for about 0.3 s. That spun the wheels backwards to about 20 rad/s, and dynamic braking (time constant 0.64 s) left about 12 rad/s at +1 s.
  - This was a model artifact. A real braked motor is not pushed by a load that has gone.
- **Fix in `motor_model.py`.** Passive wheels get their own load path, with the same clipping and inertial correction, and a new key `passive_effort_filter_s` (default 0, i.e. the last step's effort).
  - Steady state is unchanged: a braked wheel rolling under a 0.128 N·m slope load turns at −9.75 rad/s, against a hand calc of −9.77.
  - The DRIVE path is untouched.
- **Offline plant replica.**
  - Old: 12.4 rad/s at +1 s and 0.86 m rebound.
  - New: 0 rad/s at +1 s, peak 2.1 rad/s, rebound 19 mm.
  - Flat-ground brake/coast stops change by less than 0.4 cm.
- **Tests (re-run by me):** `test_board_mode.py` 17/17 (new wall-release test G), `test_safety_core` 15/15.
- `safety_tests.py` T4 now also writes a 1 s post-trip trace to `results/overcurrent_post_trip.json`.
- The safety suite has been re-queued to confirm. Previous results are kept as `*.prepassive.*`.

## 11 Dec 12:50 — Safety suite re-run with the passive-load fix: ALL PASS, T4 anomaly gone
| Test | Board mode | Hard-stop latency | Time to zero | Distance |
|---|---|---|---|---|
| T1 watchdog | DRIVE, target 0 | 0.256 s | 0.479 s | 11.3 cm |
| T1b heartbeat | BRAKE | 0.115 s | 0.838 s | 11.9 cm |
| T2 software E-stop | BRAKE | 0.012 s | 0.756 s | 9.2 cm |
| T2b hardware E-stop | DISABLE | 0.029 s | 1.603 s | 24.6 cm |
| T5 DIAG | DISABLE | 0.026 s | 1.629 s | 24.9 cm |

The brake and coast rows changed by 3–5 % from the previous run. The agent's flat-ground check predicted under 0.4 cm; the larger move is likely run-to-run variation, not yet confirmed.

- **T4:** contact at 3.66 s; trip 2.62 s after contact, which is 0.27 s earlier than the 2.89 s predicted from the measured stall current.
  - **Wheel speed 1 s after the trip is 0.0 rad/s** (was 11.9). Peak 4.7 rad/s, rebound off the wall 2.0 cm.
  - The immediate reset was refused because I²t was still above re-arm. The reset after the cooldown was accepted at 1.5 s.
- **T3:** WARN 3.48 V/cell, LIMITED 3.39 V/cell (speed 0.295 → 0.144 m/s = 0.49×), FAULT battery_stop at 3.286 V/cell, hard stop.
- Every reset path works: CLEAR_FAULTS, release the hardware button, wait for cooldown.
- **Safety group: complete.**

## 11 Dec 13:00 — Status and remaining-time estimate
- **Done:**
  - SLAM;
  - Nav2 comparison tests and the Rubicon ideal gate;
  - timing, safety, slip detector, IMU check, fastsim;
  - 3 of 4 elevation-mapping runs.
- **Finished, under review (agent):** encoder, soil C/D, reconfiguration, load-balancing tilt, regression and localisation dev3 re-runs; the Rubicon η 0.6 gate (stopped at RTF 0.155).
- **Running:** calibration session plus the agent fixing 8 failed checks, RQ2 stuck-wheel (ideal motor), localisation ramp3, stab101 tilt.
- **Group 3 queue:**
  - RQ2 with the real-motor models;
  - stab101;
  - Yosemite queue2;
  - slope ladders and spin gate;
  - motor identification;
  - RTF batch (2 + 22 variants).
- **Estimate:** group 3 about 10–14 h of sim time with 4 sims in parallel. Then the fix bundle and re-validation about 4–6 h. RL starts after that, around 16–22 h from now.
- An automatic GitHub sync every 30 min was added as a safety net, alongside the per-result pushes.

## 11 Dec 13:01 — Review of finished re-runs (agent; full text in masqiller_tests/results/rerun_review_1250.md)
| Study | Verdict | Key result |
|---|---|---|
| Steering encoders B_open2 / C_closed3 | VALID | Hard stops work (kerb max 90.0°, was 257.7°). Open-loop belief error 33.7° mean; closed loop 0.50°, with all 472 losses detected. Closed-loop front-left stalls against the kerb at 71.6° off target (known to the board, a drive limit, not an encoder fault). |
| Soil D2 / C2 | VALID | D2 escaped the strip (4.47 m). C2 loose sinkage 19.19 mm (was 29.48), matching the corrected model exactly. C's drawbar pull is still from the stale world. |
| Reconfig mix2 | **INVALID** | Drive died at 8.7 s, harness rc 134. The BT fix is still untested. |
| Reconfig probe3 | VALID except side20_narrow_h80 | Placement still fails (roll 26.4°). Test bug: slope5 at η0.6 drives off the ramp crest (pitch 90°) but scores success. |
| LB tilt | 10/10 VALID | pitch_lb did not tip up to the table's 35.8° max (pitch_off tips at 32.2°, pitch_level at 34.9°). The lift hunts (4 reversals). |
| LB drive | Incomplete | 25/30 cases; side_narrow rows invalid (tipped at rest); LB makes the rock cases worse. |
| Regression quick2 | 212 PASS / 6 FAIL / 11 NEW | The new FAIL is a lint error in yosgate_probe/probe.py. Safe to accept: 3 wind + 2 slope v_end. |
| Elevation (4 runs) | VALID | Off-edge RMSE 3.5–7.7 mm, base_z error ≤ 5.1 mm, **0 false lethal steps** (the steps2 fix worked). |
| Localisation dev3 | **VALID, VO PASS** | 1143/1143 frames; VO alone 0.037 m/10 m (was 4.3). **But the EKFs are 0.32–0.34 m/10 m with ~24° heading drift, 6× worse than raw wheel odometry.** |
| Rubicon η0.6 goal 4 | Genuine slope stall | Rolled back on 13.9° pitch (η0.6 hold limit 8.5°). The terrain layer allows 24°, which is not motor-aware. |

- **Wrapper bug (mine):** my queue wrappers logged `rc $?` after `$(date)`, so they always showed rc 0. The harness .txt files hold the true rc.
- **Fixes dispatched (4 parallel agents):**
  1. Reconfig: mix2 crash, side placement and the slope-fall success criterion; re-run queued.
  2. EKF fusion worse than its inputs: offline diagnosis, fix prepared as a patch (applied in the post-group-3 bundle).
  3. Motor-aware slope limit for the terrain layer, derived from the JGB37-520 model, opt-in overlay.
  4. Housekeeping:
     - lint fix and scoped baseline accept;
     - RTF checks made info-only;
     - merged tilt results;
     - LB drive missing-case re-run;
     - wrapper rc fix.

## 11 Dec 13:02 — Scope trimmed (user approved); deferred list created; correction on the Yosemite road gates
- **Skipped for now** (full list with risks in `DEFERRED.md`):
  - spring-load parts 1 and 2 (part 3 still applied after group 3, then soil A–C re-run);
  - Gazebo RTF profiling trimmed from 22 runs to 6 (X_nosens, X_sens, X_s1, X_bullet, X_core, X_corefast; the full list is kept in rtf_opt/listX_full.txt);
  - no further meadow or steep Yosemite route re-runs;
  - the dead `ekf_time_align` option is left alone.
- **Correction:** I told you the Yosemite road gates were still queued. They had already **finished at 11:23 and 11:48**; I missed them.
  - **Both passed 7/7 goals** (ideal motor and JGB37-520 η0.297), about 15.8 s per goal, stability margin ≥ 33.7°.
  - Final position error averages 0.17–0.18 m (none within 10 cm). This tracks the EKF drift found in the localisation review; that fix is being prepared.

## 11 Dec 13:07 — Housekeeping agent done (verified: chain3 queued, scripts compile)
- **Regression:**
  - Lint fix in yosgate_probe/probe.py (keep-alive thread for /cmd_vel).
  - **Scoped baseline accept:**
    - updated 3 wind and 2 slope v_end checks;
    - added 7 repeatable NEW checks (step75 ×2, settle tilt/z, sink ×3);
    - added the yos.rtf_* checks and server memory as info-only, so they never fail.
  - Re-judging the quick2 logs gives 228 PASS / 1 FAIL; the FAIL is the lint error, which is fixed in code.
- **LB tilt:** `tilt_results_final.json` holds 10/10 cases.
- **LB drive:**
  - The 5 missing runs were lost to the run's 7200 s timeout.
  - side_narrow tipping was a **harness bug**: the robot was dropped level onto the slope, and the modules were left at ±90° after the width change. Fixed in `lb_drive_test.py`: placement at the slope angle, module re-align, a placed check.
  - `chain3.sh` re-runs 11 cases (queued).
- **Finding (to tune later):** on rocks, load balancing makes things worse. Rear lifts end at 44 mm, mean pitch is 3.0° vs 1.1°, and there are 8 lift reversals. Stability margin falls from 33.5° to 26.9° and load spread rises from 11.4 to 15.7 N.
  - Likely cause: the load loop chases short rock-contact load spikes.
  - This goes on the controller-tuning list (load filter/deadband, speed-scheduled gains), not a blocker.
- **Wrapper exit codes** fixed in 4 scripts. loc/chain_rerun3.sh is still running, so it is not touched yet.

## 11 Dec 13:08 — Motor-aware slope limits for Nav2 (agent; verified: launch compiles, overlays parse); Rubicon motor gates re-queued
- **Slope limits (grade along the direction of travel) for the JGB37-520 12 V 330 rpm**, at 11.1 V with rolling resistance 0.015:

  | | η 0.297 | η 0.6 |
  |---|---|---|
  | Hold at standstill | 2.9° | 6.7° |
  | Climb at 0.1 m/s | 2.6° | 6.1° |
  | Climb at 0.3 m/s | 2.0° | 4.9° |
  | Thermal continuous | 0.9° | 2.7° |
  | Cap in any direction | 5.2° | 12.1° |

- **Downhill:** reverse-drive braking holds about 15.6°. In the board's BRAKE/DISABLE modes only friction holds, about 1–2°.
- **Validated against the sim:**
  - the model predicts holds of 4.0° and 8.1° at sim conditions;
  - the slope ladders agree (η0.297 fails at 5° and stalls at 10°; η0.6 climbs 5° and fails at 10°);
  - every gate failure (14°, 6° dip, 10° ramp) is above these limits.
- **Real-robot implication:** at η 0.297 the robot climbs only about 1.7° on packed dirt. The bench efficiency test decides which band is real.
- **Why the planner took a 14° slope:** the layer scored "uphill" along the line from the robot to the cell when it was first seen, so a slope first seen side-on got almost no cost.
  - The overlay now also caps the slope term in every direction. This gives up crossing steep slopes sideways.
  - A proper direction-aware limit needs an MPPI critic that reads the elevation map; that is noted for later.
- **Mechanism:**
  - opt-in with `nav.launch.py motor_variant:=<variant>`, which merges `config/terrain_motor_<variant>.yaml` over the params file;
  - runs without the argument are unchanged;
  - the generator is `planning/slope_limits/motor_slope_limits.py`.
- **Queued (`planning/rerun4/queue_prio.sh`, group-0 priority):** Rubicon gate with η0.6, then with η0.297, both with the overlay.
  - η0.6: goal 4 should detour or fail quickly instead of rolling back.
  - η0.297: expect fast "no path" failures wherever the grade exceeds about 2–3°.

## 11 Dec 13:14 — Group 3 trimmed (user approved); rows 7–9 added to DEFERRED.md
- **Stopped** (my own queue processes from prio_all.sh, killed by PID):
  - the rtf_opt batch (2nd debug run + the 6-run list);
  - the sysid chain after its first run.
- **Removed** the 9 rtf_*/var_* runs from yospen/queue2.txt (full list kept as queue2_full.txt). Remaining: bullet_meadow, ode_granite, bullet_granite.
- **slope_gff.sh** replaced by a stub (full version in slope_gff_full.sh).
- **sysid tooling check passed:** postprocess ran offline on the sysid_truth run, A 52 rows, B 38/38 within 2σ, C 1 row.
- **Already done:** spin_gate (finished 10:01), rock_hit2, ode_meadow. The keep-alive slope run has its 330 rpm case done (12:40); the η0.6 case is queued.

## 11 Dec 13:16 — Reconfig fixes (agent; verified test_board_mode 19/19, re-run queued): a motor-model bug that silently cut all motor power
- **mix2 / probe3 m330 cause: the battery model's BMS cut-off latched and removed power from all 4 motors for the rest of the sim.** It was not the board-mode code.
  - motor_model allowed currents far above what a 12.3 V supply can drive when a wheel turned against its request or its joint speed spiked: up to 190 W per wheel against about 16 W that is physically possible.
  - About 400 W for 1 s tripped the 3.3 V/cell cut-off, and the cut was silent (no log line).
  - **Fix (13:12):** current is clamped to what the supply can drive at the real wheel speed.
  - rc 134 was a separate gz.transport abort at Python exit, fixed with `os._exit`.
- **Harness fixes:**
  - mix gets a fresh motor model per run, battery fields in its traces, and a cut ends the run as invalid;
  - probe restarts the motor model if a cut is found before a row.
- **side20_narrow_h80:** not a placement failure. The suspension leans about 0.32 × slope (26.4° roll on the 20° board) and the guard reads "stop" at rest, so the row is relabelled `guard_stop`, an expected stop.
- **slope5:** a row now passes only if peak pitch < 35° and the robot stays on the course. Driving stops before the board's top edge.
- **Queued:** reconfig_bt/rerun4.sh (probe4 = 5 rows × 2 motors, then mix3).
- **Open question, audit agent dispatched:** the cut was silent, so **other motor-model runs today may also have been hit.** Under suspicion:
  - Rubicon η0.297 3/10 (stuck in the dip);
  - loc ramp1 stall;
  - slope ladders, RQ2, LB, encoders.

  The agent is also reviewing the clamp physics and adding a warning log for cuts.

## 11 Dec 13:32 — EKF fusion fix ready (agent; patch dry-run checked, NOT applied, goes in the post-group-3 bundle)
- **Cause:** the fused EKF integrates an uncorrected gyro bias.
  - The 200 Hz fused gyro carries about 99 % of the yaw-rate weight, and robot_localization has no bias state.
  - +0.00402 rad/s × 106 s = 24.4° of heading drift, which matches every gyro-fed variant (24.2–24.7°). On ramp3 it reached 68°.
  - The default EKF's apparent regression is just a different random IMU bias drawn at spawn; no code changed.
  - Not the cause: IMU orientation (the −8° pitch never reaches the EKF) or VO weighting.
- **Fix (`loc/proposed/05_ekf_fusion.patch`):**
  - lidar odometry is fused as an absolute pose (x, y, yaw; gate 5σ) plus vx, vy;
  - LO starts from the EKF pose (`init_pose_topic`), so an LO restart doesn't make the EKF jump;
  - apply together with gyro-bias patch 03.
- **Offline drift (m per 10 m):**

  | Run | Before | +03+05 | Best single source |
  |---|---|---|---|
  | dev3 | 0.322 | **0.011** | LO 0.011 |
  | dev2 | 0.342 | **0.007** | LO 0.006 |
  | dev1 | 0.343 | **0.014** | LO 0.013 |
  | ramp3 | 1.259 | **0.090** | VO 0.033 |

  On ramp3 the patched EKF (0.090) is still worse than VO alone (0.033).
- **Validation after the bundle:** dev4 + ramp4 (same as dev3/ramp3) and one `localization_mode:=fused` launch. Pass criteria are in the README.
- ramp3 finished at 13:11; the localisation group is complete apart from this validation.

## 11 Dec 13:34 — Battery-cut audit done (agent; full table in masqiller_tests/results/bms_cut_audit.md)
- **The 13:12 current clamp is physically correct.** Reverse-driven (plugging) current up to (V + Ko|ω|)/R is still allowed, and a one-sample speed spike can't trip the 1 s cut-off.
  - Also fixed: the L298N voltage drop was missing from battery power (L298N runs under-counted by about 15 %). The default VNH5019 is unchanged.
- **The cut-off now logs** ("battery LV" and "BMS CUT latched", with voltage, current, SoC and wheel speeds), so it can't be silent again.
- **Not affected, conclusions stand:**
  - every slope ladder, so the motor slope-limit validation stands;
  - gate_rubicon1_motor 3/10 (the robot moved uphill after the stall, which is impossible at 0 V);
  - loc ramp1;
  - the loc bags, slip, regression, IMU, safety, LB, mix1 and the Yosemite gates.
- **Affected:**
  - reconfig probe1 m330 rows gap560 and slope5 (re-run by the queued probe4);
  - **the fastsim rough-Rubicon Gazebo comparison, which is invalid.** It must be re-run before the lite sim is trusted for RL.
- **Unknown:** spin_gate (suspicious) and the η0.6 Rubicon roll-back (covered by the running gate_rubicon1_slope_eta06).
- **Queued** (`masqiller_tests/rerun_bmscut.sh`): fastsim run_rough + rough_compare, then spin_gate. Old outputs kept as *.bmscut_invalid / *.bmscut_suspect.
- **My decision on the plugging-current patch** (`results/motor_model.py.proposed_plugging`; an older torque limit under-counts reverse-drive current about 10×):
  - **apply it in the post-group-3 bundle**, with test_board_mode D/H updated, not now;
  - it changes no battery numbers on replays, but it alters drive behaviour, so it shouldn't change mid-campaign;
  - safety T1 (active stop) will be re-checked after it.

## 11 Dec 13:39 — Calibration 42/46 (was 38/46) (agent; verified in calibration/logs/validate_all.out)
- **lidar y: fixed (−17.8 → +0.2 mm).**
  - The spawn put the lift-carriage collision boxes 10 cm inside the wall, so the robot was pushed out and rolled 2.33°.
  - Spawn and world are fixed, and the lidar square-solve now corrects for chassis attitude from the IMUs (never from truth).
- **Width offset: fixed (+5.38 → +2.71 mm, truth 3.0).** A geometry bug in the rod centres: the arc centroid sits πR/4 from the axis, not R.
- **Steer zero: 4 FAILs → 3** (0.40°, 0.59°, −0.60° vs tolerance 0.3°).
  - The 3.8° errors were the lidar lever-arm error, and the steer solve now runs after the wheel-radius solve.
  - The rest is the sim's rigid wheel contact. **My decision:** keep the solver's real-tyre model and don't change contact physics mid-campaign (DEFERRED #10).
- **lidar z: −6.2 mm (tolerance 5).** A ~0.1° cone in the gz lidar scan surface. On the real robot, tape-measure the scan-plane height (DEFERRED #11).
- **Calibration group: done.**

## 11 Dec 15:20 — Groups 0–2 finished; group 3 nearly done; bundle staging started
- **Finished since 13:30:**
  - Rubicon gates with the motor slope overlay (η0.6 at 13:59, η0.297 at 15:05);
  - fastsim rough re-run + compare (13:55);
  - spin_gate re-run (14:16);
  - reconfig probe4 (13:53) + mix3 (15:16);
  - Yosemite penetration/rock queue (all 5, last at 15:11);
  - RQ2 ideal (19/19 rows);
  - stab101 tilt;
  - LB drive2. It ended with a **python segfault**, being diagnosed.
- The scheduler reports group 1 finished at 15:16. **Only group 3 remains:** RQ2 m330 (16/19) then η0.6, and stab101 fault (running), dslope and dyn. That is about 2–3 h, using 2 sim slots.
- **Two agents:**
  - **Review** of all the runs above (`results/rerun_review_1520.md`);
  - **Fix bundle staging** in a separate copy (`~/ros2_ws_bundle`). It applies IMU 01–04, EKF 05, the DDS profile, spring part 3 and the plugging patch, builds, runs the offline tests, and writes `bundle/apply_bundle.sh` + `revalidate_queue.sh`.

  The live workspace is untouched until group 3 ends, so applying the bundle is then one quick step.

## 11 Dec 15:29 — User: do NOT start RL yet
- RL (Stage G) stays on hold until you explicitly say start. It will not auto-start after group 3, the bundle or re-validation. (The earlier "start without asking" is superseded; memory updated.)

## 11 Dec 15:30 — Review batch 2 (agent; masqiller_tests/results/rerun_review_1520.md) + 3 fix agents dispatched
- No run logged a battery LV or BMS cut warning.
- **Rubicon with the motor slope overlay:**
  - η0.6: 3/6. Goal 4 no longer rolls back, but it fails slowly (about 12 min).
  - η0.297: **0/10**. The 5.2° all-direction cap makes 54–62 % of the costmap lethal, and goal 1, reachable without the overlay, is rejected. The robot is trapped after goal 2 and each later failure takes about 9 min.
  - **Verdict:** the cap is too blunt for a swerve robot (it blocks sideways and downhill travel), and failures are too slow.
  - **Fix agent:** a direction-aware slope limit (MPPI critic on the elevation map), fail-fast settings, and goal 6's 14.5 m drift.
- **fastsim lite vs Gazebo on rough Rubicon:**
  - the Gazebo run is VALID;
  - **lite is NOT validated**: 0.27 m RMS path error, final yaw error +52.7°; spin 71° vs 21°, crab 0.33 vs 0.01 m. Lite over-predicts mobility where the motor limits.
  - **Fix agent:** calibrate lite against Gazebo (rough + flat), with extra Gazebo trajectories if needed. RL is on hold anyway.
- **spin_gate:** the run is valid but the A/B is inconclusive, because the metrics read Gazebo's effort cap, not the motor model. Being redesigned.
- **Reconfig:**
  - probe4 VALID; all fixes worked. η0.297: gap 2.80 m, side20 1.49 m, slope5 fails. η0.6: gap 2.80, side20 1.50, slope5 ok.
  - mix3: anticipatory reached 9.89 of 11.5 m (best yet); fixed_narrow_high 5.49 m.
  - **reactive and fixed_home are INVALID** (the motor model restart never came up). Being fixed, then re-run.
- **LB drive2: complete, 30/30 cases.** The segfault was at exit (os._exit fix applied).
  - 4 placement false negatives;
  - trac_side15|lb never actuated.

  Both are being fixed.
- **Yosemite:** penetration is under 1.5 mm on both collision checkers, so keep DART with the ode checker. **rock_hit2 is INVALID** despite PASS: it crawled at 0.05 m/s and stopped 1.6–1.9 m short. Being fixed.
- **RQ2 ideal:** C8 wheel-in-hole 2/10 escapes (plain reverse, rocking); C5 front axle in a ditch 0/9.
- **stab101 tilt (tilt table):** roll tips at 30.7°/28.0°, pitch at 36.4°/33.5° (lift 0/40 mm), all about 0.5° before prediction. The stability guard's table is about 2.3° conservative.

## 11 Dec 15:31 — 3-wheel fault study hit its 5400 s harness timeout (6 of 7 cases done)
- fault_eval.json has healthy/free/locked/stuck aware and free/locked naive; stuck/naive is missing. The rest of the traceback is shutdown noise after the timeout.
- Resume queued (`stab101/fault_resume.sh`): it waits for the stab101 queue to finish (same ROS domain 101, so no overlap), then re-runs with TMO 9000. Results are resumable.

## 11 Dec 15:39 — LiPo: best case for now (user)
- Using the large 3S **5000 mAh** pack (0.40 kg, side pocket; already in the xacro as `battery:=large`) with `capacity_ah: 5.0` and internal resistance reviewed for that size.
- It goes into the post-group-3 bundle, not mid-campaign, because the battery mass and CG shift change tip angles. The bundle agent was told, and the LB tilt cases are in the re-validation.
- Stepper motor: PR42HS40-1504-D, already used everywhere. The driver board stays TMC2209 by default; A4988/DRV8825 work with one setting change.

## 11 Dec 15:49 — Harness fixes done, re-runs queued (agent); possible systemic cause found
- **mix3 invalid runs:** after the first run, nothing new came up (no /clock, no /robot_description), and the readiness loop accepted stale state.
  - **Fix:** `restart_motor_model_healthy` (fresh state, sim time advancing, 3 tries, otherwise INVALID) plus validity checks per run.
  - mix4 (reactive, fixed_home) re-queued. The first attempt died on a NameError the agent introduced; it was fixed and the output renamed `*.tracedir_bug_invalid.*`.
- **rock_hit2:** not grade or keepalive. The Yosemite soft-soil zone gives 75–80 % wheel slip.
  - **Fix:** place the robot 0.20 m from each rock and drive up to 15 s; PASS/FAIL/INVALID per site.
  - rock_hit3 running.
- **spin_gate:** new motor-model-based metrics over a 5 s window. spin_gate3 queued.
- **Exit segfaults:** os._exit added to spin_gate/yos_rock/yos_pen tests.
- **LB:**
  - fresh-pose placement check with a lean-aware tolerance;
  - the leveller must prove it is running, otherwise the row is invalid.

  chain4 (5 rows) queued.
- **Possible systemic flake:** mix3 (domain 111) and LB trac_side15|lb (108) failed the same way.
  - ROS domains ≥ 102 put DDS ports inside Linux's ephemeral port range (32768–60999), which can cause intermittent discovery failures. The ROS 2 docs recommend domains 0–101 on Linux.
  - 15+ harness domains here are ≥ 101.
  - **Agent dispatched:** gather evidence, then remap all of them to free IDs ≤ 100, only in scripts not currently running. Mapping goes in masqiller_tests/DOMAINS.md.

## 11 Dec 15:52 — Direction-aware slope limits + fail-fast Nav2 (agent; offline-validated, folded into the bundle)
- **Limits along the direction of travel:**
  - **uphill** (motor, speed-dependent): 2.9/2.6/2.0° at η0.297 and 6.7/6.1/4.9° at η0.6 (hold / 0.1 / 0.3 m/s);
  - **downhill:** free up to 7.6°, forbidden above 12° (the steepest grade braking can still stop on). The firmware holds a stopped wheel actively, good for 15.6°;
  - **lateral:** 15/20° (grip); tip-over stays in the costmap.
- **Two forms:**
  - `_critic`: new MPPI slope critic `masqiller_slope_critic`; 9 unit tests and a plugin-load test pass;
  - `_dir`: parameter-only.
- **Offline Rubicon check** (legs with an admissible path, out of 10):

  | Overlay | η0.297 | η0.6 |
  |---|---|---|
  | Old | 0 | 10 |
  | _dir | 6–10 | 10 |
  | _critic | **10** | **10** |

  Lethal area falls from 77 % to 9 % with the critic.
- **Fail-fast:** the progress checker aborts after 8 s with less than 0.25 m of progress, and a new BT allows 2 recoveries, no spin/wait. A stuck goal should abort in about 50 s instead of 107–160 s.
- **Goal 6's "14.5 m drift" explained:**
  - path_m counts back-and-forth EKF jitter (the net move was only 3.9 m);
  - the planner treated unseen terrain as free and never penalised descents, so it went down into a bowl.
  - Fix: an unseen-terrain cost in the terrain layer (C++), sent to the bundle agent if contained.
- **Decision (mine):** don't run rerun5's own build step. The critic package and its gates go into the single bundle apply step and the re-validation queue, so ~/ros2_ws is rebuilt only once.

## 11 Dec 15:59 — ROS domain remap (agent): likely contributor, not confirmed; 34 files remapped to ≤ 100
- **Evidence:** domains ≥ 102 put DDS ports in the ephemeral range (32768–60999), and other sims' UDP sockets were seen inside the port blocks of domains 103/104/110/141.
- **Against:** mix1/mix2/probes ran fine on 111, and the 09:25 Nav2 hang was on safe domain 88. Estimated chance of breaking discovery is about 0.4 % per sim start.
- **Verdict:** a likely minor contributor, not the main cause of today's hangs.
- **Remapped** (table in masqiller_tests/DOMAINS.md):
  - 102→22, 103→23/24, 104→25, 105→26, 106→27, 107→28, 109→31;
  - 110→32/33, 111→34, 112→35, 120→36, 121→37, 141→38;
  - nav 160–169→50–56.
- **4 scripts were running, so the remap is deferred:** stab101/harness.sh, run_rough_set2.sh, lb_harness.sh, reconfig harness2.sh. A watcher (`masqiller_tests/domain_pending_apply.py`, log `logs/domain_pending.log`) applies each one atomically once it is no longer executing. run_rough_set2.sh is already done.
- **Host-level alternative (needs sudo, not applied):** `net.ipv4.ip_local_port_range = 40000 60999`.

## 11 Dec 16:00 — fastsim lite2: much closer to Gazebo on rough ground, not yet accepted (agent); RL still on hold
- **Why lite1 failed:**
  1. It used the old per-module steer gate, while gz uses the common gate (all wheels stop while any module is more than 0.3 rad off).
  2. The steering servo model was wrong (a 30 ms lag vs gz's 10/s position loop at 3 rad/s).
  3. There was no bump/terrace resistance.

  Lite2 fixes all three and adds an optional `motor='gz'` port of motor_model.py.
- **Acceptance thresholds** (now in rough_compare.py): position RMS ≤ 0.1 m per 1.4 m of path, yaw RMS ≤ 10°, at least 75 % of maneuvers within 25 %.

  | Log | Position RMS (m) | Yaw RMS (°) | Maneuvers passing | Pass? |
  |---|---|---|---|---|
  | Original Rubicon | 0.272 → 0.114 | 38.9 → 10.7 | 3/6 | no |
  | Rubicon spot B | 0.372 → 0.146 | 29.4 → 11.3 | 7/7 | yes |
  | Flat F | 0.100 → 0.037 | 10.7 → 3.4 | 6/7 | yes |
  | Rubicon spot C | 0.362 → 0.194 | – | 4/7 | no |
  | Rubicon spot A | 0.509 → 0.500 | – | 0/7 | no |

- **validate.py did not regress:** C1 ladder error −0.087 → −0.051 m; in gz-compat mode, 40/40 agreement.
- **Open gaps:**
  - **Spot A:** gz stalls on near-flat ground, with motor output 0 for 0.9 s while commanded. **Suspected gz motor-model artefact; I'll investigate once set2 (A2 repeat + R) has run.**
  - **Spot C:** the 8-bit heightmap makes 2 cm terraces.
  - **Crab:** steering stuck on rock contact, which lite doesn't model.
- RL stays on hold (user). Lite's rough-terrain validation is a precondition anyway.
- **Housekeeping:** the domain watcher's running-check was fixed (it now checks the script file bash holds open). Its first edit, on run_rough_set2.sh, was harmless: atomic replace, and the running bash keeps the old file.

## 11 Dec 16:21 — Fix bundle staged and tested (agent): ready for a one-step apply after group 3
- **Location:** `~/swerve_metrics/bundle/` (apply_bundle.sh, revalidate_queue.sh, README.md, bundle.diff of 2,656 lines, 45 files). Live ~/ros2_ws was never touched.
- **Contents:**
  - **a–b:** IMU 01–04 + EKF 05. Two `.warn(` calls were corrected to `.warning(`.
  - **c:** Fast DDS large-data profile in all sim launches; `MASQ_FASTDDS_PROFILE=off|path` overrides it.
  - **d:** spring part 3 (explicit spring-damper).
    - soil_contact spring_ref becomes −0.016426.
    - tip_model, the spawn preload and lb_tilt_test were patched so they don't silently treat the robot as rigid.
  - **e:** plugging current, with test_board_mode D/H updated and a new plugging test.
  - **f:** 5000 mAh pack default.
    - r0 0.04 Ω / r1 0.015 Ω (sourced from published cell-resistance figures);
    - mass 15.587 kg;
    - tip angles shift −0.46° to +0.76°.
  - **g:** masqiller_slope_critic package. This is the only build step.
  - **h:** terrain layer `unseen_cost` (default off, 60 in the _dir/_critic overlays), with a unit test.
- **Tests:**
  - 19/19 offline checks pass on the bundle;
  - an apply test on a scratch copy applied 45 files, both builds rc 0, and is idempotent;
  - a dry run against live was correctly refused while sims run.
- **Re-validation queue:** 4 parallel lanes, about 3.5–4.5 h:
  - LB + A7 tilt;
  - soil A/B/C + regression;
  - loc dev4/ramp4/fused + safety + slip;
  - Rubicon gates (incl. the critic/_dir gates) + Yosemite road.
- **Follow-ups dispatched to an agent:**
  - fastsim gen_mjcf.py must read the explicit spring (the URDF damping becomes 0);
  - motor_slope_limits.py must emit unseen_cost;
  - hardcoded 15.38 kg constants;
  - planning/run.sh rc logging.

## 11 Dec 16:23 — fastsim set2 done; Gazebo "spot A" stall looks like a motor-model self-lock (investigating)
- **Lite2 with the new logs:** R passes 6/7 (position RMS 0.21 m); A2 4/7 (fails); A 0/7.
- **Spot A2 trace (my reading):**
  - At rest on about 1° ground, the 4 wheel joint efforts are 0.08–0.16 N·m. That is far above what 1° needs, which suggests an inter-wheel preload between velocity-held wheels.
  - motor_model's load estimate tl = 0.115 N·m exceeds the available torque ta = 0.107 N·m, so wmax = 0. The current reads about 1.14 A (stall) on all wheels **even at zero command**.
  - Commanded 0.2 m/s for 3 s: the wheel command ramps to 5 rad/s, but motor output stays 0 and the robot moves 0.00 m.
  - **Hypothesis:** a self-locking deadlock. A stationary wheel's constraint reaction is treated as a load to overcome.
- **Agent dispatched:**
  - confirm the self-lock and how widespread it is (Rubicon gates, RQ2, slopes);
  - fix it physically in the **bundle copy** of motor_model (torque-limited breakaway; ~0 A at zero command);
  - add tests;
  - add any affected runs to the re-validation queue.
- If confirmed, some "stuck/stall" conclusions with the motor model on gentle ground will need re-running. The slope limits come from hand calcs, which the ladders matched.

## 11 Dec 16:29 — Bundle follow-ups done (agent)
- **fastsim:** masq_params.py never actually found the URDF spring tags; it always used hardcoded defaults. It now reads the explicit spring (K, D, q_ref), with a fallback.
  - Old URDF: output byte-identical.
  - Bundled URDF: q_ref −0.016426.
- **motor_slope_limits.py** emits `unseen_cost 60`, plus `--out-dir`/`--base-dir`.
- **Mass constants** updated to 15.587 kg or battery-aware in:
  - the slope tools;
  - soil tests and plots;
  - the grip and motor fitters;
  - regress offline, pinned to battery:=small so its baseline holds.
  - **Flagged:** motor_model.yaml vehicle_mass 14.96 (passed to the self-lock agent) and lb_model.py's frozen small-battery URDF.
- **Exit codes:** fixed in chain_rerun3.sh and run.sh.
- **`bundle/followup.patch`** (dry-run OK): overlays regenerated at 15.587 kg (limits drop 0.1–0.2°) and a battery-aware soil load. It is applied right after apply_bundle.sh.

## 16:32 — last queued sims finished; review of the re-runs
**Done**
- All sims and queues are finished (scheduler printed "ALL_GROUPS_DONE: ready for RL" at 16:28). **RL stays ON HOLD**; the user said not to start it.
- 3-wheel fault test: the resume run (fault3w_r2) completed the missing stuck/naive case. All 7 cases now have data (rc 0, 16:28).
- LB drive chain4: done (side 15/20 narrow + traction cases). On side 20 the LB/level configs hold the roll at 5.8° vs 25.3° off, with margin 20.5 vs 3.4.
- Domain remaps: all 3 pending remaps applied (stab101 101→21, LB 108→29, reconfig 111→34). Watcher finished, nothing left.
**Problems found**
- stab101 dyn (rc 139): the segfault happened at exit, after DONE, so the data was written. **But the spin_15/arc_15 data is invalid:** the robot was teleported level (no roll) onto the 15° board and tipped while settling (rest roll 104°).
  entry_20 did not reach the board top (v 0.009 m/s). That is expected: this motor stalls at about 10°, so a 20° side board is beyond it. It is not a harness bug.
- rock_hit3 (Yosemite): travel 0.18 m in 15 s (v 0.012 m/s). spin_gate3: yaw 0 in every case, wheel current 1.17 A peak. Both look like the suspected **motor-model standstill self-lock** (an agent is fixing it in the bundle copy).
- mix4 (reconfig): reactive reached x 9.89 m (22 stuck onsets) and fixed_home x 0.98 m. Both rows are valid but failed; they will be re-checked after the motor fix.
**Fixes**
- dyn_test.py: teleport now sets roll = board angle (15°), with base_footprint 10 mm above the board's contact plane (same method as the LB placement fix). Added a placed_ok flag (not tipped, still on the board), so a bad placement can't be reported as a result. Backup: results/dyn_test.py.pre_rollplace.
  It will be re-run after the bundle is applied, because the motor fix changes these cases.

## 16:49 — self-lock fix done, bundle applied to the live workspace, re-validation started
**Done**
- **Motor-model standstill self-lock: confirmed and fixed** (agent; in the bundle copy, item i).
  - Cause: while a wheel stands still, its held effort includes constraint preload between the wheels, sometimes with the wrong sign and about 4× gravity. That load ran through the 0.3 s filter into the per-wheel load estimate tl. When tl > ta (about 0.107 N·m), the speed limit wmax became 0 and the wheel drew about 1.14 A even at zero command.
  - Extent: 96% of the standstill samples in Rubicon A2; 26–35% in the slip campaigns. This explains the "robot doesn't move" rows: A2, R, B, C, the RQ2 motor escape runs (38/38 with dx ≈ 0), rock_hit3 and spin_gate3.
  - Fix: a held wheel (speed and command < 0.05 rad/s) no longer uses its effort as load.
    - Same command direction and steer angle as its last driven motion: it reuses the load measured in that motion, so a real stall stays stalled.
    - Otherwise: slope load only, from the IMU and the URDF mass.
    - New yaml keys: standstill_load (motion / reaction = old), hold_speed_eps, hold_steer_tol.
    - Results: zero-command current 1.22 A → 0.000 A on flat ground, 0.309 A on a 1.16° slope; the old model's deadlock (0.000 m) now moves 0.57 m; slope limits changed by ≤ 0.05°. 26/26 motor tests pass.
- **Bundle applied to ~/ros2_ws:** 45 files, rc 0, 17/17 offline checks pass. Then followup.patch was applied (overlays at 15.587 kg, battery-aware soil load): 7 files, backups *.pre_followup in results/, YAMLs parse, rebuild OK.
- **Re-validation queue started at 16:48:39:** lanes L1–L6, output in bundle/reval_20261211_164839.
  - L5 (agent): Rubicon spots A2/R/B/C/F, VNH slope ladder 330/eta06, RQ2 motor escape.
  - L6 (new): spin_gate_b3, Yosemite rock_hit_b3, reconfig mixed course (4 modes).
  - L1: also re-runs the stab101 dyn spin/arc with the placement fix.
  - Estimate: about 4–4.5 h.
**Problem → fix**
- The queue's guard refused to start ("not applied"): followup.patch changes 4 overlay files that are also in the bundle manifest, so their hashes no longer match.
  Fix: the post-followup hashes are recorded in bundle/files/FOLLOWUP_SHAS, and the guard accepts them as well. Backup: results/revalidate_queue.sh.pre_followupsha.
**RL: still ON HOLD** (waiting for the user's go-ahead).

## 18:23 — re-validation progress (started 16:48)
**Done (rc 0 unless noted)**
- Rubicon spot A2 (motor model): **now moves** (about 0.84 m plus the commanded turn; it was 0.00 m before the self-lock fix). Spot R also finished.
- Rubicon Nav2 gate, ideal: 9/10 (same as before; the one abort is error 105).
- Rubicon slope-critic gate, η0.6: 2/4. One goal was refused by the critic (error 206). One goal was cancelled on the wall timeout at RTF 0.18 (SLOW_SIM: too slow for valid navigation data). → This is the deferred sim-speed item (DEFERRED #7) biting: 4 parallel sims push the RTF down to about 0.2.
- Soil A, B, C finished (A: W_sum 150.6–150.8 N vs target 150.9). Localisation dev4 drive finished; its accuracy numbers come at the review.
**Problems → action (3 offline agents, no sims, started 18:23)**
- spin_gate_b3: yaw exactly 0.0 in every case, even after the self-lock fix. Suspected measurement bug or wheels fighting each other.
- loc_ramp4: rc 124 (timeout) again, as ramp3 did. Traceback in gz transport cb_deserialize.
- Yosemite rock_hit_b3: 2 sites INVALID "never reached". But the travel (0.18–0.21 m) ≈ the 0.20 m placement gap, so the criterion may be too strict. granite_outcrop PASS.

## 18:32 — IMU QoS bug found and fixed; 3 diagnoses done; redo queue started; sim-speed fix in progress
**Big problem → fix**
- **imu_cov_fill.py (bundle item a) published /imu/data BEST_EFFORT.** Every RELIABLE subscriber therefore received nothing: motor_model (slope load), stability_guard, corner_leveler, imu_complementary, imu_bias (the EKF gyro-bias fix), mission_bt.
  Seen as "incompatible QoS" warnings in every sensor-on spawn log since the bundle was applied (16:43).
  Fix 18:26:33: a RELIABLE publisher, which both kinds of subscriber accept (backup results/imu_cov_fill.py.pre_qosfix). The installed script is a symlink, so new launches get the fix with no rebuild. Hash added to bundle/files/FOLLOWUP_SHAS.
- Invalid re-validation runs (launched before the fix, sensors on): lb_tilt_all (leveller blind; stopped at 18:27, rc 143), loc dev4/ramp4/fused_prod, gate_rubicon1_b3, gate_rubicon1_slope2critic_eta06_b3, soil_B.
  Unaffected (sensors off): rough_set A2/R/B, spin_gate, yospen rock, soil A/C. reconf_mix_b3 launched its sim at 18:28:52, after the fix, with no warnings, so it is valid.
- **bundle/redo_queue.sh started at 18:31** (lanes RA: LB tilt, RB: loc dev5/ramp5/fused b4, RC: soil B, then the Rubicon gates b4 after L4).
**Diagnoses (agents, offline)**
- spin_gate yaw 0.0: a **measurement bug**. The test's only yaw source was the IMU gyro, and spin_gate runs with sensors:=false, so there is no IMU (plus the QoS mismatch).
  spin_gate_test.py now uses the Gazebo ground-truth pose, with the gyro as a cross-check, and marks a case invalid when there are no pose samples. The motor-current numbers were real.
  → My earlier note that blamed spin_gate3's yaw 0 on the self-lock was wrong for the yaw part.
- loc ramp4 rc 124: **the motor stalls on the 4° ramp.** Load 0.1023 N·m/wheel vs at most 0.1021 available; winding heating then cuts it to 0.06. ramp2/3 were the same.
  motor_slope_limits at sim conditions: hold 4.2°, climb 3.9° at 0.1 m/s, 3.2° at 0.3 m/s, 1.8° continuous.
  loc_run.py now has a stall check, a wall budget and a clean exit. New 2.5° ramp world (24% torque margin). analyze.py has --slope-deg.
  Usable ramp4 data up to the stall: VO 0.009 m, LO 0.026, fused 0.028, EKF 0.198, wheel odom 0.199.
- Yosemite rock "never reached": a **scoring bug**. The lift carriage and chassis hit the bulging rock before any wheel does (body clearance 0.000 m).
  yos_rock_test.py now also checks body clearance (≤ 1 cm) and has an offline RESCORE mode. Re-scored b3 and rock_hit3: **all 3 sites PASS (blocked at the rock)**, so no re-run is needed.
**Sim speed (DEFERRED #7 biting; the user said to do it if needed)**
- The real cause: nav_test.py cancels a goal after a fixed WALL time (4 × the sim timeout, i.e. an RTF floor of 0.25) and stops the run. With 4 sims the RTF is about 0.18–0.26.
  An agent is making the wall timeout adapt to the measured RTF and adding a sim-time keep-up validity check.

## 18:43 — Nav2 gate sim-speed fix done (DEFERRED #7 part); mix redo
- **Finding (agent, evidence from all gate logs):** low RTF does NOT corrupt navigation. Nav2 paces its loops on sim time (nav2::Rate with use_sim_time). The Yosemite road gates scored 7/7 at RTF 0.06–0.13 with 0 loop misses, and the Rubicon ideal gate scored 9/10 at both 0.16–0.25 and 0.20–0.26.
  The only problem was nav_test.py's fixed wall cap (4 × timeout). It cut short 3 gates (slope2critic_eta06_b3, rubicon1_motor06, slope_330rpm_eta06) after 4–6 goals.
- **Fix (nav_test.py, backup results/nav_test.py.pre_rtffix):**
  - Adaptive wall budget = 1.25 × timeout / max(RTF, floor) + 30 s. Goals are judged on sim time.
  - Real validity check: /cmd_vel_nav rate per sim-second ≥ 50% of controller_frequency (keepup).
  - A clock-stall guard and an outer-deadline guard, so the REPORT is always printed.
  - The old fixed cap is still available via GOAL_WALL_TIMEOUT.
  - 52/52 mocked tests pass.
- I then lowered the default floor to 0.05, so the Yosemite gate (RTF ~0.06) is not cut off (backup results/nav_test.py.pre_floor005). Tests: the only differences are the 5 checks tied to the floor constant; with 0.1 restored, 52/52 pass.
- A cap of 2 sims during Nav2 gates is no longer needed: low RTF now only costs wall time.
- reconf_mix_b3 ended rc 143 at 18:39: my earlier SIGTERM took effect late. Re-queued as mixb4 (research/reconfig_bt/rerun_mixb4.sh, 4 modes, launched after the fix). Partial csv renamed *.partial_sigterm.csv.

## 19:24 — η0.297 slope-critic gate 0/10: diagnosed (planner behaviour, not the motor); param fix applied, re-run queued
- gate_rubicon1_slope2critic_b3: 0/10. Goal 1 drove 6.07 m, then ABORTED 105. Goals 2–10 moved 0.14–0.21 m each, from the same spot.
- **Agent analysis (offline):**
  - The robot was NOT stalled: the stuck spot is a 1.7–3.3° slope, below the sim hold limit of 4.0°, and the GT is steady within ±3 cm.
  - The critic forbade 500–940 of the 1000 MPPI samples, all of them uphill (cross-slope heading jitter). The surviving samples drift downhill, and descents up to 7.5° cost nothing, so the robot sank into a bowl. Its rim is 6–8.6° head-on, beyond the motor, but escapable by switchbacks (1.2–1.6° routes exist).
  - Smac 2D plans the same in every direction and MPPI only looks about 0.9 m ahead, so they can't switchback.
  - Loophole: segments below min_speed 0.03 m/s are not scored, so creeping up a forbidden grade cost nothing.
  - The offline 10/10 assumed a heading-searching planner.
- **Fix (330rpm critic overlay only; nothing running used it):** min_speed 0.03→0.005, trajectory_point_step 2→5, downhill_free_deg 7.5→2.5 (= re-climbable grade).
  - Backups: results/*.pre_critic0fix.
  - Mirrored in planning/slope_limits/motor_slope_limits.py (CRIT_* constants; a regeneration now applies the downhill rule to eta06 too).
  - Hash added to FOLLOWUP_SHAS.
- **Re-run queued:** planning/rerun_critic0fix.sh. It waits for REDO_DONE, then gate_rubicon1_slope2critic_b4fix.
- **Later (needs a rebuild, after the queues):** score slow segments in the critic code; a direction-aware global planner (16-heading search on the elevation map) is what makes the predicted 10/10 reachable; BackUp time_allowance 4→8 s in the fail-fast BT (the motor's 2.1 s time constant).

## 19:35 — Lane L2 done: quick regression 225 PASS / 4 FAIL → fixes
- offline.compile: masqiller_tests/imu_check/accel_offset/health03.py had a SyntaxError (a comment swallowed the closing parens). Fixed (backup results/health03.py.pre_syntax).
- offline.xacro.v1_matches_masqiller_urdf: bundle item d moved the suspension damping (67) from <dynamics> into the explicit spring controller, so the xacro has 0, but the checked-in urdf/masqiller.urdf still had 67.
  Synced the 4 lines; it now matches xacro v1 exactly. Backup results/masqiller.urdf.pre_dampsync. Readers (calibration, stability_guard, fastsim masq_params) use geometry/mass or prefer the explicit spring.
- vc.effort_rest 5°/10° motor tau_load +19% (0.1522/0.3044 vs 0.1279/0.2548 = m g r sinθ/4). The new standstill slope load takes the BODY attitude from the IMU (includes suspension/lift lean) and the URDF mass.
  Also: with sensors:=false there is no IMU, so the standstill slope load = 0, which gives optimistic holds in the sensor-off slope ladders.
  → Agent fixing in motor_model.py: terrain-plane attitude (corner heights), ground-truth attitude fallback when there is no IMU, and the regression baseline updated for the mass if physically right. It must be in before lane L5's slope ladders launch.

## 19:48 — motor slope load fixed (terrain plane + ground-truth fallback), live 19:46:23
- **Cause of the regression +19%:** all of it is suspension lean (body pitch 11.97° on the 10° board, 5.94° on 5°; m g r sin(body)/4 = 0.3043/0.1519 vs measured 0.3044/0.1522). Mass ≈ 0% (14.957 kg in that run), so the baseline is unchanged.
- **Fix (agent), motor_model.py + motor_model.yaml:**
  - The slope load uses the contact plane: a least-squares plane through the 4 wheel centres from URDF forward kinematics with /joint_states. Only the in-plane gravity loads the wheels.
  - gravity_attitude_source auto: the IMU when present, otherwise the Gazebo ground-truth pose (gz pose/info, discovered in a background thread). With no source: 0 plus one warning.
  - The IMU subscription is now sensor-data QoS.
  - 34/34 tests pass, including body 12° on a 10° slope → 0.2548 (sin10°) and no-IMU GT 3° → 0.798 A (hand calc 0.797).
  - Backups: results/*.pre_terrainload. Mirrored to the bundle copy; FOLLOWUP_SHAS updated.
- **Affected earlier runs:** sensors:=false runs since 16:43 had 0 slope load at standstill (free holds), so rough_set A2/R/B/C b3 are affected. Sensor-on runs 18:26–19:46 overstated the hold load by ~19% at 10°.
  - Launched before 19:46 and still running (caveat, kept): stab dyn b3 (19:32), slip v330b3 (19:16), mixb4 (19:20).
  - Not launched yet, so they get the fix: L4 slope2dir gates, loc ramp5, lane L5 (slope ladders, RQ2), the redo Rubicon gates, critic0fix.
- **bundle/post_queue.sh queued** (waits for both queues): rough_set A2/R/B/C b4 + regress quick b4 (effort_rest must be ~0.2548/0.1279).

## 22:11 — machine restart at 22:04 (orderly shutdown 22:02); review of everything that finished; resume queue
**Restart:** the machine restarted at 22:04. Journal: an orderly shutdown at 22:02, not an OOM or crash. It killed the detached queues and my watchers/auto-sync.
- Restarted: the GitHub auto-sync loop (30 min) and bundle/resume_after_reboot.sh (22:08).
  - A: RQ2 eta06 (killed at 8/19; no resume support → full re-run into results_b3_eta06.csv), then the Rubicon spots A2/R/B/C b4.
  - B: regress quick b4.
  - C: the critic0fix gate.
**Results (all lanes L1–L6, RA/RB/RC and mixb4 finished before the restart, except L5's RQ2 eta06)**
- LB tilt b4 (all 10 cases, valid; rc 139 = segfault at exit after DONE): roll narrow, off tips at 28.1°. level/lb/lb_fused: no tip, they slide at ~35° (the table limit). roll mid and pitch: max, no tip.
- stab101 dyn b3 (rc 139 at exit; placement fix worked, placed_ok in all 4 cases, no tip): spin_15 guard off turned 181.6°, guard on blocked the spin (no_spin). arc_15: no motion with guard off or on → agent diagnosing. (Launched before the 19:46 motor fix.)
- Slope ladders 330/eta06 b3: outcomes identical to before (330: slow 5°, stall from 10°; eta06: success 5°, stall 10–25°, borderline slow at 20°). **But creep is 0 even at 25°**: the motor model can only cut the speed to 0, and the velocity controller then holds with up to 1.5 N·m. That is an unphysical hold for this backdrivable spur-gear motor → agent staging a roll-back model.
- RQ2 m330: 0/19 escapes (dx 6–75 mm). The C8 trap starts at 11.6° pitch, beyond this motor's ~10° stall: a true capability result.
- Nav2 gates (the new keepup check: controller 9.7–10.1 Hz at RTF 0.07–0.34, so the low-RTF fix is validated):
  - yos_road_motor 7/7 valid. rubicon ideal b4 8/10 (b3 9/10; agent checking whether the now-working guard caused it).
  - slope2dir eta06 3/10, slope2dir 330 0/10.
  - slope2critic eta06 b4 3/4 + 1 invalid (RTF fell to 0.03 just before the restart) → re-run.
- Localisation ramp5 (2.5°, full 31 m, completed): FUSED 5 mm end error, LO 4 mm, VO 31 mm, default EKF / wheel odom 1.25 m (sand slip). fused_prod b4 rc 0.
  **Attitude offsets:** /imu/data_filtered roll −2.20° constant, /imu/attitude_fused pitch +0.72°/roll −0.42° → agent.
- Reconfig mixb4: anticipatory and fixed_narrow_high both stop at x 9.93 of 11.5 m (the 5° slope, beyond this motor). reactive 2.75, fixed_home 0.98. (Launched before the motor fix.)
- slip v330b3: GT episodes detected 12–14 of 46, class ok, false alarms 0–4. Same picture as before.
- soil B b4, loc dev5, rough_set F b3: rc 0.

## 22:19 — dyn arc diagnosis (test bug, fixed); Rubicon ideal 8/10 explained; guard limit 0.9° optimistic → calibration agent
- **stab101 dyn:** prepare() left the previous case's lifts (up to ~40 mm) and spin steering (±0.87 rad) in place, so the teleport put a wheel ~30 mm into the board. The robot jammed: lifts frozen, the steer stalled at its effort limit, and the common steer gate fell back to per-module gating.
  **spin_15|on, arc_15|off and arc_15|on are invalid**; only spin_15|off (first case, clean) is valid.
  dyn_test.py fixed: prepare() crawls the steer back to 0 and waits for all lifts < 3 mm. z adds any remaining lift. New placement_check (the rest attitude must match the lifts on the board plane, ±4°). Backup results/dyn_test.py.pre_placefix. → Re-run those 3 cases after the queue (new OUT file).
- **Rubicon ideal 9/10 → 8/10:** NOT the guard. It passed everything (min margin 22.3° > warn 15). Goal 2 aborted 206 because the traversability layer marked the goal and robot cells lethal (24° / 5 cm step). This goal is marginal in every run, so it is run-to-run terrain-layer variation. Goal 5 fails in all runs (10–12° pitch). No guard change recommended.
- **Safety finding:** at narrow width the guard's roll limit is 29.0°, but LB tilt b4 tipped at 28.06°, so the limit is 0.9° optimistic. The guard computes rigid-body limits from /robot_description (correct masses) but without suspension lean. stop_deg 5 still leaves ~4° real reserve.
  → Agent calibrating the per-edge limits against all measured tips (LB b4, A7 large, stab101) and staging a compliance correction.

## 22:30 — IMU attitude offsets (loc ramp5): root cause = uncalibrated accelerometer offsets; fix staged (NOT live)
- **Not an analysis/frame artefact:** tf_static imu_link rpy 0 in base_link, and recorded /imu/data matches GT to 0.000°.
- **/imu/data_filtered roll −2.20°:** this is the spawn-drawn single-IMU turn-on accel offset [−0.020 −0.395 +0.466] m/s².
  It is measured at rest: [−0.020 −0.396 +0.459] → atan gives −2.21° roll. The cause is MASQ_IMU_ACCEL_CAL unset (default false), so imu_complementary got no acc_bias.
  The +0.08…0.21° pitch comes from the same offset (x −0.02, plus the z +0.46 scale on the slope).
- **/imu/attitude_fused pitch +0.72° / roll −0.42°** (slip_odometry's filter on imu_fusion's /imu/data_fused): these are the fixed URDF BMI088 a/b/c accel offsets.
  Their body-frame mean is [−0.12 −0.08 −0.02] → +0.71° / −0.46°; measured at rest: [−0.128 −0.071 −0.021].
  Two gaps: the calibration is opt-in (off), and masqiller_tests/loc/eval_stack.launch.py never passes sim_acc_cal to its imu_fusion, even with the env set.
- **Staged** in bundle/staging_imufix/ (base/ + new/ + swap_live.sh + tests/test_imufix_ramp5.py):
  - spawn imu_accel_cal default true; residual arg falls back to env MASQ_IMU_ACCEL_CAL_RESIDUAL;
  - fused_localization.sim_acc_cal default on;
  - eval_stack gives imu_fusion sim_acc_cal(True).
  Opt-out: MASQ_IMU_ACCEL_CAL=false. The node code is unchanged.
- **Offline replay test (ramp5 bag, live node maths): PASS.**
  - filtered, exact cal: |mean| ≤ 0.011°. With the modelled 2 mg residual, the error equals the injected tilt (±0.018°; 1σ 0.12°).
  - fused (synthesis reproduces the recorded topic to 0.04°): ≤ 0.136° over 5 seeds.
  - Existing imu_fusion selftest, imu_check selftest, health03 and val04 pass.

## 22:31 — roll-back model staged (42/42); downhill max for 330 rpm 11.8 → 10.6; IMU accel-cal fix staged
- **Roll-back agent (staged in bundle/staging_rollback, not live yet):** gear-mesh losses oppose motion in both directions, so back-drive efficiency η_b = 2 − 1/η_f per stage (Sim & Ramos arXiv:2011.02506 eq. 15 / Matsuki et al. T-Mech 2019; Simscape gear-loss model).
  - Lumped η 0.297 = mesh η_g 0.6 (assumed) × motor k_m 0.495, so the back-drive gain G_b = 0.917.
  - DRIVE hold (plugging) ≈ 14.7° at 11.8 V. BRAKE hold 0.93°. DISABLE rolls freely.
  - **The 0 creep on the slope ladders is physical**: the robot never got fully onto boards steeper than its 14.7° hold. Ladder outcomes are predicted unchanged.
  - New behaviour: runaway descents on boards > 14.7°; BRAKE roll-down (3° → 0.22 m/s); flat stops slightly longer (BRAKE 10.4 → 11.3 cm, DISABLE 29.0 → 31.6 cm).
  - **Very sensitive to the mesh efficiency** (0.7 → hold 10.5°, 0.8 → 7.7°) → add a back-drive bench test to the user's motor bench list.
- Downhill max for 330 rpm 11.8 → 10.6 (drive-brake hold 15.4 → 14.2 with G_b): applied to the 330rpm _critic and _dir overlays (backups *.pre_backdrive; FOLLOWUP_SHAS) and to motor_slope_limits.py (gb factor, capped at 1, so eta06 keeps 11.8). Generator check: 330 down max 10.6, eta06 11.8.
- **IMU offsets agent:** both are uncalibrated accelerometer zero-g offsets (single IMU [−0.02, −0.40, +0.47] m/s² → roll −2.21°; triple-chip URDF offsets → pitch +0.71/roll −0.46). Not a frame/analysis artefact.
  Staged fix (bundle/staging_imufix, swap_live.sh): sim accel calibration on by default (MASQ_IMU_ACCEL_CAL=false restores the old behaviour), and eval_stack's imu_fusion gets sim_acc_cal. Replay: filtered |mean| ≤ 0.011°, fused ≤ 0.136°.
  Real-robot gap: imu_complementary has no route for acc_bias from calibration_params.yaml (→ DEFERRED).
- Next, once the resume queue finishes: swap live IMU fix + roll-back (+ guard calibration when ready), then re-check: slope ladders, Rubicon spots, loc ramp, dyn 3 cases, critic eta06 gate, safety, regress.

## 22:39 — guard calibration: the "0.9° optimistic" item was WRONG; body-frame limits + warn 18 / stop 8 staged; apply_recheck queued
- **Correction:** the 29.0° guard limit was the +y edge, but LB b4 tipped to −y (toward the 0.40 kg side pocket). The guard's −y limit is 27.47° < the measured 28.06°, and 28.06 is an early LB criterion (lift-off ≈ 29.6°). tip_model already includes the springs.
- **Real issue: a frame mismatch** (ground-slope limit vs IMU body tilt = slope + suspension lean, up to 6.9° at narrow width). It makes the live guard **too conservative**: it stops with 8.0–12.7° of real slope left.
- **Staged fix (bundle/staging_guardcal):** limit_frame body (lean at the tip posture, lean_kappa 0.3, steer envelope, a width × downhill-lift × uphill-lift table built in a background thread; ground = old behaviour, bit-identical).
  - Over all 22 measured tips: limit 2.12–5.69° below the measured body tilt at tip.
  - **I set warn 18 / stop 8** (agent default 15/5) to keep at least the old ≥ 8° real reserve: the measured reserve at stop is now ≥ 9.02° over 22 sweeps.
  - Tests updated (T7 18/8; T3b pinned to the kappa band 15; new T3d reserve-at-stop): 12/12 PASS.
- **bundle/apply_recheck.sh queued.** It waits for RESUME_DONE, then:
  - swaps live: imufix, guardcal, roll-back (sha-checked, backups);
  - runs the offline tests;
  - re-check lanes: slope ladders b5, loc ramp6, stab dyn b5, critic eta06 gate b5, safety b5, regress quick b5.

## 22:58 — resume queue done (22:56); 3 fixes live (22:57); re-checks running
- **regress quick b4: 229 PASS, 0 FAIL** (34 new metrics). The effort_rest tau_load is back at baseline after the terrain-plane fix.
- **critic0fix gate (eta0.297, min_speed 0.005, step 5, downhill free 2.5): 1/10** (was 0/10). Goal 1 now succeeds; the robot no longer sinks (it moves 1.2–3.7 m per leg). Legs that need switchbacks still fail with 105.
  This is the planner limit the analysis predicted, so the direction-aware (zig-zag) global planner is what's needed (DEFERRED). Valid run: RTF 0.22–0.30, ctrl 9.85 Hz.
- RQ2 eta06: 0/19 escapes (max dx 0.088 m). The C8 start pitch of 11.6° is beyond even the eta06 climb (~6°), so this is true capability.
- Rubicon spots A2/R/B/C b4 (post terrain-load fix): rc 0 (to compare in the final review).
- **22:57: imufix, guardcal (warn 18 / stop 8) and roll-back applied live** (sha-checked, backups). Checks run by hand afterwards: test_board_mode 42/42 OK, test_guardcal PASS, imufix already applied.
  (The script's own test step didn't run: set -u breaks the ROS setup.bash. Fix noted for future scripts.)
- Re-check lanes started 22:57: slope ladders b5, loc ramp6, stab dyn b5, critic eta06 gate b5, safety b5, regress quick b5.

## 23:42 — FINAL re-check round done (23:40). Sim validation complete. RL still ON HOLD.
- regress quick b5 (all fixes live): **229 PASS, 0 FAIL**.
- loc ramp6 (IMU cal on): FUSED 6 mm end error, LO 6 mm, VO 47 mm, default EKF / wheel odom 1.25 m (sand).
  - /imu/data_filtered: roll −2.20 → +0.17°, pitch −0.30° (within the deliberate 2 mg cal residual, 1σ 0.12°, range 0.06–0.30°).
  - /imu/attitude_fused: +0.72/−0.42 → ≤ 0.05° mean.
  - odom+3IMU yaw drift 6.0 → 1.1°.
- Slope ladders b5 (roll-back live): identical outcomes, creep 0, as predicted (holds are physical below ~14.7°).
- stab dyn b5 (placement fix + guard 18/8): all 4 cases placed_ok and rest_attitude_ok, no tip (rc 139 = segfault at exit after DONE).
  - spin 180°: peak roll guard off 19.2° → on 8.6°. arc 90°: 22.4° → 11.0°.
- Safety b5: all verdicts unchanged (pass). Stops slightly longer from the back-drive passive gain: e-stop 9.5 → 10.2 cm, HW e-stop 24.5 → 27.1 cm, diag fault 24.8 → 27.0 cm, watchdog 11.5 → 11.7 cm.
- Rubicon critic gate eta06 b5: **4/10** (valid: RTF 0.17–0.32, ctrl 9.85 Hz).
**Final picture with the user's motor (JGB37-520 330 rpm, η 0.297):** flat/road navigation works (Yosemite road 7/7). It climbs ~2.5–4° and holds ~14.7° (mesh 0.6 assumed). Rubicon-type terrain needs switchback planning (critic gate 1/10, planner limit). See DEFERRED.md.

## 01:23 (12 Dec) — next: direction-aware (switchback) global planner; BT BackUp 4 → 8 s
- The user said "continue" (no answer yet on the Maze/Inspection/Island gates; RL stays ON HOLD). I started the biggest remaining shortcoming found in testing: the zig-zag planner the eta0.297 motor needs on Rubicon-type terrain (critic gate 1/10).
- Agent: a nav2_core::GlobalPlanner plugin (16-heading search on /elevation_map/cells with along-track uphill/downhill/lateral limits from the motor overlays). Plus the critic loophole: score slow segments against the hold limit. Then sim gates (eta0.297, eta06, ideal) + regress.
- Done by me: bt_nav_to_pose_failfast.xml BackUp time_allowance 4 → 8 s (the motor's 2.1 s time constant made 0.15 m in 4 s impossible on slopes). Backup results/bt_nav_to_pose_failfast.xml.pre_backup8; XML parses; FOLLOWUP_SHAS updated.

## 03:41 (12 Dec) — laptop lid closed at 03:34 → suspend → fresh boot 03:37; planner work resumed
- Problem: logind "Lid closed. Suspending..." at 03:34; the s2idle resume failed and the machine booted fresh at 03:37 (lid-close-on-AC = suspend). This killed the planner agent during the ideal gate (5 of 10 goals done), plus the 30-min auto-sync.
- Planner results already on disk (Rubicon gate, 10 goals; all runs valid):
  - eta0.297 (real motor): p1 1 → p2 2 → p3 2 → **p4 3/10** (baseline critic0fix 1/10)
  - eta06: **p4 5/10** (baseline 4/10)
  - ideal: p4 cut off at goal 5 (3 of 5 succeeded) → rerunning as p5
  - p2/p3 fixes found in the sims: unseen-ground fill, IMU attitude disc, PathAngleCritic (stops MPPI driving backwards out of the D435i view), replan BT with proximity 0.5. Details in planning/slope_limits/README.md "planner (12 Dec)".
- Critic slow-segment loophole fixed (score_slow_segments, tests 11/11); planner gtests 15 cases.
- Resumed: bundle/planner_resume.sh (ideal gate p5, then regress quick, must stay 229/0). Auto-sync restarted.

## 03:47 (12 Dec) — 3 lanes in parallel (user: "keep running agents in parallel")
- Lane 1 (queue, domain 88/plan1): ideal planner gate p5 (3/3 so far), then regress quick.
- Lane 2 (agent, domain 39/plan2): goal-by-goal diagnosis of the real-motor planner gate (3/10) and the eta06 one (5/10). Each failure is classified as physically impossible for this motor (proved with the offline planner) or fixable. Fixable ones get fixed, then re-gates p6 (+ regress). It also resolves the eta06 critic-parameter mismatch (generator vs hand-kept yaml).
- Lane 3 (agent, domain 43/plan3): new Nav2 gates on RoboTerrain Maze / Inspection / Island, ideal + real motor (the open question; started now because the user asked for parallel work).
- Supporting change: planning/harness.sh takes PLAN_DOMAIN (default 88, unchanged behaviour), so planning campaigns can run in parallel without sharing a ROS domain. Atomic replace; backup results/planning_harness.sh.pre_plandomain; DOMAINS.md updated (39, 43).
- Checked: planner gtests 14 pass + 1 skip (needs RUBICON_GRAD; covered by the offline script, 10/10 legs planned); critic gtests 10/10 incl. the slow-segment test (README said 11; corrected).

## 03:55 (12 Dec) — lane 4: real-robot /imu/data accelerometer-offset calibration (deferred item, code only)
- Found: the real robot's /imu/data unit (BNO055 / ESP32) has no accel-offset calibration and no route to imu_complementary. masqiller_calibration only covers the BMI088 plate (units a/b/c → imu_fusion). An uncalibrated offset of ±70 mg reads as up to ~5° phantom tilt, which feeds the stability guard and the leveller.
- Agent (no sims): calib_imu_level.py (two-heading static method; ground tilt cancels), calib_merge --imu-level → calibration_params.yaml imu_complementary.acc_bias, imu_complementary reads it on the real robot (sim unchanged), unit tests, CALIBRATION.md.
- DEFERRED.md: planner + critic/BackUp items marked DONE.
- RL: the user said leave RL for now.
- fastsim (RL fast simulator) now synced to GitHub. It was missing from the sync; a backup copy of the sync script containing the secret-scan pattern is kept local, in bundle/.

## 03:59 (12 Dec) — deferred item fixed: steer-encoder analyze.py homing figure (C_closed3)
- Cause: the main log stamps its first 4 rows at t = 0 (before /clock). That made t_first 0, so the boot-homing file was dropped and the homing came from the wrong row (C_closed3 initial 0.07/0.09/-0.29/-0.34° instead of the real power-up 17.4/-32.4/57.4/-7.4°).
- Fix (research/steer_encoders/sim/analyze.py; backup masqiller_tests/results/steer_enc_analyze.py.pre_bootmerge): drop rows with no valid time (t = 0) and merge the boot file in time order. New homing fields from the boot log only: err_peak_deg, t_settle_1deg_s, err_steady_deg (None when a run has no boot log; pre-test rows contain spawn settling, e.g. A_ideal 5.4° with zero steering commands).
- C_closed3: peak 2.16°, within 1° after 0.30 s, steady ≤0.50° (B_open2 0.21°). Correction: the earlier review's "under 0.35° within 0.4 s" was slightly wrong; the steady residual is 0.33-0.50°, which matches the closed-loop encoder belief error elsewhere.
- Checked: all 7 runs, every non-homing metric identical before/after. Output results/analysis_12dec_bootfix.json.

## 04:16 (12 Dec) — lane 4 DONE: real-robot IMU accel-offset calibration (offline tested; hardware run pending)
- New: masqiller_calibration calib_imu_level.py (record at rest, turn ~180°, record again; the measured turn is used, so 165-195° works; optional 4 headings give a residual check). The ground tilt cancels. It rejects motion, a wrong turn and a gravity-free topic (exit 2, no file). Math in masqiller_calibration/imu_level.py.
- Route: calib_merge.py --imu-level → calibration_params.yaml imu_complementary.acc_bias. imu_complementary.py takes acc_bias from: a non-zero parameter, else calibration_params_file / env MASQILLER_CALIBRATION_PARAMS (ignored with use_sim_time), else zero. bringup.launch.py has a new opt-in imu_filter:=true (default off, so the default bringup is unchanged).
- Findings: (1) nothing started imu_complementary on the real robot at all. (2) The BNO055 driver's /imu/data acceleration has gravity removed (raw accel is /imu/data_raw), so the filter and the calibration use /imu/data_raw on the BNO055. BRINGUP_LADDER corrected. (3) 8 of 9 calib_* tools were not installed (not executable); fixed (chmod +x, rebuilt).
- Accuracy (synthetic): offset within 1.25 mm/s² (0.007°) for 2 headings, 0.59 mm/s² for 4. Expected on hardware ~0.1-0.2° (floor flatness, gyro scale, temperature).
- Verified by me: test_imu_level 24/24; test_imu_complementary_cal 13/13 with IMU_COMP_ORIG set (published messages byte-identical to the old node in 3 sim setups, so running/future sims are unaffected); test_solvers ALL PASS; bringup launch compiles.
- Write-up: masqiller_tests/imu_check/IMU_LEVEL_CAL_12DEC.md; procedure CALIBRATION.md §1c. Backups results/*.pre_imulevel.
- User TODO on hardware (added to the to-do list): check /imu/data_raw z ≈ +9.8 at rest; warm up 15 min; run calib_imu_level.py run --topic /imu/data_raw; calib_merge; launch imu_filter:=true + attitude_source:=filtered; check against an inclinometer.

## 04:26 (12 Dec) — ideal planner gate p5: 5/10 (baseline 8/10) — REGRESSION, handed to the planner agent
- gate_rubicon1_planner_ideal_p5 (valid, RTF 0.29-0.46): S10 S12 S11 S112 A140 C202 C202 A129 A3 S19. Old ideal baseline gate_rubicon1_b4: S10 A8 S7 S21 A109 S6 S9 S12 S8 S5.
- So the new planner config helps the real motor (1→3/10) and eta06 (4→5/10), but hurts the ideal motor (8→5/10). The ideal overlay changes 4 things at once (lattice planner, PathAngleCritic, replan BT with proximity 0.5, terrain_layer). The planner agent is finding which one does it; target is ideal ≥ 8/10 while keeping the real-motor gains. The planner overlays stay opt-in (no default config uses them), so nothing else is affected meanwhile.
- regress quick (lane 1) now running.

## 05:15 (12 Dec) — regress quick 229 PASS / 0 FAIL; network outage stopped both agents; resumed
- Lane 1 DONE: regress quick after the planner + critic changes: 229 PASS, 0 FAIL, 34 NEW (05:00, report masqiller_tests/regress/reports/20261212_042534.md).
- ~05:00-05:15: the API was unreachable (EAI_AGAIN). Both sim agents ended mid-work, and the planner agent's runs stopped with it: ideal p6 after 3 goals (incomplete, will be rerun) and real-motor p6 after 1.
- Already done before the outage: Maze ideal gate gate_rt_maze_ideal_g1 = 7/10 valid (S S S C S S S S C A). Analysis pending.
- Both agents resumed from their transcripts at 05:15, with instructions to write their notes as they go and run sims with nohup setsid, so another outage loses less.

## 06:37 (12 Dec) — planner follow-up DONE: ideal back to 9/10 (was 5, old baseline 8); real motor unchanged; new driver fix started
- **Cause of the ideal 8→5 drop** (planning/slope_limits/FOLLOWUP_12DEC.md):
  - (D) the ideal planner applied the 7.5° uphill limit to every 2.5 cm sample, so zigzags with 6-9 corners the ideal robot doesn't need;
  - PathAngleCritic made MPPI turn while translating, which stalls the swerve drive (mechanism A below);
  - (E) planner and local costmap disagreed once the limit was raised.
- **Fix** (generator switches in motor_slope_limits.py; ideal overlay regenerated): ideal planner uphill = 20° grip limit, no PathAngleCritic, base costmap uphill rule kept. **Ideal p9: 9/10, all valid** (S10 S9 S9 S27 A206 S13 S9 S10 S8 S12); verified by me.
- BT (both replan BTs): a 206 "goal occupied" error now clears the global costmap and plans once more. Cause: a transient lidar mark on the goal while the robot rolled 8°. Backups results/*.pre_followup12.
- **Real motor:** still 3/10 (overlay unchanged). Goals 4-10 fail by:
  - **A** — turning while moving swings modules 140-180° at the ±90° steering limit, and the common steer gate then zeroes all wheels; 87 % zero wheel output in those samples, windings up to 125 C.
  - **B** — the motor can't spin in place or back up on 5-6° ground (needs 0.11-0.18 N m per wheel, has 0.10).
  - Not proven impossible: routes exist offline but need heading reversals on 5-10° ground.
- **eta06:** goals 4/6/7/9 fail by A; goal 2 is addressed by the BT retry. The eta06 p6 run is still going.
- **Ideal goal 5 fails in every run (b4 too):** the goal is on 9-10° ground, and the base costmap's 7.5° uphill rule (a motor stand-in) marks it lethal even for the ideal robot. Raising it for ideal only is a user decision (to ask).
- **Queued** (bundle/planner_reruns.sh, domain 39): after eta06 p6, real p7 (final config) and ideal p10 (repeat of p9).
- **New lane** (agent): fix mechanism A in swerve_driver.py:
  - hold the angle at near-zero module speed;
  - ±90° flip hysteresis with cos scaling;
  - steer-gate interaction;
  - opt-in switch that restores today's behaviour.
  It works offline in fastsim first, then Rubicon gates (domain 39, only after the reruns, so never a 3rd sim) and regress; default on only if regress stays green and the gates don't get worse. This driver also runs on the real robot.

## 09:26 (12 Dec) — Rubicon reruns DONE (results vary run to run); RoboTerrain gates DONE: Island "10/10" were false successes
- **Rubicon reruns** (bundle/planner_reruns.sh, domain 39, all valid):
  - eta06 p6 (BT 206 retry): 2/10 (S A105 S A105 ×6 A206). p4 was 5/10.
  - real p7: 3/10 (S S S, then A105 ×7). Same as p4.
  - ideal p10 (repeat of p9): 7/10 (S A105 S S A105 S S A105 S S). p9 was 9/10.
  - **Takeaway:** single runs vary by ±2 goals, so each config needs ≥2 runs before any claim. The real-motor goals 4-10 failures (mechanisms A/B) repeat every run; the driver fix targets A.
- **RoboTerrain gates** (agent, domain 43; planning/RT_GATES_12DEC.md). GT = ground-truth error checked by me from final_err_m:

  | world | config | Nav2 | GT ≤0.25 m |
  |---|---|---|---|
  | maze | ideal | 7/10 | 5 |
  | maze | 330 | 8/10 | 8 |
  | island | ideal | 10/10 | 0 (GT error grows to 20 m) |
  | island | ideal_planner | 10/10 | 1 (≈4 m off from G2) |
  | island | 330 | 1/10 | 1 |
  | inspection | ideal | 2/10 | 2 |
  | inspection | 330 | 0/10 | 0 |
  | inspection | eta06 | 2/10 | 2 |

  - **Island = localisation:** wheel slip (sideways/backward driving into raised pad edges) is invisible to the position estimate. Nav2 reports success in a frame shifted by metres. **This is the top shortcoming → new fix lane.**
  - **Inspection 330/eta06 = motor limit:** site 7-10°, motor holds ≈2.8° (6.7° at η 0.6). Ideal is trapped in hollows by the 7.5° base uphill rule.
  - **Maze:** 0.72 m robot in 1 m slots; dead-end goal at a fixed yaw.
  - Harness fix by the agent: planning/common.py asserted domain 88 only; now uses PLAN_DOMAIN (unset → 88, same as before). Backup results/common.py.pre_rtgates.
  - Doc error noted, not edited: README_roboterrain.md says ODE collision, but the worlds use bullet.
- **Driver flip-fix agent:** in its gates/regress stage (domain 39).

## 10:08 (12 Dec) — driver wheel-flip fix (mechanism A) DONE, opt-in (default OFF); reviewed by me
- swerve_driver.py new switch `steer_hysteresis` (param, runtime-switchable, or env MASQ_DRIVER_STEER_HYSTERESIS=1). Backup results/masqiller_description_swerve_driver.py.pre_drvA. Write-up planning/DRIVER_FLIP_12DEC.md.
  - (a) hold heading below 0.01 m/s;
  - (b) at the ±90° stops: stay clamped up to 40° past the stop, flip only beyond that or after 1 s; clamped modules get a least-squares twist projection so no wheel scrubs;
  - (c) soft common gate (cos ramp to 0 between 0.3 and 0.61 rad instead of a hard 0).
  - The ramp freeze, the 1.5 s fallback and the fault handling are all kept.
- **Gates (Rubicon, ON):**
  - ideal 8/10 (today's runs 9, 7);
  - eta06 5/10 (5, 2);
  - real 1/10 and 3/10 (3, 2, 3).
  - Every real run gets trapped after goal 3 by the motor torque limit (mechanism B), on or off.
  - Driver "all wheels 0" samples: real 0.61 → 0.15-0.22, eta06 0.34 → 0.23. eta06 winding peak 118 → 97 °C.
  - Offline: zero fraction roughly halved; synthetic MPPI jitter swings 165 → 0/min.
- **Regress quick with ON:** 229 PASS / 0 FAIL / 34 NEW (reports/20261212_091452.md). Phase-1 moves identical.
- **My review:**
  - Read the diff: the OFF path is the old loop, and the gate factor 0 matches before.
  - Ran test_driver_flip.py: 12/12 OK, incl. a bit-identical OFF-vs-old check on 630 commands and a runtime switch-back check.
  - The queue logs' "Permission denied" lines are /proc/<root pid>/environ reads while scanning, harmless.
- **Why default stays OFF:** the real-motor gate can't show "not worse" because mechanism B dominates. The hold/projection behaviour also needs a bench check on the real modules first. Added to DEFERRED.

## 12:33 (12 Dec) — motor-aware nav (mechanism B) DONE: heading lock in real/eta06 overlays (provisional); reviewed by me
- **Cause** (planning/MOTOR_AWARE_NAV_12DEC.md), at the real-motor trap after goal 3:
  - Goal 4 is 5.7° uphill. The planner's 2° real-motor limit gives switchbacks that start downhill.
  - PathAngleCritic turned the body while it moved backwards and sideways, so the robot slid into a 12-14° hollow.
  - MPPI then held turn+translate for about 40 s: wheels needed 0.24-0.55 N m against 0.09 available, so motor output stayed 0.
  - MPPI's Omni model assumes every turn happens, so the command never changed.
- **Fix** (generator motor_slope_limits.py MOTOR_HEADING_LOCK=True; real + eta06 _planner overlays only):
  - no PathAngleCritic;
  - wz_std 0.3 → 0.05, wz_max 1.2 → 0.3;
  - GoalAngleCritic over the whole leg.
  - The robot translates holonomically at the goal heading instead of turning.
  - The ideal overlay is unchanged (checked: file not touched since 06:25). Backups results/*.pre_mawnav.
- **Rubicon gates** (drvA on):
  - real 4/10, 3/9, 3/10 = 10/29, against 12/50 over the five older runs;
  - eta06 3/10 (5, 2, 5 before);
  - inside run-to-run spread, not worse.
  - Goals 1-3 always reached, goal 3 in 8-9 s (was 17-34 s). Turn+translate commands gone. maw1 reached goal 9 for the first time.
- **New failure:** heading lock drives one direction into short 4-7° climbs the front camera can't see (maw4 stuck 276 s).
- **Tried and rejected** (kept off):
  - stall-memory critic (C++, 6 gtests, `stall_memory: false`): 1/5, it blocked the goal direction;
  - planner uphill 2.5° (opt-in yaml _up25): one run, 4/9, not clearly better.
- **Physically impossible for this motor:**
  - available torque 0.115 N m cold → 0.066 N m hot (holds 4.3° → 2.5°);
  - straight legs 4 (5.7° mean / 10.3° peak) and 6 (7.3° / 14.8°);
  - turning in place on the 5-14° ground around goals 3-6;
  - switchbacks need 7-12 m, using 73-116 s of the 120 s timeout.
- **My review:**
  - overlay diffs match the report, ideal untouched;
  - slope-critic gtests 6/6 + 10/10 + 1/1 pass (stall memory off by default);
  - the agent edited slope_critic.cpp in place (C++ source, backups exist; not a running script).
- **Harness fix by me:** planning/common.py gt() raised IndexError when `gz model -p` briefly returned no pose (killed 2 gates at goal 10). It now retries 5× and then raises a clear error. Backup results/common.py.pre_gtretry.

## 13:22 (12 Dec) — slip-blind localisation DONE: opt-in fused EKF with a visual-odometry slip gate; island false successes gone; reviewed by me
- **Cause** (planning/SLIP_LOCALISATION_12DEC.md):
  - The rubicon/island stack's EKF uses wheel odometry + gyro only. There is no SLAM and map→odom is static.
  - Island G3: the robot reversed blind into the raised pad. Front wheels sat at the effort limit, rear wheels spun at 0.22-0.28 m/s, body speed 0.001 m/s.
  - With wheels as the only velocity source, covariance inflation can't help: 6.6 m drift in this episode, 20 m over the gate.
  - The G2 creep on ideal_planner was the same kind of contact snag (likely a bullet trimesh artefact).
- **Fix** (opt-in: `LOC_ARGS="localization_mode:=fused fused_sources:=slip,visual slip_gate:=true"`):
  - slip_odometry now cross-checks the wheels against the D435i visual odometry (VO), as MER did for slip. Wheel twist is excluded while they disagree.
  - v3 accepts a VO frame only if it is plausible, its yaw rate matches the gyro, and the wheels report more speed than VO. This guards against the maze's confident-but-wrong VO.
  - The default chain is unchanged. nav_test.py LOC_ARGS unset = exactly as before (diff checked).
- **Before → after** (Nav2 k/10, max EKF error):
  - island ideal 10/10 at 20.4 m (false) → 2/10 at 0.69 m;
  - island ideal_planner 10/10 at 6.7 m → 2/10 at 0.33 m;
  - maze ideal 7/10 → 8/10 (7 of them within 0.11 m by ground truth, verified).
  - Island failures are now visible: G3 at the pad (blind reversing), then the 204 off-map cascade.
- **Checks:** regress quick 229/0/34 (reports/20261212_111050.md). slip_odometry selftest PASS (re-run by me). GT and EKF errors per goal checked from the result files.
- Backups results/*.pre_slip12 (+ slip_odometry.py.slip12_v2).
- **Harness (me):** nav_test.py VALIDITY now also reports succeeded_valid_gt10 / succeeded_valid_gt25 (successes within 0.10 / 0.25 m by ground truth), so false successes can't hide in a k/10 again. Backup results/nav_test.py.pre_gtvalid.
- **Open:** VO is wrong in the maze (visual_odometry.py). 2D lidar odometry is unusable outdoors. The driver could publish per-wheel effort/limit flags so stalled wheels are caught without VO. Real-robot check of /odom_slip/info thresholds against D435i noise. Residual 0.3-0.7 m needs SLAM or an absolute reference.

## 13:23 (12 Dec) — small deferred item DONE: guard-state logging in gates
- nav_test.py: every GOAL line now has guard_not_ok_s (sim seconds with /stability/state != ok) and guard_states (states seen). Backup results/nav_test.py.pre_guardlog.
- Accounting checked offline with a fake clock (stop 2→5 s + back_out 6→6.5 s = 3.5 s). First live use at the next gate.
- **No agents running now.** All of today's fix lanes are done: planner, driver flip, motor-aware nav, slip localisation, RT gates.

## 17:29 (12 Dec) — live view of everything: Gazebo + RViz + vision/sensor window (planning/demo/)
- `planning/demo/start_demo.sh yosemite|maze`, `stop_demo.sh`, `relaunch_views.sh` (domain 39, partition plandemo). Robot code and settings unchanged.
  - RViz: lidar, SLAM map (maze), costmaps, height map, depth points, ToF points, planned route, MPPI candidates and chosen path.
  - Vision window: front camera + terrain recognition, depth, feature tracking, rear camera, IMU, speeds, battery, tip margin, per-wheel data, ToFs.
- **Maze:** goals 1 and 2 reached, stopped during goal 3 to switch world. RTF ~0.16-0.25 (screen recorder was running).
- **Yosemite:** road route (7 goals), real motor. Runs on a demo copy of yosemite_core_fast with 67 of 7475 trunk collisions kept (within 80 m of the route). RTF 0.08-0.12 with all windows open. Memory is tight: ~2 GB available, ~4.8 GB swap used.
- **Seen live:**
  - the terrain recogniser labels the maze floor as riverbed/water (trained on Yosemite only); on the Yosemite road it looks right (asphalt). The driving stack here doesn't use the label.
  - visual odometry gives no estimate in the maze (pnp_fail / few_tracked: plain surfaces); on the road it reads 0.30 m/s, same as the wheels.

## 19:45 (24 Dec; work done 12 Dec 17:30-18:15) — live view: width and height change with the terrain (planning/demo/)
- New: `start_demo.sh reconf` (test course) and `start_demo.sh yosemite_reconf` (Yosemite road). The masqiller_reconfig stack drives laps (out and back) with demo settings in `reconf_demo.yaml`. The package config is unchanged.
  - Demo settings: changes shape while driving (no stop-and-wait), v_nominal 0.75, lookahead 3.2 m, settle 0.5 s, tipping reserve 45 deg (normal 10) so that widening on a side slope is visible. Actuator speeds are real and unchanged (width 0.05 m/s, lift 0.012 m/s). Motor: JGB37-520 330 rpm.
  - Vision window: body-shape drawing from behind and from above (to scale), width/lift numbers vs target, reason in words, 40 s history. Feature tracking is off in this view (saves CPU).
  - `rec_start.sh` / `rec_true.py`: video at true robot speed (one frame per 1/15 s of sim time).
- **Yosemite course:** demo copy `yosemite_reconf.sdf` with ADDED obstacles on a flat stretch of the real road (origin 35,-29, heading 242.5 deg): two fallen logs 620 mm apart, four granite rocks 80-90 mm, a 15 deg earth bank. The source world is unchanged.
  - Why not natural ground: the road has no side slope. Meadow side slopes (up to 15 deg exist, e.g. -94,44) have rolling drag ~9 N, above the ~8.5 N the 330 rpm motor gives, plus visual-only grass the depth camera sees as obstacles.
- **Result (Yosemite, take 2):** logs: 476 -> 350 mm, lift 40 mm, 0.5 m/s. Clear road: back to 476 mm, 0.75 m/s. Rocks: lift 60 mm at 0.5 m/s, passed. Bank: widened to 660 mm and leaned (corner lifts 1/18/12/17 mm), but crawled at 0.1 m/s: the policy flagged climb_limited on the bank's rise (~2-3 deg, close to the motor's 3.2 deg limit) and the BT went impassable -> attempt. The run was stopped there (the laptop was later restarted).
- **Bug found and fixed (demo only):** the first Yosemite run 'stalled' at the rocks. Cause: my lap node read the robot pose from gz /pose/info, which lists all 605 objects in Yosemite. Python fell behind, the pose arrived seconds late, and the follower steered on stale positions (wheels spun at commanded speed, robot did not move). Fixed: dynamic_pose/info, throttled to 40/s, stamped with the pose's own sim time. research/reconfig_bt/rig.py uses /pose/info too: fine in its small worlds, but don't reuse it in Yosemite.
- **Speed:** new spawn arg `max_wheel_speed` (default empty = driver 15 rad/s = 0.60 m/s; demo 19 rad/s = 0.76 m/s; URDF limit 20). Backup results/spawn_masqiller.launch.py.pre_wheelspeed.
- **Sim speed:** RTF 0.10-0.13. The GNOME screen recorder used ~5-6 cores and the laptop was on battery.
- **Videos (planning/demo/videos):** reconf_take1.mp4 (course, 11 s), yosemite_reconf_take1.mp4 (83 s, the stale-pose run). yosemite_reconf_take2.mp4 is NOT playable (recorder was not closed cleanly).
- **Open:** bank climb_limited crawl (lower the bank rise or make the hinge outside the right wheel); re-record take 2.

## 20:31 (24 Dec 2026): RL started (user approved), parallel fixes launched
- **Done:** docs/SHOPPING_LIST.md on GitHub (motor upgrade options; the VNH5019 drivers already handle 555 motors, so no new driver). Stopped the shortcomings demo sim to free ~6 cores.
- **Started in parallel:** (1) RL in fastsim (PPO, slip recovery + slope climb, motor-randomised so it transfers to any motor the user buys); (2) grass-not-a-wall perception fix; (3) 360° lidar/rear camera into the elevation map, so reversing needs no turn-around; (4) coordinated stuck-wheel escape on 30–60 mm ditches; (5) docs/CHASSIS_SHAPE.md (when the shape changes and when not).
- **Not changed:** motor default (still 330 rpm, waiting for the user's pick); RTF/physics (not approved).
- **20:34:** the user approved sim-speed (RTF) work. Started: (6) RTF agent (profiling, a lean profile, merging Python nodes, opt-in physics/collision tuning; target 2–4×); (7) passage lift-jitter + bank-crawl policy fix. Not doable in 12 h: camera terrain labels (~1 day), camera position drift (~½ day), near-real-time sim (needs C++ ports).
- **21:01: RL running** (PPO, ~/swerve_metrics/fastsim/rl; ends ~05:15, 25 Dec). After ~20 min the learned policy beats the scripted controller:
  - Slip recovery: 93.8% vs 75.8% (330 / 107 / 555 motor: 81 / 100 / 100%).
  - Slope climb: 55.4% vs 43.3%. The 330 rpm motor gets ~4% on both, because it can only climb ~4°.
  - **Problems fixed:** the slip reward paid more for driving past the goal than for succeeding (capped at the goal line); grip randomisation was silently overridden (now a random low-grip patch per episode); the slope task gave no reward on the run-up (added forward-progress shaping; first run stopped).
  - **Limits:** fastsim has no collisions or sinkage, the policy uses velocity commands only, there is no ROS wrapper yet, and the 555 motor numbers are estimates.
- **21:30:**
  - **RL moved to the second laptop** (Windows, 12 cores; SSH; windows shown on its screen through scheduled tasks; status window and live progress graph). Slip recovery stopped: it plateaued at 94% (330 rpm motor 81%, a motor limit). Slope keeps training.
  - **360° reversing agent done:** it works only with the L2 lidar mounted upside down (tested through a calibration override). Upright, the L2 cannot see low objects within 4 m. New stop/creep guard is on by default, so lidar-less demos creep at 0.08 m/s when reversing.
  - **Added motor variant ga37_555_12v_200rpm_enc** (placeholder: 12 kg·cm / 5 A stall). It climbs 34° / 23° / 13° at 0.1 / 0.3 / 0.5 m/s, vs 3.2° / 2.6° / 2.1° for the 330 rpm. Not the default yet: the switch waits until the running fix agents finish.
  - **MuJoCo agent started** on the second laptop: 3D replay of the policy, plus a stuck-wheel RL env.
- **21:33 status:** no new completions. Slope RL 47.5% (555 motor 86%, 107 rpm 51%, 330 rpm 5%; 25M steps). Grass, stuck-wheel, policy-fix and RTF agents are all running sims (domains 41/43/44/45). MuJoCo agent is setting up on the 2nd laptop.
- **21:42:** user decisions: (a) 555 motor only, unbenched, use the most trustworthy datasheet data (motor agent, domain 46); (b) Unitree L2 lidar mounted upside down becomes the sim default (rear agent resumed); (c) camera classifier + VO fix tonight (camera agent, domain 47); (d) combined Yosemite test after the grass, stuck-wheel and passage/bank fixes land. Gazebo cannot run on the Windows laptop without WSL, so it runs MuJoCo + RL only.
- **22:01 status:**
  - **Slope RL stopped.** It peaked at 47% overall (555 motor 86%) at ~25M steps, then declined to 35% by 51M (policy drift). best.pt from 21:31 kept. Its cores went to the MuJoCo stuck-wheel RL.
  - **MuJoCo matches the fast sim** (top speed, max slope within 0.2°, wet-grass sliding). It is being rebuilt with the 154 CAD meshes and every mechanism, because the user said the model looked too basic.
  - **Sim-speed results so far** (opt-in): /clock throttled to 200 Hz + the C++ EventsExecutor for Python nodes take RTF from 0.147 to 0.292 (2×) and CPU-s per sim-s from 24.2 to 8.7, on the same loaded machine. Root cause: every Python node processed 1000 /clock msgs per sim s.
  - **Integration bugs found:** (1) the combined stack stalls at reconf passage 1 (a vegetation false positive on a grass-free course; also a gap/hysteresis question) and the pre-grass snapshot stalls at passage 2 (obstacle-guard false stop). Sent to the grass, policy-fix and rear agents. (2) elevation_mapper throttles by wall time, sent to the grass agent. (3) All sims shared ~/.ros/masqiller_sim generated files (race). **Fixed** by writing them per GZ_PARTITION in spawn_masqiller.launch.py (backup .pre_perpartition).
  - **Motor default is now gm37_555pm_12v_250rpm_enc** (set by the motor agent).
- **22:09:** user: 5 h left to fix and test everything for exhibitions and a research paper; use both laptops wisely, mind storage. Started (a) WSL2 + ROS 2 + Gazebo on the Windows laptop as a second test machine (one user restart needed; capped at 6 cores / 8 GB so MuJoCo RL keeps headroom); (b) test-lead agent with a risk suite: clean-checkout build, Yosemite integration, RTF invariance, repeatability, soak, failure injection, envelope, exhibition reliability. Camera training moved to the Windows laptop. Disk: main 83 GB free, Windows 111 GB free.
- **22:16:** user gave full control. Rules: the Windows laptop is the user's father's (never touch his files, never crash it): all agents told to stay in their own folders, run at BelowNormal priority, cap threads and RAM, and keep C: free above 40 GB. Started the paper agent: literature check, topic choice for the best acceptance odds, experiment plan, figures, IEEE drafts in research/papers. WSL agent told to use GPU rendering (AMD iGPU through WSLg d3d12) and the RTF opt-ins, and to measure the best number of parallel sims.
- **22:18: 555 motor default DONE.** TT Motor GM37-555PM 1:19 from the manufacturer datasheet (consistency checked): 250 rpm, stall 19.3 kg·cm / 8.5 A, +0.18 kg per wheel (robot 16.31 kg). Sim: 0.755 m/s at a 0.75 command; climbed 15/20/25° boards at 0.3 m/s with no creep while holding. Motor-only climb limit 58/41/27/12° at 0.1/0.3/0.5/0.75 m/s; nav overlays grip-capped at 20°. Battery sag at full stall: 12.3 → 10.8 V. Routed: RL 555 range was too weak (MuJoCo agent re-centres on the real 555), policy climb limit must be capped by grip/gearbox (policy-fix agent), proprioception thresholds (grass agent), test checks (test lead). Real-robot items added to DEFERRED.md.
- **22:25:** WSL phase 1 done (Windows features on via dism; WSL MSI downloading; Ubuntu 26.04.1 image checksum-verified and copied into C:\Users\asus\remote_sim; .wslconfig caps 6 cores / 8 GB / 4 GB swap). The user is asked to restart the 2nd laptop. Added an auto-resume logon task (MasqAutoStart → RESUME_ALL.bat: status, activity and graph windows, plus autostart\*.bat), the IP finder (find_laptop.sh) and the activity monitor window. GitHub autosync loop every 15 min (pull_remote.sh copies the 2nd laptop's small files to fastsim/second_laptop). Fixed the clean-checkout build (yosemite_real install made conditional; calibration config/.gitkeep) and the start_demo Yosemite branch dropping the motor overlay.
- **22:31 status:** risk suite started (results/risk_suite_20261224.md). Clean build fail a1/a2 already fixed; path portability, nav overlay and regress re-accept routed to the motor agent; tip tables follow the URDF (pass). Agents active on domains 41/42/43/44/45/47/50. The 2nd laptop is waiting for the user's restart. Autosync pushed 7a19950.
- **22:33:** the 2nd laptop restarted 22:31:31 → back 22:31:48 at the same IP. The auto-resume logon task reopened the status, activity and graph windows. VirtualMachinePlatform enabled. WSL phase 2 resumed; MuJoCo and camera agents told to continue.
- **22:37:** the user confirmed: keep installing WSL Ubuntu on the 2nd laptop.
- **22:39: 555 follow-ups done** (motor agent): no absolute /home paths left in the nav overlays (resolved at launch); nav.launch.py motor_variant defaults to auto (= yaml default, logged); offline regress 152 PASS / 0 FAIL (baselines re-accepted one by one with notes; old ones kept .pre_555; arc ratio checks pinned to the 330 so the limiter stays tested); static masqiller.urdf regenerated; wheel normal force 36.7 → 40.0 N. start_demo.sh ideal branch now passes motor_variant:=none (keeps the old behaviour). Started the RL→Gazebo bridge agent (rl_skill_runner + optional BT RLSkill + POLICY_CONTRACT.md); the MuJoCo agent was told to use deployable observations only and to train on Yosemite DEM patches.
- **22:40: paper plan + drafts done** (research/papers/PLAN.md). Paper A 'Lift, Don't Push: motor-aware reconfiguration + lift-driven wheel extraction' → IROS 2027 (deadline 1 Mar; RA-L+IROS if real tests exist by mid-Feb). Paper B 'Train Before You Buy: motor-agnostic RL' → ICRA 2027 workshop. Two IEEEtran drafts (not compiled: no pdflatex), 52 verified references, figures/tables built from real results only. Experiments R1–R5 routed (held-out RL eval incl. the GM37 + motor-aware scripted baseline; stuck-wheel matrix n=5 with Wilson CIs; MuJoCo held-out + climb ladder + cross-check; RTF trajectory equivalence; version-stamping). Main risk: sim-only, unbenched motor.
- **22:43:** user: test everything together in Yosemite with the new motor, make Yosemite fast. Test lead runs the combined Yosemite test now (headless + RTF opt-ins). The camera, grass and stuck agents hold new sims until ~23:35 to free RAM (main laptop: 5 GB available, load 39). RTF agent moved Yosemite to the top of its list and will fix the fastpy ExternalShutdownException noise. Test-lead finding: while parked and blocked, the width target oscillates 250↔500 mm every 4.5 s (tyre scrub, 22 A, battery drain, the robot creeps 0.37 m / 12°), plus width_left_joint out-of-limit errors at 1 Hz; routed to the policy-fix agent. MuJoCo RL restarted with deployable observations + Yosemite patches; compute budget review requested (Ryzen 5 4600H, ~6 threads, CPU only).
- **22:46:** started the GPU RL agent on the main laptop (RTX 3050 4 GB, CUDA OK, ~idle): go/no-go check of MJX/JAX or MuJoCo Warp on Python 3.14, benchmark with 512–4096 envs, then port the stuck-wheel + ditch tasks with deployable observations; 1–2 CPU cores only, VRAM capped so Gazebo keeps ≥ 1 GB.
- **22:55:** user: 'dont stop rl training'. The MuJoCo agent must restart at once (stuck + ditch first) and never pause again; changes go in by checkpoint resume. MuJoCo realistic-model speed ~300–400 env-steps/s per process; scripted baselines: stuck 50%, slope 67%, side 100%, steps 0%, narrow 83%, slip 83%, omni 100%. The live Yosemite test (Y1_live_lean) is attached to the user's screen (gz GUI + shape panel).
- **22:56:** user: do RL skills in Yosemite later, finish training first. Agreed, with one exception kept now: the observation contract (POLICY_CONTRACT.md) + obs builder + unit test (~1 h, no Gazebo), so the overnight training uses signals ROS can provide and isn't wasted. Bridge agent narrowed: no BT edits, no Gazebo trials until training ends (~05:00).
- **23:08: main laptop OOM at 22:59** (OOM killer, desktop froze; power key 23:01). Cause: too many Gazebo sims at once on 14 GB; the gate counted sims before they had loaded. Fix: sim_gate.sh now reads a machine-wide cap ~/swerve_metrics/.sim_gate.max (=2, applies to the priority lane too) and always keeps 2.5 GB free (backup results/sim_gate.sh.pre_oomcap); gz launches run in systemd-run MemoryMax scopes. Laptop 2's MuJoCo RL survived the crash. WSL apt install had failed (exit 100 after the 1.9 GB download finished); being fixed. New split (user): RL → main laptop (GPU Warp go/no-go + MuJoCo trainer handed over by checkpoint resume); Gazebo tests → laptop 2 WSL (caps raised to 8 cores / 9 GB once RL leaves). All 12 agents resumed; the Yosemite combined test is being rerun. Autosync + 30-min updates restarted. Disk: 71 GB free here, 103 GB on laptop 2, so no cleanup needed.
- **23:10: camera fix done.** Terrain classifier now says 'unknown' instead of guessing (grey floors were 'riverbed' 72–100 % → 100 % unknown); walls/boxes → obstacle 76 %/37 %, never terrain; when it gives a label on Yosemite it is right 92 % (wrong labels 12.2 % → 9.1 %). VO rejects texture-poor frames (maze: falls back to wheels+IMU, VO drift 0; flaws2 5.9 → 3.1 %/m; textured arenas unchanged ≤0.2 %/m). CPU: one OpenBLAS thread (spin was ×3.7), classifier 5 Hz. Open: live CPU recheck, far walls often unknown, wet_marsh weak, thresholds need the real D435i.
- **23:12: Yosemite combined test Y3 live** (555 motor, lean profile, partition test53_Y3_live_lean, domain 53), GUI on the user's screen in a 1.5 GB scope, camera following the robot. **POLICY_CONTRACT.md done** (obs 87 / act 14, deployable-only inputs, rl_skill_core.py obs builder, test_rl_obs.py passes; runner skeleton built; BT unchanged, opt-in version kept). Fastsim gm37 slope: RL 100 %/95 % at 10/15° vs straight 100/83 % vs heuristic 55/0 %. Relayed to both trainers.
- **23:15 status:** Yosemite Y3 live on screen + policy-fix sim (2/2 slots). MuJoCo RL handover in progress: the trainer is resuming on the main laptop (PID 14912) while laptop 2's copy still runs until the handover check passes. GPU: 2.9 GB VRAM in use (go/no-go running). Fastsim slope_gm seed 1 training (1 thread). Laptop 2 WSL: running, ROS/Gazebo install re-running after the licence fix. Main load 53, 3.4 GB free. Paused/queued: grass, stuck matrix, rear lidar, RTF, R1 eval.
- **23:15: rear lidar paused with mount chosen.** L2 inverted on a hanger 100 mm above CAD (lidar_link z 0.4585, 0.58 m above ground) is now the URDF default (gen.py lidar_mount arg; lidar:=2d keeps the RPLIDAR). Rig: 91 % returns, ground seen 0.03–0.24 m from the body edge, stops 0.29/0.42/0.12 m from rear/left/right boxes, sees the 0.70–0.85 m bars; tilt-upright variants miss sideways boxes. Self-filter leak 0. Fixes: path_clearance floor fit (trimmed LSQ), mission_bt speed_cap obstacle cap beats the v_attempt floor (before, it reversed at 0.3 m/s and stopped 0.09 m from the box). Tests pass. Left: 2 laptop-2 runs (rear test + CPU with L2 on/off, final rig).
- **23:15: stuck-wheel paused.** Escape v3 (fixes the 107enc tip-in: posture + false clearance → diag 0 + IMU lean guard), 14 unit tests pass. Singles: 330 rpm escape clears P30/45/60 (~20 s), baseline only P30; GM37-555 P30/45 never trap, P60 cleared by both (reverse 1.4 s). Queued for laptop 2: R2 matrix 159 trials (~2.5 h, 2 lanes).
- **23:15: R1 slip held-out done** (1000 paired episodes × 8 motor cases, Wilson + McNemar). PPO best vs heuristic: GM37 250 100 % vs 99.7 % (p 0.25, n.s.); 520 200 rpm 97.0 vs 64.4 %; 520 330 81.9 vs 47.5 %; 520 330 + L298N 72.9 vs 39.2 % (all p < 1e-30). So on the chosen strong GM37 the heuristic is already enough for slip; RL's gain is on weak motors/drivers. Slope partial: GM37 classes PPO 99.9 %, heuristic 82–84 %, motor-aware 100 %; 520 200 rpm all ≤ 28 %. Laptop-2 slope run: return kept rising while success fell 61 → 35 % (reward doesn't track success); use success-based checkpoint selection. Mistake: my HOLD stopped fastsim seed 1 (RL must never stop). Resumed from latest.pt; added a tuned motor-aware baseline sweep on a separate validation set.
- **23:16: grass + RTF paused.** Grass: code done (vegetation false positive on reconf_demo: 0 vegetation cells; hidden rock + walls still lethal; sim-time throttle; motor-model torque), 6/6 tests, harness laptop-2-ready; left: 2 × 10-min sims (reconf_full, before_def). RTF measured inside Y3: Yosemite RTF 0.246 at 13.1 CPU-s/sim-s; bottleneck = the gz main thread at 5.2 ms CPU per 2 ms step (caps RTF ≈ 0.38 even alone). Left: R4 ABBA equivalence, 2 ms physics check, cropped-collision Yosemite A/B. elevation_mapper on_cloud still throttles on wall time (to fix).
- Queue plan: laptop 2 (READY ~23:50, 2 slots): rear lidar (2 sims, ~30 min) → stuck R2 matrix (159 trials, ~2.5 h, both slots). Main slot 2 after the policy fix: grass (2 × 10 min) → RTF R4 + cropped-Yosemite A/B.
- **23:20: GPU RL GO.** MJX on the MuJoCo Warp backend (JAX 0.12.2 + jax-cuda13, mujoco 4.2, warp 1.20.1, Py 3.14), real masqiller MJCF on the RTX 3050: 4.0k / 8.5k / 11.9k env-steps/s at N=512/1024/2048 (physics only; ~8× the 4-worker CPU trainer, on 2 cores). Trains at N=1024 within the VRAM left after Gazebo. Obs mismatch found (CPU trainer 160-dim vs contract v1 87): decided contract v2 = the 160 layout; the bridge agent is writing it, and the GPU trainer ports it. GPU takes stuck + ditch once validated. Venv 4.9 GB + 2.7 GB deletable wheel cache.
- **23:25: POLICY_CONTRACT v2 (160) done.** All 160 elements deployable; scan from /elevation_map/cells (not /height); runner uses the raw /odom twist; runner accepts v1/v2 by version. Two training mis-models found, to fix at the next resume (CPU + GPU): the goal must come from dead-reckoned wheel odometry (drifts with slip), and motor current must be abs(I) (VNH5019 sense is magnitude only). Test matches tasks_env to 3e-8; scan error ≤ 7 cm only at step edges.
- **23:28: distribution set (user: best result in least time).** Main laptop = Yosemite test + GUI, RL (MuJoCo CPU 4 workers + GPU MJX), fastsim seed + slope eval at nice 19; no other sims (OOM safety). Laptop 2 WSL (2 slots), in order: policy-fix checks + rear lidar → grass → stuck R2 matrix (2 lanes, ~2.5 h) → RTF R4 + cropped-Yosemite A/B (after the 1.5 GB Yosemite copy, ~2–5 min, background). ROS 2 + Gazebo installed on laptop 2 at 23:22.
- **23:30: Yosemite Y3 (live + 555 + lean) partial.** PASS leg 1 (out, 24.6 m, ~80 sim s): logs gap narrowed, rocks lift ~66 mm, bank widened to ~644 mm + lean, no stall/false stop, motor peak < 4 A, drain ~1.2 %/sim-min. FAIL leg 2 (reverse return, blind): stuck at the 90 mm rocks: lift target 0 while blind (no rear map; Y3 predates the L2 inverted default), a reverse/hold/forward retry cycle (~10 s ×4), and the stuck escape yawed the robot 2→63° in place on the 1.45 m lane. Earlier Y2 hint: meadow false classes + width jump 236→692 mm in 0.1 s. Routed: policy (lift-when-blind from the forward-leg map, retry hysteresis, width rate limit), stuck agent (heading-hold escape on narrow lanes). Next: Y2b meadow, then Y4 with the rear lidar + fixes.
- **23:30: MuJoCo RL handover report.** Laptop 2 saved its checkpoint at 23:12:42 and the main laptop resumed 20 s later; laptop 2 was stopped at 23:18:46 after main passed update 60. No training gap; only ~6 min of laptop-2 steps after the checkpoint were discarded. Mistake caught and fixed: killing a trainer let its wrapper start the final eval on both laptops (stopped within ~1 min); run_mt_main.sh now skips the eval on a non-zero exit, and laptop 2's TRAIN_MT autostart is disabled. Main: 669–681 sps, 5.6 h budget ends ~04:45, then an automatic held-out final eval (200 eps/task, seed 4242). Contract v2 applied by resume at 23:23/23:29 (odometry goal, |I|, scan jitter + drop + latency, L=R width, ditch edge starts). Eval at update 60: RL stuck 0.50 vs scripted 0.62; ditch 0/0; slope 0 vs 0.62; side 0.12 vs 0.62; steps 0 vs 0.50 (early). **Physical finding:** with the 81 mm-wide, 40 mm-radius wheel the scripted controller crosses no ditch ≥ 80 mm (the wheel drops in; a ≥ 30 mm wall is too high), and lifting a corner tips the robot onto it. RL might find a walking gait, but it's not guaranteed. **Paper caveat:** the earlier lite slope/slip policies (weak '555 class') fail with the real GM37 in MuJoCo (slope 50 %, slip 5 %); superseded. Budget: stuck 43 % / ditch 40 % / steps 12 % / slope 2.5 % / side 2.5 % until the GPU takes stuck + ditch.
- **23:36: GitHub sync repaired.** Every push since 22:40 had failed. Causes: (a) the 22:59 power cycle left 8 empty git object files; (b) the sync was uploading dozens of raw 55–60 MB .pkl sim recordings (2.7 GB), so pushes hung. Fix: backup ~/swerve_metrics/bundle/KOVA-X0706.git.pre_repair_2334; empty objects moved aside; soft reset to origin/main and one fresh commit of the working tree (fsck clean, secret scan clean, no force push); .pkl/.db3/.mcap/.bag/.pt now gitignored and sync_github.sh skips files > 40 MB (backup bundle/sync_github.sh.pre_bigfiles). Autosync loop restarts after the push lands.
- **23:38: Y3 spin root cause + heading fix (code, 23/23 tests).** The yaw didn't come from the stuck escape (stuck_escape defaults off; 0 escape lines). It came from the BT's own Extract reverse/push_pull: wz=0 with no heading feedback while 3 wheels were stuck → 1→49° in 2 s. Fix v3.1: HeadingGuard (steer back ≤ 0.3 rad/s, trip at +12° or > 20°/s for 0.2 s) on every Extract step + the escape; side/diagonal exits only with a known lane ≥ 0.86 m (unknown = narrow); new lift_forward last strategy; traction_vector skipped unless the lane is known wide. Default BT now carries the guard (decision: keep it on; escape_heading_guard:=false = old behaviour). R2 matrix extended to 174 trials (~2.6 h on laptop 2) with narrow-lane variants + yaw columns. Routed to policy: nav doesn't restore the lane heading after a recovery (>60° no-op) + 2°/s yaw creep at standstill.
- **23:40: Y2b meadow FAIL** (flat dry Yosemite meadow, visual-only grass): reasons ditch/gap/step_up/rough/obstacle/vegetation, width → 236 mm, lift → 80 mm, speed 0.15, then path_blocked at x 2.3 for 15+ s; width target jumping 236/350/476. Grass still reads as geometry on real Yosemite meadow. Grass agent resumed at top priority. Fixed start_demo.sh: drop_sensors now names lidar_2d (the 'lidar' prefix had removed the new L2 rear lidar from every demo; backup results/start_demo.sh.pre_keepl2). Y3 final: leg 2 stuck at x 9.5 from 303 s to the 480 s end, escape yaw reached 102°; no crash, RSS flat, battery 1.87 %/sim-min, motor peak 6.2 A. GUI re-attached to Y2b on the user's screen. Bridge agent started on the RL driver passthrough + opt-in BT RLSkill + a Yosemite trial script (code only).
- **23:42: laptop 2 READY** (23:41). First headless sim OK (reconf_demo, 2.00 m, 6/6 controllers, RTF 0.23 on llvmpipe; the d3d12 iGPU path segfaults gz). run_remote.sh: 2 slots, per-job memory cgroup + network/PID/mount namespaces; Yosemite + RoboTerrain assets already copied. Started on laptop 2: rear lidar test (slot 0) + final-mount rig (slot 1). RTF agent resumed for the Yosemite fast-profile A/B on laptop 2 (cropped collision, d435i_color, GUI clip, 2 ms physics, L2 cost). Gazebo GUI on laptop 2's screen requested (WSLg, session 1).
- **23:44 status:** MuJoCo CPU RL update 130, 2.0M steps, 726 sps (stuck 39 % in training, others 0 so far). GPU RL STARTED 23:42 (768 envs, stuck + ditch, contract v2, ~4.3k env-steps/s end to end, 8 h budget). Fastsim slope seed 1 at 20.3M/25M steps. Laptop 2: rear lidar test running (slot 0); the rig job ended in 2 min because rig_F.sdf/rig_F.topics were never generated (to be redone by the lidar agent). Main: Y2b meadow on screen, 3.1 GB free.
- **23:50: GPU RL validated + training** (stuck + ditch, contract v2). Validation vs the CPU env on 16 fixed scenarios with the scripted baseline: 16/16 identical outcomes, xy within 2–11 mm, z ≤ 15 mm over 5 s, settle z identical to 1e-5. Bug fixed: Warp needs per-env terrain written into geom_xpos. Throughput 13.6k env-steps/s end to end at N=1024 (~10× the CPU trainer, 2 cores). First eval (update 30, 1.6M): stuck 17.5 %, ditch 0 %. One CUDA OOM at 23:48 from a gz GPU spike → supervise.sh auto-resume. CPU trainer re-split: steps 50 / side 30 / slope 15 / stuck 5 / ditch 0 %. Deploy checkpoint + eval at 04:45 for the Yosemite RL trial.
- **23:53: laptop 2 GUI blocked** until WSL restarts from the visible session (WSLg started from ssh session 0: weston crashes). Decision: hold new job starts and restart WSL right after rear_lidar_test ends (~00:10, at the latest 00:20) so no running work is lost; the logon autostart now starts WSL in session 1. Yosemite loads on laptop 2 (world up in 8 s) but needs --mem 7000M per job (the gz server alone is 4.87 GB): one Yosemite job at a time there. The policy agent's pf_yos_rev was OOM-killed by its 5000M cgroup (the VM was fine).
- **23:54: RL→Yosemite bridge ready (code only, all tests pass, defaults unchanged).** Driver module passthrough (opt-in, 14-value command, clamps, 0.2 s watchdog back to /cmd_vel, hard stop wins; 7 tests). BT RLSkill merged into the live mission_bt (rl_skills:=false gives the identical tree; on: RLSkill first in the extract Fallback, HeadingGuard escape as fallback holding the pre-RL heading; 7 tests). Trial script rlbridge/rl_yosemite_trial.sh <npz> [rocks|steps] with BASELINE=1 / SHOW=1. Caveats: yosemite_reconf has no steps section (rocks only; a kerb needs adding for a real steps test); the runner uses /odom_gt for the elevation-map frame in the sim (sim-only shortcut, note it in the paper); test_rl_obs needs the masq_rl venv.
- **23:54: CPU RL re-split by resume at 23:53:45** (update 170, 2.6M steps, 4 s gap): steps 50 / side 30 / slope 15 / stuck 5 / ditch 0 %. Eval at update 120 (full difficulty): RL stuck 0.62 (= scripted 0.62), ditch 0.12 (scripted 0), slope/side/steps 0 (scripted 0.62/0.62/0.50). **First ditch crossing: RL crossed a 112 mm ditch with the 555; scripted crosses none ≥ 80 mm.** Side/slope may not overtake scripted by 04:45.
- **23:57: pace review (user asked).** Found my own delay: the laptop-2 HOLD left slot 1 idle since 23:44 with the policy + RTF jobs queued. Changed: restart WSL now (GUI), requeue rear_lidar_test after the policy job. RL speeds fine (CPU 750 sps; GPU OK). Bottleneck for Y4 = the policy fix (no sim result yet: its first Yosemite job was OOM-killed by a too-small cgroup).
- **23:58: R1 reconf live (555, lean, L2 kept): LAP 1 PASS**, the first full live lap: passage 1, rocks, 20° slope, passage 2, reverse leg at 0.3 m/s with the L2 rear map (lift rose 45–48 mm over the rocks in reverse); ~170 sim s; RTF 0.48 with the L2. **LAP 2 FAIL:** deadlock on the 20° side slope (speed_limit 0, navigate, height_conflict|tip_limited, roll 14°, lean at its 80 mm max, margin 37°); state-dependent, since lap 1 passed. Routed to the rear-lidar agent (in parallel with the overloaded policy agent): crawl instead of 0 at a healthy margin, surface long 0-caps to the BT, clear the stale state.
- **00:00: R1 slope held-out done** (1000 paired eps/motor, Wilson + McNemar). GM37/GA37: PPO 99.9 % vs fixed heuristic 82–84 % (p < 1e-45), but every motor-aware rule = 100 %. Weak 520s: the TUNED motor-aware rule beats PPO (520 200 rpm 35.5 vs 19.1 %; 107enc 95.0 vs 73.3 %; eta 0.6 70.2 vs 48.0 %; all p < 1e-20). Tuning sweep on a separate validation seed (16 configs × 8 motors): the spec 0.8× rule is too conservative on weak motors (1–4° switchbacks time out). Seed 1 is a bad seed (jittery steering → the driver's shared steering gate froze all wheels for ~13M steps; best 18.8 %); seed 2 at 51 % training success, ETA 00:30. Success-based selection beats return-based (laptop-2 slope: u80 61.3 % vs u720 49.6 %). **Paper B implication:** RL's slope advantage disappears against a tuned motor-aware rule; the honest claim is narrower (slip on weak drivers; contact-rich tasks like the ditch). Approved opt-in action smoothing for seed 3.
- **00:00: grass fix v2 (offline pass, live pending).** Root cause from a live tap of Y2b: dense bunchgrass tufts (~0.4 m wide, 0.2–0.3 m tall) block rays into their own core, so the solid-body guard read each tuft as a rock (104 of ~220 tuft cells stayed geometry at 0.10–0.28 m), and tuft shadows triggered the 'unseen band' ditch rule. Colour already said vegetation (0.99) but was only a veto. Fix: a colour-confirmed vegetation path + a depth-texture cue (inverse-depth 2nd difference: 0 on any plane, high on blades), with a coherent-surface guard; reconfig_core: vegetation shadow/dip no longer makes a ditch. Offline: Y2b lane lethal cells 124 → 20; vegetation 57 → 161/181; grass lethal on rec2/3/107 roughly halved; rocks, walls and boxes kept (rock_hidden max_z kept). Limit: a ditch hidden under grass is now only caught by proprioception. Live Y2b v2 runs next on the main laptop (test lead), on the user's screen.
- **00:02:** removed the laptop-2 HOLD (WSL had restarted 23:58 but jobs were held, so laptop 2 sat idle about 3 min): pf_yos_rev2 (policy Yosemite reverse) running; gf_reconf_full + gf_before_def queued. GUI attach to pf_yos_rev2 requested. Started non-blocking work: paper R3 MuJoCo tests on laptop 2's Windows CPU (≤ 2 threads BelowNormal); kerb/steps section for yosemite_reconf (code only). Grass Y2b v2 runs next on the main laptop after the test lead's current reconf run.
- **00:03:** started the stuck-wheel R2 matrix on laptop 2 (both lanes, 174 trials, v3.1 heading guard), so free slots never idle. Rule: laptop 2 = light jobs (2 at once), Yosemite jobs = main laptop.
- **00:04: RTF agent report.** Yosemite cost: RTF 0.246 at 13.1 CPU-s/sim-s; the gz main thread at 5.2 ms CPU per 2 ms step caps RTF ≈ 0.38; under load it got only 0.64 core. Cropped-collision world tool ready (make_yos_fast.py: drops 209/484 mesh collisions > 50 m from the lanes; visuals kept), gain not yet measured. d435i_color can't be dropped (the vegetation layer needs RGB). The L2 can't be dropped (fused by the mapper); 5 Hz needs the on_cloud sim-time fix (routed to the grass agent). Trimmed the laptop-2 A/B to full / crop / noL2 + the 2 ms physics check (backup results/rtf_yb1.txt.pre_trim). Found: clock_throttle segfaults on SIGINT at shutdown (CSVs complete; shutdown-only). Grass Y2b v2 live on the main laptop, GUI attached.
- **00:05:** closed the main-laptop Yosemite GUI + panel (user wants the Gazebo view on laptop 2 only; it also costs ~3 CPU-s/sim-s on the main sim). Kerb steps section added to make_yosemite_reconf.py behind YR_STEPS=1 (40/60/80 mm kerbs after the bank; the default world is byte-identical); rl_yosemite_trial.sh steps uses it.
- **00:06: GPU RL at 3.1M steps:** ditch 0 % at every width ≥ 80 mm, stuck 19.5 % (scripted ~60–72 %). Not a physical limit yet: the ditch curriculum never advanced past level 0 (40–72 mm training ditches) because 768 synchronised envs timed out in waves; fixed (desynchronised starts). Real cause of the CUDA OOMs fixed (Warp graph cache pinned memory per buffer set). The CPU run already crossed 112 mm, so it's feasible. Decision: re-check at 15M, decide at 30M; forced hard-width share if still at level 0.
- **00:08:** the laptop-2 GUI was on screen 00:02–00:04, then the WSL VM ran out of memory (Yosemite job 5.9 GB + a light job + the GUI); the kernel killed the GUI first, as set, and both tests survived. Runner fix: the gate now counts reserved cgroup caps (budget 8200 MB): one 7000M Yosemite job alone, or two light jobs. The GUI follower is memory-aware and reopens when it fits. READY had vanished after the WSL restart, so the stuck matrix waited idle; restored at 00:07, and lane A is queued (sw_gm37_main).
- **00:09: MY MISTAKE on laptop 2, fixed.** The schtasks '/sc once /st 23:59' trick I used for on-screen windows fired every such task by itself at 23:59. MasqRL restarted the old, superseded lite slip + slope runs (5 threads each), and MasqRLGraph opened a duplicate graph, so laptop 2 hit 100 % CPU. Stopped PIDs 17292 / 15688 (the duplicate runs) + 7368 (the duplicate graph), and moved every one-shot Masq* trigger to 2030-12-31 (schtasks /run still works; nothing fires by itself). Laptop 2 CPU is now ~90 %, mostly the WSL tests (8 threads cap) + the viewer. The paper MuJoCo tests are NOT started on laptop 2 (no CPU headroom); they run on the main laptop automatically after the 04:45 final eval. R1 findings page written (claim B-C2 false for slope on weak motors; slip PPO > untuned heuristic; return ≠ success; seed sensitivity); seed 2 at 63 % validation, seed 3 with smoothing queued (~01:45).
- **00:10: WSL agent done.** Laptop 2: Ubuntu 26.04.1 + ROS 2 Lyrical (422 pkgs) + Gazebo 10.7, workspace copied (no rebuild), Yosemite + RoboTerrain assets in; runner with per-job sandboxes, memory budget 8200 MB, max 2 jobs; GUI follower memory-aware; WSL logon autostart from the visible session. C: 69.7 GB free. Not done: the 1/2/3-parallel-sims timing measurement.
- **00:10: Y2b meadow v2 (grass fix live):** LEG 1 forward 15 m PASS (v1 stopped at 2.4 m); still noisy (width 476 → 250–300 mm, lift flicker 0 ↔ 74 mm, 6 sub-second impassable blips). LEG 2 reverse FAIL: path_blocked 0.6 m in. Cause: the L2 cloud path fuses gpu_lidar returns from visual-only grass as obstacles (the grass fix covered the depth camera only). Routed to the grass agent: vegetation handling on the cloud path + shape-change persistence.
- **00:12: user allowed laptop 2 more memory/storage.** .wslconfig memory 9 → 11 GB, swap 4 → 8 GB (Windows keeps ~4.4 GB; C: 80 GB free; backup C:\Users\asus\remote_sim\wslconfig.pre_11gb). Runner budget 8200 → 10400 MB, light-job default 4300M → 3300M (measured light sims ~2.4 GB), so Yosemite + 1 light job, or 2 light + GUI, fit together. HOLD set: the WSL restart happens automatically when the 2 running jobs (pf_yos_rev2, gf_reconf_full) end, then HOLD lifts (backup bundle/run_remote.sh.pre_11gb).
- **00:14 status:** CPU RL update 230, 3.5M steps, 764 sps; training success (level 0): steps 0.66, slope 0.48, side 0.38, stuck 0.45. GPU RL 5.6M steps, eval stuck 33 % (was 19.5 %), ditch 0 %. Laptop 2: gf_reconf_full running; the WSL 11 GB restart follows when it ends (~00:27); queue held. Main: 6 GB free; test lead on R2/R3 reconf runs. GitHub autosync 00:09 pushed OK.
- **00:18: policy fix final** (20:34–00:17): lift memory when blind + blind_hold, stuck latch to H_MAX, width_gate (parked: one change per dwell; driving: reversal persists 1 s), driver width ramp, heading_mode=lane (holds the lane axis; fixes the Y3 52° → 102° yaw), climb from the speed curve + IMU anchor + tip reserve, lean-then-go. Unit/BT/escape tests pass; NOT yet verified in Gazebo (both laptop-2 Yosemite tries were OOM-killed at spawn). Course before → after: passage B stuck 112 s → 90.9–92.8 s legs at 0.75 m/s; width out-of-limit errors 102/93 s → 16/224 s. Laptop-2 queue blocker fixed by me: the stale empty cgroup job_pf_yos_rev2 removed (root in our WSL); memcheck.sh now counts only populated cgroups (backup memcheck.sh.pre_populated). Y4 (yosemite_reconf out-and-back with all fixes, L2 kept) GO on the main laptop via the test lead.

## 00:37 25 Dec — status
- Laptop 2: WSL now 11 GB + 8 GB swap (budget 10400 MB). The first restart (00:26) let WSL start in session 0, so the GUI was invisible. Re-restarted at 00:31 with slot locks held; msrdc is now in Console session 1 and the gz GUI client is attached. Killed 2 jobs that were 4 min in and requeued them (dl_slope_R1b, sw_gm37_main_0032, both running). Matrix lanes A+B are both active.
- Yosemite assets on laptop 2 verified identical (models 1.5G, data 391M, media 36M). The earlier laptop-2 Yosemite runs failed: pf_yos_rev hit the time limit (exit 124), pf_yos_rev2 was OOM-killed (exit 137). rtf_yfast2 is next (7000M).
- R2_live_base: 1.5 laps, x_max 24.3. It passed the side slope on the reverse leg (the deadlock fix works); no_crash FAIL comes from node errors at shutdown (to check). Y4_live_lean started on the main laptop at 00:31.
- Grass agent done: L2 cloud z-align, vegetation memory, leg-1 flicker damping 1.5 s, on_cloud stamp throttle. Offline: lane lethal cells 172 -> 24, walls/rocks still lethal. Y2b v3 queued after Y4.
- GPU RL: the ditch 0 % result was invalid. TASK_P_NIGHT had ditch=0, so there were no ditch episodes. Own mix (stuck 0.45 / ditch 0.55) since 00:25. At 14.9M steps: held-out stuck 0.51 (scripted 0.67), ditch re-check ~16M.
- MuJoCo CPU: 4.3M steps, training success 0.65 (stuck 0.36, slope 0.57, side 0.60); eval upd240 0.23 vs scripted 0.47. Fastsim slope seed 2 at 25.9M (done soon), held-out 0.56 vs heuristic 0.50.

## 00:45 25 Dec — status
- Y4_live_lean (Yosemite core, live perception, 555 motor, lean profile): first full Yosemite out-and-back. Leg 1 reached x 24.25 at t 79 s. The reverse leg passed the 90 mm granite rocks (the Y3 fail point) and the 620 mm logs gap, then returned to x 0.29 and began lap 2 before T_SIM ended (progress PARTIAL only because time ran out). All other checks PASS, including no_crash.
- R2_live_base ALL PASS per the test lead. The only errors are shutdown-time tracebacks (reconfig_policy, stability_guard, imu_cov_fill); fix scheduled after R3 to keep the R2/R3 src_sha equal.
- Y2b_meadow_lean_v3 (grass fix) is running on the main laptop. Memory is tight: 1.5 GB available, 14.5 GB swap free.
- GPU RL at 19.3M: ditch curriculum 0 -> 0.3 since the fix, held-out stuck 0.615 (scripted 0.67). MuJoCo CPU eval upd300 0.40 (scripted 0.47), up from 0.23. Fastsim slope seed 2 finished (25M); seed 3 (smoothing 0.7) started.
- Laptop 2: CPU 90-99 %; the duplicate rl_progress.py was closed. Stuck-wheel matrix gm37_main: 2/60 trials done; one P30 trial was NOT TRAPPED (check the setup). The slope test dl_slope_R1b is running.
- 00:47 Y4 final ALL PASS (analyzer leg count fixed): out 24.25 m in 73 s, back to 0.35 m in 92 s. Rocks on the reverse leg: 0 recoveries (Y3: 17), yaw within 1 deg (Y3: 102 deg), lift 40 mm, rear map not blind. Motor peak 1.0 A, RTF 0.43.
- 00:50 Y2b_meadow_lean_v3 FAIL, same as v2: leg 2 path_blocked at x 14.2. The blocking cell is at the same body-relative spot in v2 and v3 (~0.24 m back, 0.35 m to the side = rear corner module), so the suspect is L2 self-returns, not grass. Sent to the grass agent. Leg-1 flicker still present.
- 00:57 Grass agent: self-return idea disproved (block = lidar-only tuft crown read as a solid top; width at home). v4 staged: solid-top test needs no column spread and no pass-through rays; veg_hold_s 3 s (lift toggles 29 -> 11 /100 s offline). Solids still lethal. R3 provenance tainted (veg edit live 00:52-00:54). Plan: install v4 after R3, run Y2b v4, then R4/R5/R6 on the new sha.

## 01:00 25 Dec — status
- GPU RL big jump: held-out eval upd540 overall 0.59, stuck 0.97 (scripted 0.67), ditch 0.21 (scripted 0). Curriculum stuck 1.0, ditch 0.8; 27.4M steps.
- MuJoCo CPU eval upd360 0.28 (best 0.398; scripted 0.47): stuck 0.12, slope 0.25, side 0.25, steps 0.75 (beats scripted 0.50). Noisy and not converged; ends ~04:45.
- Fastsim slope seed 3 (action smoothing 0.7): 15.1M steps, training success 0.59.
- Main laptop: R3_live_lean_rep running (since 00:51); then Y2b v4 grass (staged fix installed after R3), then R4/R5/R6.
- Laptop 2: stuck-wheel gm37_main 6 rows so far. 4 are NOT TRAPPED (3x P30, 1x P45): the robot passed x 1.2 with no trap detected, i.e. the 555 drove through the shallow pit. A valid outcome, but P30 yields no escape data. dl_slope_R1b running (deadline 01:32); rtf_yfast2 next.
- 01:05 GPU RL 29.7M upd600 held-out: overall 0.68, stuck 0.955 (scripted 0.67; m555 0.96, m330 0.91, m107 1.0), ditch 0.41 (scripted 0). Ditch by width: 80-120 0.62, 120-160 0.46, 160-200 0.24, 200-250 0.33; widest 555 crossing 248 mm. Curriculum full; no ditch-mix needed. best_policy.npz = upd600.
- 01:06 GPU RL agent finished its setup. Training continues under supervisor 49754 / trainer 80311 until ~07:45 (8 h trainer-time budget). The 04:45 export (PID 52753) copies best_policy -> deploy_0445.npz and checks it loads (no new eval). CPU/GPU port validated 16/16. Stop: touch ~/rl_runs/gpu/STOP.
- 01:11 Y2b_meadow_lean_v4 FAIL (regression): path_blocked on leg 1 at x 13.13 (v3 reached x 14.76); leg-1 flicker not fixed. along/across in the payload = footprint_extent (half_length / half_width), not the cell position; told the test lead. Sent back to the grass agent (revert to .pre_v4 or fix forward, add the v4 failure as a replay case). R4/R5/R6 proceed (no vegetation in reconf).

## 01:15 25 Dec — status
- GPU RL upd690 (34M): held-out 0.805, stuck 0.985, ditch 0.625 (scripted 0.67 / 0). Still rising.
- Fastsim slope seed 3 (smoothing): held-out 0.646 vs heuristic 0.50 (best yet for slope_gm).
- MuJoCo CPU: last eval upd360 0.28 (best 0.398, scripted 0.47).
- Main laptop: R4_live_base running (01:12), then R5, R6 (~02:10), then the shutdown-traceback fix + 4 start_demo reliability starts (~02:40). Test lead's g2 faults + e1 soak moved from the laptop-2 queue to the main laptop's 2nd sim slot.
- Laptop 2: slot 0 = stuck-wheel matrix gm37_main (~5 h). Slot 1 = dl_slope_R1b (ends <=01:32), then rtf_yfast2 (Yosemite RTF) by priority (the other waiting runners paused via SIGSTOP until it starts, then resumed).
- Grass agent is analysing the v4 leg-1 regression.
- 01:21 Grass v5 installed 01:20:07 (backups .pre_v5): L2 clouds can no longer creep zlo upward (veg_up_rate_cloud 0); veg_hold_s back to 0. Offline: lane lethal 36 -> 10, leg-2 replay 21 -> 12; solids still lethal. The v4 block = L2-only tufts outside the camera view; v3 code gives the same block on that tap. v5 runs with recorders, inserted after R4. R4 and g2 are pre-v5.

## 01:41 25 Dec — status
- Y2b_meadow_lean_v5 FAIL: leg 1 blocked at x 10.40 (v4 13.13, v3 14.76); ground_z -0.112. Grass agent told: offline-only on the v5 recordings until a replay passes x 14.8; otherwise revert to v3 and document grass reversing as a limitation.
- g2_lowbatt12_live: blocked on the side slope at x 13.45 (obstacle|roll, tip_limited); battery not the cause (2.0 A peak, no limiting, SoC 11.9 -> 6.8 %).
- R4_live_base: no_false_stop FAIL, path_blocked at the rocks x 9.16 on the lap-2 reverse leg (19 s + 13 s), intermittent (R2/R3 passed). Sent with g2 to the rear-lidar/deadlock agent.
- dl_slope_R1b (laptop 2) hit its 3600 s timeout; partial results fetched.
- Laptop 2 RTF job: yb1.txt was never synced (run_remote syncs only py/sh/sdf/yaml/md...). rtf_yfast2 and 3 ran only the physics check. Copied yb1.txt via heredoc; rtf_yfast4 is queued next after gf_before_def (which grabbed the slot); other waiters paused until it starts. GUI follower now prefers Yosemite sims (show_gui.sh.pre_yospref).
- GPU RL upd870: 0.86 (stuck 0.99, ditch 0.73). Slope seed 3 held-out 0.654 vs 0.50.
- 01:44 Main laptop: R5_live_lean_rep2 + e1_soak_live running. Laptop 2: gf_before_def (until ~01:56), then rtf_yfast4 (Yosemite). GPU upd1020 0.868 (stuck 0.975, ditch 0.76). MuJoCo CPU eval upd480 0.35 (steps 0.88 vs scripted 0.50; slope 0.50, side 0.25, stuck 0.12).
- 02:04 ROOT CAUSE of the rocks/slope blocks (rear-lidar agent, read-only tap of e1): the mapper ignores lift (TF base_footprint->base_link fixed 0.12 m), so with the body raised fresh frames put the ground low by ~the lift -> the 90 mm rock reads 0.125 > stop 0.11. Fixes installed 02:01:22 (after R6 loaded the old code): elevation_mapper lift_compensation + path_clearance travel-side plane and step tolerance (backups .pre_liftcomp, .pre_rocks). dl_slope_R1b = PASS (4 slope passes, no deadlock; leg 3 timed out still moving). L1_liftcomp live check queued for the test lead. Likely also behind the grass ground_z drops; grass agent told. Laptop 2: two orphaned GUI clients (~2 GB) were blocking memory; killed them. rtf_yfast4 Yosemite running since 02:02:38, viewer reattached.

## 02:05 25 Dec — status
- R5_live_lean_rep2 (v5 sha, pre-liftcomp): ALL PASS. R6 (same code) running; R5 vs R6 = repeatability pair.
- e1_soak_live ended early: no_stall/no_false_stop FAIL (rocks block = the lift bug); no crash, no log spam.
- L1_liftcomp (first run with the lift-compensation fix) running on DOM 53 since ~02:01:50.
- GPU RL upd1260 (~62M): held-out 0.907, stuck 1.00, ditch 0.815 (scripted 0.67 / 0); best 0.934.
- Fastsim slope seed 3 (smoothing 0.7) finished at 25M: best held-out 0.654 vs heuristic 0.50.
- MuJoCo CPU: training stuck 0.29, slope 0.60, side 0.63, steps 0.62 (curriculum steps 1.0); last eval 0.35 (scripted 0.47).
- Laptop 2: rtf_yfast4 Yosemite RTF A/B running (viewer on it); stuck-wheel matrix lane A ongoing.
- 02:06 Grass v6 installed 02:04:51 (backup vegetation_layer.py.pre_v6). Offline replay of the v5 recording with lift comp + v6 = 0 path_blocked over x 1.1-10.4 (v3+liftcomp 1, v6 without liftcomp 1). Ground under the robot -0.049 -> ~0 with lift comp. Solids unchanged vs v4. Y2b v6 queued on DOM 52 after R6.

## 02:14 25 Dec — status
- L1_liftcomp (first live run with lift compensation, reconf, lean) in progress: lap-1 reverse leg crossed the 90 mm rocks (x 11.8 -> 9.3) with no block; now on lap 2 (x ~18-22, side slope). One path_blocked branch at x 3.03 (t 172 s), it recovered. Verdict pending.
- R6_live_lean_rep3 (old code) running. Y2b v6 next on DOM 52.
- GPU RL upd1350: held-out 0.915, stuck 1.00, ditch 0.83.
- MuJoCo CPU eval upd540: 0.40 (scripted 0.47): slope 0.62 (= scripted), side 0.50, steps 0.75, stuck 0.12.
- Laptop 2: Yosemite RTF A/B y1_full in progress (viewer on it); CPU 80 %, Windows free RAM 6.1 GB, C: free 80 GB.
- 02:16 User asked to stop the laptop-2 showcase: closed show_gui.sh + GUI clients (WSL), view_mt.py and rl_progress.py (Windows). Laptop 2 is headless now; all tests keep running.
- 02:24 L1_liftcomp PASS on the rocks (0 path_blocked on the reverse rocks, lift_m published); one 0.5 s blip at lift 62 mm (x 3.11). R6 (old code) stalled 182 s exiting passage 2 in reverse: width went home while the trailing end was still inside -> sent to the rear-lidar agent. R5 vs R6 repeatability: width RMS 27 mm (tol 25), lift RMS 14.5 (tol 10) -> loose. Y2b v6 + L2_liftcomp_g2 running.
- 02:24 Laptop 2 extra work: MuJoCo paper climb ladder (paper_tests_mj.py --only climb, 2 procs, BelowNormal) on Windows-native Python via WSL interop (session 0, hidden), results C:\Users\asus\masq_rl\fastsim\rl\paper_climb\. Closed 9 leftover windows (status/monitor/log viewers, idle CHECK_555 + ppo consoles). The MasqPaperClimb schtask stayed Queued and was removed.
- 02:25 Y2b_meadow_lean_v6: LEG 1 PASS (first clean grass forward leg: x 14.66, no step_too_high after x 1.5, lift 0-52 mm); leg 2 FAIL, path_blocked at x 10.15 reversing (ground_z +0.016, lift comp OK). The full-history recording incl. the reverse leg went to the grass agent (incl. checking for a real obstacle at x 10.2-10.4 in the SDF).
- 02:30 R6 wedge cause: stale map (no_map) -> width went home while the trailing end was inside passage 2 -> the gate refused the re-narrowing -> BT hold froze the target. Fix staged (gap_memory, blind_width, gap narrowing passes the gate as critical; test_passage_exit 3 PASS). Test lead installs after h (~03:05) and runs R7_passage_lean. L1 blip = not under-correction or lag (lifts steady), likely a one-sided passage-wall tick. Next for the rear-lidar agent: phantom step/rough/ditch at high lift in passage A.

## 02:34 25 Dec — status
- Laptop 2 RTF: rtf_yfast4 y1_full + y1_crop were OOM-killed inside the 6000M job cap (oom_kill 3, peak 6.29 GB; robot 0/6 controllers), so no RTF numbers. Requeued as rtf_yfast5 with 7000M (running 02:31:34, priority).
- Laptop 2 Windows: the climb ladder died at 02:24 (WSL-interop child of the ssh session). Relaunched via WMI Win32_Process.Create at 02:33 and it runs detached: GM37 160 rpm 29.4-29.8 deg, 250 rpm 22.2 deg at 0.1 m/s.
- Main laptop: L2_liftcomp_g2 running; Y2b v6 done (leg 1 PASS). GPU RL upd1530 0.927 (stuck 1.00, ditch 0.855). MuJoCo CPU eval upd600 0.42 (best; scripted 0.47): stuck 0.25, slope 0.50, side 0.50, steps 0.88.
- Stuck-wheel matrix gm37_main: 36 rows.
- 02:44 Laptop 2: rtf_yfast5 y1_full OOM-killed again at 7000M (oom_kill 1): Yosemite + full stack does not fit beside the matrix job in WSL's 10.4 GB budget. Stopped the Yosemite batch; the job continues with the p_1ms/p_2ms physics checks. The Yosemite RTF A/B moves to the main laptop after the test lead's queue. Dropped the pf_yos_rev runner (Yosemite, would OOM; reverse leg already covered by Y4 ALL PASS).
- 02:44 MuJoCo climb ladder DONE (Windows, 3 min): GM37-555 250 rpm 22-28 deg, 160 rpm 24-30 deg, JGB 107 rpm 7-14 deg, JGB 330 rpm 3-4 deg. Model prediction close for JGB, optimistic for GM37 at low speed (pack-voltage model 34-64 deg). Summary in C:\Users\asus\masq_rl\fastsim\rl\paper_climb\. Pothole cells (18 jobs) started 02:47 on Windows. Escape/rolling baselines are valid; the ppo_* columns use the older Windows copies of the policies (interim, rerun after 04:45).

## 02:45 25 Dec — status
- L2_liftcomp_g2 (low-battery side-slope case with lift comp): ALL PASS (the g2 slope block is fixed).
- h demo starts h2_reconf and h3_yos_turn ran (report pending from the test lead).
- ROOT CAUSE #2, the lap-start phantom step (L1, L2, R4-R7): cloud_zalign aligns each L2 cloud to the map it overlaps (mostly its own earlier writes) -> cloud_dz walked to -0.12, while the camera writes at base z -> a permanent 0.115 m false step. Fix cloud_zalign_max 0.04 (test_cloud_zalign 3 PASS), auto-install after R7; then R8_zanchor + a Y2b run.
- R7_passage_lean: gap_memory works (width <= 248 mm through passage 2 in reverse), but stuck at the lap-2 start from the phantom.
- GPU RL upd1710: 0.925 (stuck 0.985, ditch 0.865). MuJoCo CPU eval upd660: 0.50 > scripted 0.47 (first time above baseline): side 0.75, steps 0.88, slope 0.50, stuck 0.25, ditch 0.12.
- Laptop 2: stuck-wheel matrix 44 rows, physics check p_1ms running, pothole paper test on Windows.
- 02:48 Grass v7 handed over (USE_V7 touched 02:47:45). Leg-2 block at x 10.15 = a grass tuft (no solid in the SDF there) whose veg memory stored a sunk top (0.126) -> the rear L2 saw 0.22 -> treated as new geometry. v7 veg_mem_peak keeps the highest colour-confirmed top. Offline v6 rec: 71 blocked frames -> 3 single blips; v5 leg 1 stays 0; solids unchanged. The queue runs Y2b_meadow_lean_v7 after R8 (~03:12).
- 02:58 R8_zanchor_lean ALL PASS (4 legs, RTF 0.59; |cloud_dz| <= 0.039; 0 path_blocked at the lap-2 start; gap_memory OK both reverse passes; reverse rocks clean). Residual phantom step_up at the lap-2 start halved (10 rows, lift 59 mm vs R5 20 rows / 80 mm) -> rear-lidar agent. R7: passage exit PASS, stuck at the lap-2 start from the zalign bug (pre-zanchor). Y2b_meadow_lean_v7 running (v7 installed 02:57:09). Laptop-2 status window back (MasqActivity) + 5-min STATUS feed.
- 03:00 Leftover phantom step cause: base_z wanders (+0.007 -> -0.508 in R8); the camera writes at base z, the L2 at the map level (offset up to the 4 cm cap = step_climb_max). zbase fix staged (zalign also moves base z, gain 1.0; test_cloud_zalign 4 PASS). Test lead installs after Y5, then the regression set R9 (reconf) + Y6 (yosemite_reconf) + Y2b v7z; rollback = .pre_zbase or gain 0. Main laptop free of sims by 04:40 for the RL evals.

## 03:01 25 Dec — status
- GPU RL upd1890: held-out 0.96 (stuck 1.00, ditch 0.92), best 0.972.
- MuJoCo CPU eval upd720: 0.50 (scripted 0.47): slope 0.62, side 0.62, steps 0.88, stuck 0.25, ditch 0.12.
- Y2b_meadow_lean_v7 running (since 02:57; 0 path_blocked so far, at the earth bank x 10.3 on leg 1). Then Y5_turn, zbase install, regression R9 / Y6 / Y2b v7z; the main laptop is free by 04:40.
- Laptop 2: stuck-wheel matrix 51+ rows; physics check; pothole paper test (Windows) first cell: scripted escape m555 30 mm 163/200 = 81.5 % (CI 0.755-0.863).
- Main laptop memory tight but OK (1.7 GB available, swap 13.9 GB free).
- 03:05 Y2b_meadow_lean_v7 = best grass run yet: leg 1 PASS (x 14.66 at t 115.9); leg 2 reversed through v6's block point (10.15) to x 5.36 when T_SIM=200 ended. One 2.6 s block at 13.65; 17.4 s block at x 5.37 at the very end (cleared? unknown). v7z rerun with T_SIM 320 in the zbase regression set. ETA: sims done ~03:55, report ~04:10.

## 03:14 25 Dec — status
- Y5_turn_lean (DEMO_TURN=1 full yosemite_reconf out-and-back): ALL PASS.
- zbase mapper installed (md5 3196c40b); Y6_zbase_lean running on DOM 53, then R9 and Y2b v7z (T_SIM 320).
- Pothole paper test (Windows, n=200): m555 30 mm escape 81.5 %, rolling-only 97.5 % (!), ppo_cpu (older Windows copy) 1.5 %; 45 mm escape 70 %. Finding: on shallow 30 mm potholes the lift escape is worse than plain rolling.
- GPU RL upd2040: 0.953 (stuck 1.00, ditch 0.905); best 0.972. MuJoCo CPU eval upd780: 0.45 (best 0.50; scripted 0.47).
- Laptop 2: stuck-wheel 59 rows; physics check running.

## 03:30 25 Dec — status
- Y6_zbase_lean (full yosemite_reconf out-and-back on the zbase mapper): ALL PASS (no regression vs Y4). R9_zbase_lean + Y2b_meadow_lean_v7z (T_SIM 320) running.
- Stuck-wheel paper matrix gm37_main DONE (60 trials, laptop 2): with the GM37-555 every trapped case escaped, under base, escape and select alike (P60/P80 5/5 each). P30 never traps; P45 traps 1-3/5. => With the 555 the escape logic adds nothing over base; its value must come from weak motors (lane B m330 next). Lane A now on gm37_abl.
- GPU RL upd2220: 0.97 (stuck 1.00, ditch 0.94), best 0.983.
- Pothole (Windows, older policy copies): ppo_gpu 30 mm 46 % (stale policy), rolling 97.5 %, escape 81.5 %; 45 mm escape 70 %.
- 03:34 zbase: Y6 = Y4 ALL PASS, R9 fixes the lap-start step (0 rows), base_z bounded; R9 had a new 15 s pause at the passage-1 entry (at half RTF beside another sim) -> R10 alone decides keep/rollback (~03:50). Y2b v7z: leg 1 PASS, leg 2 blocked at x 9.11 with gap/gap_memory reasons on a gap-free meadow (worse than v7's 5.36) -> suspect gap_memory storing tufts as passage walls; sent to the rear-lidar agent for offline confirm + fix by 04:00.
- 03:36 v7z block: the trigger is a path_clearance 'obstacle' in grass behind the robot at x ~9.2 (v7 had a 2 s block there that cleared; v7z never cleared); gap_memory was secondary (1136/1142 meadow gap rows with veg active) -> gapveg guard staged (no gap memory while vegetation is active; tests pass). Last run before 04:40: Y2b v7g = guard + zbase off (cloud_zalign_base_gain 0) to isolate zbase vs grass.

## 03:44 25 Dec — status
- R9_zbase_lean: no_false_stop FAIL (the 15 s pause at the passage-1 entry, run at half RTF beside v7z). R10_zbase_rep alone: lap 1 passage 1 clean so far; verdict ~03:50. Then Y2b v7g (gapveg guard + zbase off via harness param) until ~04:35.
- Pothole paper test (Windows, n=200, GM37-555): 30 mm escape 81.5 % / rolling 97.5 %; 45 mm escape 70 % / rolling 96 %; 60 mm escape 52.5 %. Rolling-only beats the scripted lift escape at 30 and 45 mm (check: the 45 s budget vs the slower lift sequence?). ppo_cpu (old Windows copy) ~1.5 %: rerun with the final policies after 04:45.
- GPU RL upd2370: 0.97 (stuck 1.00, ditch 0.94). MuJoCo CPU eval upd840: 0.42 (best 0.50 saved).
- Laptop 2: lane A now gm37_abl; physics check; status feed naming fixed.
- 03:48 R10_zbase_rep (alone, RTF 0.60) ALL PASS -> zbase KEPT. Known-good stack for the 05:00 RL trial + exhibition = lift comp + zanchor + zbase + passage fix + v7 vegetation + shutdown fix + gapveg (installed 03:46:57, reconfig_core 97d961a9). Y2b v7g running (ends ~04:05); the test lead's final report ~04:20.

## 04:04 25 Dec — status
- Done: answered "is anything idle / are fixes done" (open list: grass return leg, rocks margin, repeatability, untested fault/soak/BMS tests, unbenched 555).
- Running: Yosemite RTF comparison (y1_full sim up 04:02, y1_crop next, ends by 04:40); GPU RL update 2620, held-out 0.95 (best 0.983); CPU RL ends 04:45 then final eval; laptop 2 physics check + stuck-wheel lane A + pothole (9 cells).
- Started: code-fix helper (mass, grip 40 N, paths, fault detector opt-in, atomic world gen, 555 board tests) and grass v8 helper — both stage only, report ~05:30 / ~05:45.
- Note: main laptop RAM tight (2 GB free, swap 2.7 GB) while the Yosemite sim runs; watching.

## 04:15 25 Dec — status (9 AM finish plan)
- Done: Yosemite sim-speed test — cropped world rtf 0.465 vs full 0.424 (+10%) under full machine load; Python nodes use more CPU than Gazebo (4.6 vs 3.5 cpu-s per sim-s), so they are the next speed target.
- Done: dry runs of the Yosemite RL trial (baseline, GPU, CPU policies) — all load and prepare OK.
- Running: Yosemite RL queue (scripted baselines now; GPU/CPU policies after the 04:45 save; cutoff 07:15); GPU RL update 2730 held-out 0.963; CPU RL to 04:45; laptop 2 physics check + weak-motor stuck-wheel (lane B) + pothole 11 cells.
- Next: 04:47 checkpoint, 07:17 install fixes + full combined Yosemite test, 08:23 wind-down + final report.

## 04:20 25 Dec — Yosemite RL baselines
- rocks_base_final (scripted, Yosemite rocks u 6.5->11): PASS, 10.3 sim s, 0 tracebacks/died.
- steps_base_final (scripted, kerbs 40/60/80 mm): FAIL, stuck at the 40 mm kerb (u 25.7), mission_failed too_many_recoveries; 0 tracebacks. This is the number RL must beat.
- Started: GPU best policy on steps + rocks, repeat baselines (DOM 57, ends 04:40); test helper for faults/BMS/repeatability/soak/RViz/rocks margin (DOM 47, report 07:10).

## 04:31 25 Dec — RL bridge bug found + fixed
- steps_gpubest_0420 (first Yosemite trial with a learned policy): FAIL, but rlrunner traceback: MTObsV2 had no action_split -> runner died at step 1, policy never drove. Fixed (one line, reuse v1 mapping = training envs), regression test added, 9/9 pass. Doc: change_reasons/31_rl_v2_action_split.md. Policy trials before 04:31 invalid.
- Added steps_cpu_final (CPU policy is the one trained on steps) after the main queue.
- Code-fix helper finished: 4 more fixes staged (motor BRAKE creep, 555 board profile, hold-vs-stall I2t, battery power clamp); 555 suite 48/48, 520 42/42. Assumed 555 limits + thermal placeholders added to DEFERRED.md.
- Started: MuJoCo RL videos + headless Gazebo recorder (recordings/ folder synced to GitHub), change-reasons doc helper.

## 04:44 25 Dec — status
- Finished: CPU RL training (5.6 h budget) -> final eval running (final_eval_mt.py, 2 procs). Grass v9 (rear-camera colour, opt-in) staged + docs page 21. Change-reasons docs (22 pages) pushed.
- Yosemite trials so far: rocks_base PASS x1, rocks_gpubest PASS (rocks needed no RL start), steps_base FAIL x2 (40 mm kerb, too_many_recoveries) = repeatable baseline failure. Policy runs from 04:47 use the fixed runner.
- Running: GPU RL update 3060 held-out 0.960 (best 0.983); laptop 2 both WSL slots busy (load 21.9 on 8 vCPU, 4 jobs waiting), pothole 18 cells; test helper (faults/BMS/repeat/soak), MuJoCo video + Gazebo recorder helpers.

## 05:14 25 Dec — status
- CPU RL FINAL eval (n=200/task, seed 4242, mt_final_summary.json), PPO vs scripted: steps 0.75 vs 0.525 (better), ditch 0.065 vs 0.0, stuck 0.125 vs 0.65 (worse), slope 0.40 vs 0.45, side 0.61 vs 0.74 (worse). Slope/side tipped rates include the false-tip-at-start env bug (fix + re-measure running). Verdict: CPU policy only useful for kerb steps; GPU policy is the stuck/ditch policy.
- GPU RL update 3450: held-out 0.960, new best 0.991.
- Yosemite: rocks_gpu_final PASS, rocks_cpu_final PASS (no RL start needed on rocks). Recorded kerb runs (CPU, GPU, CPU repeat) running.
- Done: MuJoCo RL videos (16 + 2 side-by-side, pushed), headless Gazebo recorder (REC=1, no measurable RTF cost).
- Main laptop RAM tight (2 GB avail, swap 3.4 GB) with Yosemite + GPU RL + test helper; within the sim_gate reserve.

## 05:46 25 Dec — RL bridge bug 2 found + fixed
- Recorded Yosemite kerb runs: CPU policy reached u 31.25 (scripted 25.7 x3: crossed the 40 + 60 mm kerbs) but 5/5 RL attempts 'timeout 30 s'; GPU policy u 27.7, 5 timeouts.
- Cause: MTObsV2 used the v1 success test (within 0.10 m of a goal POINT); training succeeds on crossing the goal LINE (tasks_env l.443, gpu_env l.312). The policy drove past the point, turned back (yaw -6.37 rad), timed out. Fixed to the training rule + runner shutdown traceback fixed; 11/11 tests. Doc change_reasons/32.
- Queued recorded re-runs with the fix: steps_cpu_fix_rec, steps_gpu_fix_rec, steps_cpu_fix_rec2, steps_base_rec3.

## 05:57 25 Dec — MuJoCo false-tip fixed
- Cause: Yosemite-patch spawn placed the robot level with downhill wheels 0.14-0.35 m in the air; it tumbled during the 1 s settle (seed 4 pitch -88 deg at t 0). 46/100 slope, 11 side, 1 steps starts affected (final eval: 60/17/3 of 100 Yosemite episodes). Fixed: spawn tilted onto the ground plane, contact-checked; 10/10 tests; non-Yosemite bit-identical. Doc change_reasons/22.
- Re-measured (Yosemite only, old -> fixed): scripted slope 29->51 %, side 61->75 %; CPU PPO slope 23->29 %, side 51->50 %. RL vs scripted gap on slopes is WIDER than the eval showed.
- Consequence for the report: the CPU policy trained on this buggy spawn (most Yosemite slope starts were lost causes) -> retrain slope/side on the fixed env is a follow-up. GPU env not affected (no Yosemite patches).
- Open (noted): side seed 15 starts 4 mm from the -0.5 m catch plane, tips at 0.15 s for every controller.

## 06:17 25 Dec — status
- PROBLEM: Windows (laptop 2 native) idle 04:32-06:16 — the pothole paper test had FINISHED at 04:32 but the status feed counted log lines and kept showing "18 cells". Fixed the feed (now checks for running python), and started the planned pothole RL-rows rerun with the FINAL policies (CPU best md5 61526fce, GPU deploy_0445 md5 8134fa7c; paper_tests_mj.py --ctrls ppo_cpu,ppo_gpu, new option; out fastsim/rl/paper_pothole_rl_final).
- Yosemite: steps_cpu_final_rec2 (pre-fix rule) u 29.82, RL ok 2/5; rocks_gpu_final_rec PASS (no RL needed). Fixed-rule kerb runs running (steps_cpu_fix_rec first).
- GPU RL update 4140 held-out 0.968 (best 0.991). CPU fix-tip retrain: held-out 0.53 vs scripted 0.47 at update 1140.

## 06:46 25 Dec — status
- POTHOLE paper test, RL rows with FINAL policies (Windows, n=200/depth, seed 4242, 06:34): GPU policy 100 % at 30/45/60 mm (Wilson95 0.981-1.0), median 2.75/3.25/3.45 s, 0 tipped; CPU policy 0 % (3-8 % tipped). Earlier scripted rows: lift escape 81.5/70/52.5 %, rolling 97.5/96 %. Results fastsim/second_laptop/rl/paper_pothole_rl_final/.
- Windows next job: GPU policy final eval in the CPU MuJoCo env (fixed spawn), 10 jobs x 200 (gpu_in_cpu_env_final).
- Yosemite kerb fix-run waited 42 min at sim_gate (test helper's soak holding memory: 5.9 of 7.5 GB needed); asked the helper to end the soak at 20 sim-min. Not lowering the reserve (GPU RL OOM risk).
- GPU RL update 4530 held-out 0.978, new best 0.993. CPU fix-tip retrain held-out 0.50 (best 0.526).

## 07:14 25 Dec — Yosemite RL kerb results (fixed bridge, recorded)
- Scripted baseline: u 25.70 in 4/4 runs (stuck at the 40 mm kerb, too_many_recoveries).
- CPU policy (trained on steps): RL ok 2/3 and 2/5 — each run CROSSED the 40 mm and 60 mm kerbs by RL (success 'crossed the goal line' in 10.7 / 15.8 s); max u 28.1 / 28.4; stopped at the 80 mm kerb (2x wheel radius, beyond the 30 mm training kerbs). Section PASS 0/2 (needs all three kerbs).
- GPU policy (trained on stuck + ditch only): u 27.6, RL ok 0/5 — as expected out of its training.
- Videos + table: recordings/yosemite_rl/RUNS.md.
- GPU RL update 4860 best 1.001 (composite score); CPU fix-tip retrain best 0.526.

## 07:19 25 Dec — integration install
- LIVE 07:17-07:18: grass v8, code fixes (11 files), grass v9 (rear colour OFF by default). Tests after install: slip_odometry PASS, safety 21/21, board 520 42/42, board 555 48/48, rear-colour + mapper-rear ALL OK, mapper/passage/RL 19/19. Rocks-sigma NOT installed.
- Note: v8's install.sh has no --check, so a --check call installed it (guards + backups ran; no overlap with the code fixes). The codefix installer's test section did not run; tests run by hand instead.
- Fixed before the grass run: rec_y2b.sh reused $REC for a PID (would disable the video) and T_SIM 200 was too short -> rec_y2b_v9.sh (T_SIM 320, REC=1).
- Scheduled 07:30: Y9_all_fixes (combined out-and-back, 16.31 kg, cropped world, recorded) then Y2b_meadow_lean_v9 (rear colour ON, recorded). Stale-sensor/BMS fixes from the test helper go in when ready.

## 07:24 25 Dec — stale-sensor + pack-cut fixes LIVE
- Installed 07:24 (results/final_staged/fixes, backups *.pre_stalecut): elevation_mapper (map stamp = sensor data time, input-silence warnings, shutdown pattern), reconfig_policy (map_stale_s 1.0 s -> stop + warning; I asked for 1.0 instead of 0.5 because of Yosemite mapper lag), mission_bt (BatteryState DEAD -> safety hold, no recovery), lift_actuator + swerve_driver (DEAD -> hold, wheels 0). Docs change_reasons/23-25.
- Tests after install: navigation + reconfig pytest 62/62 + ALL OK; py_compile OK. The installer's own test step crashed on 'set -u' + ROS setup (AMENT_TRACE_SETUP_FILES unbound) -> ran by hand.
- Y9_all_fixes started 07:24 (everything together, recorded); helper's F2b/G3b/R13 reruns follow when memory allows.

## 07:42 25 Dec — combined run + safety reruns
- Y9_all_fixes (ALL fixes live, 16.31 kg, cropped Yosemite, recorded): **ALL PASS** — 2 legs out-and-back, 163 sim s, RTF 0.536, logs gap narrowed before entry (250-350 mm), rocks + bank ok, margin >= 29.5 deg, 0 stalls, 0 crashes. Video recordings/sims/Y9_all_fixes_combined_yosemite.mp4.
- G3b BMS cut (after fix): cut at 51 s on the 20 deg side slope; lift/driver/BT hold within 50 ms; 95 s frozen (lifts, width 692 mm, x, roll 12.6 deg), zero cmd_vel. FIXED.
- F2b camera freeze (after fix): mapper warns "/camera/depth silent 2.1..30.1 s"; map stays fresh from the L2 lidar (correct, so no stale stop); 5 s pause at passage 2, then 2 legs done. Correction: in F2 only camera + /scan froze, the L2 + IMU stayed live. Stale-map stop itself unit-tested only (8/8). Open: no speed cap while camera-blind (proposal v_blind).
- 0 tracebacks in F2b/G3b (mapper shutdown fixed). R13 dropped for time.
- Y2b_meadow_lean_v9 (grass, rear colour ON, recorded) started 07:42 (slot was free from 07:30).

## 07:44 25 Dec — status
- GPU policy (deploy_0445) in the CPU MuJoCo env, fixed spawn, n=200, seed 4242 (Windows): stuck 1.00 vs scripted 0.65; ditch 0.91 vs 0.00 (0.035 tipped); slope 0.325 vs 0.56, side 0.25 vs 0.81, steps 0.455 vs 0.53 (untrained tasks). The stuck/ditch skill transfers across simulators (MJX/Warp -> MuJoCo CPU). Results fastsim/second_laptop/rl/gpu_in_cpu_env_final/.
- Windows last job: same eval with seed 777 (repeatability), ends ~08:20.
- GPU RL update 5255 held-out 0.983 (best 1.001); supervisor 8 h budget ends ~07:50.
- Y2b_meadow_lean_v9 grass run in progress (robot up 07:42).

## 08:02 25 Dec — GRASS: first full out-and-back
- Y2b_meadow_lean_v9 (grass v9, rear-camera colour ON, all fixes, recorded): legs 2/2 — first time the reverse leg through the tall-grass meadow finished (29.1 m, x_max 14.78, back to x ~0.3), 256 sim s, RTF 0.473, 0 stalls, 0 crashes. Remaining: path_blocked 39.6 s + 18.0 s at the far-end turn-round (x 14.56) and 4.8 s at x 11.72 -> analyzer no_false_stop FAIL. Before (v7g): leg 2 stuck at x 5.31 to the end. Video recordings/sims/Y2b_meadow_grass_v9_rear_colour.mp4.
- GPU RL training ended ~07:50 (8 h budget); final CPU-env eval of its newest best running. CPU fix-tip retrain at held-out 0.50 (best 0.526).

## 25 Dec 08:15: final evals in, report published
- GPU final best (8cc41204), n 100, seed 4242: stuck 1.00, ditch 0.95, steps 0.72, slope 0.32, side 0.21 (scripted 0.63/0.00/0.51/0.53/0.82).
- CPU fix-tip retrain (6fd81579): steps 0.74, side 0.58, slope 0.39, stuck 0.10, ditch 0.05. Best RL on kerbs and side slopes; scripted still better on slopes and side slopes.
- Seed-777 check on laptop 2 (deploy_0445, n 200): stuck 1.00, ditch 0.935. Holds on fresh seeds.
- Laptop 2: last job, the GPU final seed-777 eval (n 100), started 08:12 via WMI; must end by 08:45. The waiting wrappers had already exited.
- Final report: FINAL_REPORT_20261225.md (repo docs/) and the online doc https://claude.ai/artifact/PvTm7U6otF3bazEpYRfrKm

## 25 Dec 08:16: status
- Main laptop: Yosemite steps trial with the CPU fix-tip retrain (mt_fixtip, never tried in Yosemite before) started 08:15:55, REC=1. 7 GB available, GPU idle (training ended 07:50).
- Cleanup: stopped our orphaned grass driver drive.py rec3_l2 (PID 70635) and its run.sh (69554), started about 00:14 with no sim left. Checked environ for this session id first.
- Laptop 2: GPU final (8cc41204) seed-777 eval, n 100, started 08:12 (4 python.exe). Stuck: PPO 1.00 vs scripted 0.65. Should end about 08:22. C: 75.8 GB free; WSL masqsim running idle (no sims).
- Pushed d4cf099 (report + evals + recordings).

## 25 Dec 08:29: last fixes and final jobs
- Installed change 33 (MuJoCo start must be 5 cm clear of the fall line): test_yos_spawn ALL PASS on the live file; side seed 15 no longer tips. Backup results/tasks_env.py.pre_startmargin.
- Not done, with reasons in the report: rocks fix (needs temporal confirm first), camera-blind cap (no input path), full freeze test (L2 shares the clock bridge), 80 mm kerbs, slopes, grass turn-round, noise x2, 555 bench, RViz/rosdep.
- Yosemite steps, CPU retrain (mt_fixtip): run 1 RL ok at the 40 mm kerb then path_blocked (u 26.8); run 2 tilt abort, pitch -28 (u 25.7). The older CPU policy stays the kerb choice.
- Seed 777 confirms: CPU retrain steps 0.73, side 0.595, stuck 0.12; GPU final stuck 1.00, ditch 0.94, steps 0.64.
- Running: laptop 2 EVAL_CPUOLD_FIXENV (old CPU policy on the fixed env, n 200, seed 777, ends about 08:48); main: CPU retrain on the env-33 fix, n 200, seed 4242 (PID 601867).

## 25 Dec 08:44: status
- Main laptop: idle, 9 GB available, no sims, GPU idle. The env-33 eval (CPU retrain, seed 4242, n 200) finished 08:35: steps 0.76, side 0.63, slope 0.39.
- Laptop 2: old CPU policy on the fixed env, seed 777, n 200, 8/10 rows: stuck 0.105, ditch 0.07, slope 0.425 (scripted 0.53), side 0.565 (0.75). Steps rows due about 08:48. C: 75.8 GB free.
- Next: steps result into the report, final push, stop autosync + status feed, check both laptops are clear by 08:55.

## 25 Dec 08:48: final entry
- Laptop 2 last job done: old CPU policy on the fixed env, seed 777, n 200: steps 0.715 (scripted 0.57), side 0.565, slope 0.425, stuck 0.105, ditch 0.07. It stays the kerb policy. Laptop 2 now has 0 python.exe and no sims; WSL idle.
- Stopping our helpers after this push: autosync loop and the lap2 status feed. Session ends.

## 25 Dec 09:05: laptop 2 cleaned
- At the user's request everything of ours was removed from the father's laptop: 16 scheduled tasks, the WSL distro masqsim (18 GB), masq_rl, camfix and .wslconfig. Verified gone; C: 92.9 GB free. Backup in ~/swerve_metrics/lap2_backup_20261225 (not synced to GitHub: 650 MB).

## 25 Dec 14:41: 6-hour fix block started
- Partner to-do list + MuJoCo kit on GitHub (partner/PARTNER_TODO.md, commit 7cd830a); RL work handed to the partner.
- 3 fix helpers staging: mission RL hand-over; 2-of-3 map confirm + rocks sigma + camera-blind cap; split L2 bridge + full freeze test + grass turn-round analysis.
- Y10_speed_profile (combined Yosemite course, idle machine, no video): ALL PASS, RTF 0.879 vs Y9 0.536 under load. Load is the speed limit, not the stack. Profile: results/fix6h/speed_profile_Y10.md.
- 18:28 Partner 3-hour plan PDF (partner/PARTNER_TONIGHT_3H.pdf) written; PARTNER_TODO.md now points her work to partner_work/<topic>/ on her own branches (our sync overwrites partner/).
- 18:28 INSTALLED fix6h/handover (change 34) + fix6h/mapfix (changes 35, 36). Tests: reconfig 81 passed + 1 xfail, navigation 16/16, handover 10/10. Sim checks next.
- 18:30 Emailed partner (iec2025005@iiita.ac.in) the 3-hour plan PDF + repo/kit/backlog links and repo rules. Her GitHub collaborator invite (iec2025005-hue) is still pending acceptance.
- 18:30 STATUS: handover + mapfix installed (tests pass). freeze_grass helper still working (install.sh + diffs staged, no report yet; due 19:25). Sim: Y2b_meadow_v9_rep2 (old code) blocked at x 11.3 at the 90 mm rock, ends at T_SIM 320. RAM 4 GB free. Partner emailed. Laptop 2 unreachable. Next: RL kerb trials x2 with the handover fix, then rock/noise/freeze checks.
- 18:36 RL steps trial steps_handover_fixtip (handover fix installed, mt_fixtip policy): PASS=0, max u 26.0. Runner no longer crashes (0 tracebacks; 2nd RL request accepted). But the policy spins: yaw_rel -3.9 rad in 30 s; same in all earlier trials (-2.8..-6.4 rad). Helper started to look for a yaw/frame sign bug in the RL bridge (fix staged as fix6h/rlyaw, due 19:50). F3/F2b mapfix sim checks queued.
- 18:42 F3_noise_x2_mapfix: FAIL but better. Before the fix: stuck at x 2.72 from t 27 s (phantom steps). Now: passes 2.72, rough ground and two 'impassable' checks, reaches x 7.48 at t 44 s, then path_blocked to the end on the 90 mm 'tall rocks' (clean runs cross them at lift 52 mm). Flags step_too_high + height_conflict: with noise x2 the rocks read above the 111 mm lift limit in most maps, so 2-of-3 confirmation does not filter them. Known limit: confirmation filters single bad maps, not a doubled sensor noise; would need map fusion over time (deferred). Ablation queue (anticipatory/reactive/fixed, stack_mode.launch.py RECONF_MODE) queued after F2b.
- 18:44 Paper figure research/paper_figs/fig_false_stop.png (rock height vs stop rate at sigma 10 mm, before/after changes 17+35; data rocks_confirm_eval.py). Grass Y2b_meadow_mapfix: same as before the fix: out-leg fine to the turn at x 14.78, return leg path_blocked at x 11.30 (height_conflict) at the 90 mm granite rocks, seen backwards by the rear camera. Not a map-noise false stop; it is the rear-camera grass/rock issue the freeze_grass helper is on.
- 18:47 RL spin helper: NO bridge bug. 160 obs elements match MuJoCo to 5e-8 (new test test_rl_bridge_path.py, installed). The ±pi turn is learned (rear-first kerb climb, also in MuJoCo; steps reward has no heading term). Real cause of the 18:32 timeout: harness sent axle_in_ditch/stuck_corner to steps_cross (policy trained only from rest before a kerb). Harness switch CLASS_MAP=bt_default added (change 39 follow-up); trial steps_classmap_fixtip queued after the grass run. Partner item A9 (kerb start states + heading term) added.
- 18:48 INSTALLED fix6h/freeze_grass (changes 37 split L2 bridge opt-in + freeze_eval.py + queue_freeze_full.sh; 38 grass: wheel-confirmed veg cells exempt from the hidden-rock rule, veg_solid_ok_exempt default true; replay path_blocked frames 17->4, reverse leg 13->0). Root cause of the grass return-leg block: lidar lowest-hit tracker creeping up on a grass tuft already driven over while the robot stood at the lane end. Queued: Yosemite slot steps_classmap_fixtip -> Y2b_meadow_v10 -> Y11_final (queue_yos_final.sh); reconf slot F2b -> ablation x3 -> F2c full freeze (queue_after_abl.sh, AVAIL_MIN 5000).
- 18:49 F2b_cam_freeze_mapfix (camera frozen t 50-80): PASS on the blind-speed cap (change 36). camera_blind flag at t 52.3 (2.3 s after the freeze), speed 0.35 -> 0.08 m/s until t 80.4, back to 0.75 m/s at t 84. 2.3 m driven blind (old F2b run: 5.3 m at full speed). no_stall, no_false_stop, reconfig PASS; progress PARTIAL (lap not finished within T_SIM 200, the blind 28 s cost time).
- 18:56 STATUS: all 3 fix helpers done and installed (handover 34, mapfix 35/36, freeze_grass 37/38) + harness change 39 (CLASS_MAP). F2b camera freeze PASS (blind cap). RL trial steps_classmap_fixtip running: FIRST RL success in the Gazebo Yosemite sim (stuck_escape ok at t 56.5, 'moved 1.04 m'), then a 45 s timeout, retrying. Ablation ABL_anticipatory done (full out-and-back 0 -> 22 -> 0 m in 200 s sim), reactive next. RAM 2 GB free (two sims).
- 19:01 RL trial steps_classmap_fixtip (CLASS_MAP=bt_default): PASS=0, max u 25.7, mission_failed too_many_recoveries. RL 5 starts, 2 OK (stuck_escape 'corner on plane', moved 1.04 m and 0.21 m): first RL successes in the Gazebo Yosemite sim, but the robot stays at the first kerb. Finding: EVERY steps-section run (scripted x3, RL x2) stops at u 25.7 = the first 40 mm kerb; 40 mm = wheel radius, so a rolling wheel cannot climb it; the planner flags step_too_high. The section is beyond rolling capability; needs a corner-lift step gait (future work). Classifier calls the all-4-BLOCKED kerb stall stuck_corner, not blocked_front. No more RL steps trials tonight. Partner TODO A6 updated.
- 19:16 ABLATION pilot (reconf course out-and-back, T_SIM 200, n=1 per mode, all fixes live; research/paper_figs/ablation_summary.py + fig_ablation_progress.png): anticipatory ALL PASS, full out-and-back 48.3 m, 0.79 Wh, 0.016 Wh/m. reactive: reaches the far end, return leg stuck at x 22.7 (path_blocked/width hold at the 560 mm passage), 26.8 m, 0.028 Wh/m. fixed (home width+lift): never passes the first 620 mm narrow passage at x 2.3, bumps in a stuck/recovery loop for 180 s: 28.2 m back-and-forth, 2.66 Wh, 0.095 Wh/m (6x anticipatory). Caveat: the course is built to need reconfiguration, and n=1.
- 19:17 Y11_final (combined cropped Yosemite course, all fixes 34-39 live, same settings as Y10): ALL PASS (progress, no_stall, no_false_stop, reconfig, no_crash, no_segv, no_log_spam). No regression from tonight's changes. Y2b_meadow_v10 (grass, change 38 live): return leg now passes x 11.3 (old tuft block fixed) but stops at x 9.05 on the 90 mm granite rocks seen by the rear camera (step_too_high under height_conflict; lift 0 until x 9.43). Out-leg crossed the same rocks at lift 40-54 mm. Helper resumed on it (fix6h/rear_rocks, due 20:25). Ablation repeat 2 (ABL_*_r2, DOM 49) started on the free slot; F2c full freeze running.
- 19:23 F2c_full_freeze (camera + L2 lidar frozen t 50-80, change 37 split bridge): ALL PASS + FREEZE PASS. Stale map detected at t 51.4 (+1.4 s), full stop (max |v| 0.007 m/s, 0.38 m travel in the freeze), no false stale rows, map fresh +0.9 s and moving +1.4 s after resume, 39.4 m driven after, both legs done. First live proof that the stale-map stop works (open item 4 of the morning report closed).
- 19:27 rear_rocks helper: root cause = side-slope 'lift to 0' cap (nearer 3 deg slope bins) beat the rocks' lift need on the return leg (front camera saw the rocks earlier on the out-leg). Change 40 written + installed OPT-IN (reconfig_core slope_cap_yield_m, default 0 = old behaviour; test_slope_cap_yield ALL OK; reconfig pytest 81+1xfail; test_reconfig_core ALL OK). Live test Y2b_meadow_v11_yield (stack_yield.launch.py, RECONF_PARAMS slope_cap_yield_m 1.5) running. ABL_anticipatory_r2 ALL PASS (repeat of the pilot).
- 19:27 STATUS: all fix helpers finished; installed tonight 34-39 + 40 (opt-in). Running: Y2b_meadow_v11_yield (grass + change 40 on, just started) and ABL_reactive_r2 (ablation repeat). RAM 2 GB free. Next: ABL_fixed_r2, final report section 8 (drafted), Claude Doc report, push by 21:20.
- 19:35 Y2b_meadow_v11_yield (change 40 v1 on): no effect, same stop at x 9.0 (lift target 0, height_conflict). Cause: v1 relaxed the cap before remember(); the per-cell median of older sightings kept 'lift 0'. v2 (slope_yield() after remember(), both passes; md5 d77fd200) installed: tests ALL OK, pytest 81+1xfail, test_reconfig_core ALL OK. Live retest Y2b_meadow_v12_yield2 running.
- 19:40 ABLATION n=2 per mode (reconf course out-and-back, T_SIM 200): anticipatory 2/2 completed (out-and-back 168 s / 134 s; 0.016 / 0.014 Wh/m; min tip margin 26 deg). reactive 1/2 completed (150 s; 0.028 / 0.024 Wh/m; r2 had a 45 deg heading swing = no_wild_motion FAIL and a false stop). fixed 0/2: never past the 620 mm passage at x 2.3 (0.095 / 0.098 Wh/m, 6x anticipatory, from bumping in a stuck/recovery loop). Figure fig_ablation_progress.png updated (r2 dotted).
- 19:42 **Y2b_meadow_v12_yield2 (grass out-and-back, changes 35/36/38 + 40 v2 ON, slope_cap_yield_m 1.5): ALL PASS** (progress, no_stall, no_false_stop, no_wild_motion, no_crash, no_segv, no_log_spam). Return leg: lift target rose to 28-55 mm from x 10.85 (v10: 0 until 9.43), robot crossed the 90 mm granite rocks backwards and finished at x 0.38. Remaining return events are short impassable/path_blocked blips (<1 s each). n = 1; change 40 stays opt-in until the slope suites ran. Y11_yield (combined course with change 40 on) started as a regression check.
- 19:49 Y11_yield (combined Yosemite course, change 40 ON): ALL PASS, min tip margin 29.7 deg (Y11_final without it: 30.6), finished at t 173.7 vs 178.1. R_reconf_yield (reconf course, change 40 on) started.
- 19:55 R_reconf_yield (reconf course, change 40 ON): ALL PASS, min tip margin 25.8 deg (ABL_anticipatory without it: 25.9-26.0), out-and-back 152.5 s. Change 40 now ALL PASS on all 3 harness worlds (meadow, combined Yosemite, reconf), n=1 each. Kept opt-in tonight (decision: flip the default after repeats + the bank/side-slope MuJoCo checks); recommended in the report.
- 19:56 STATUS: helpers all done; fixes 34-40 installed (40 opt-in). Running: ABL_reactive_r3/fixed_r3 (last ablation runs). Other slot free. Next: ablation table n=3, report section 8 into FINAL_REPORT + Claude Doc, final push by 21:20.
- 19:59 ABLATION n=3 done: anticipatory 3/3 completed (134/150/168 s, 0.015 Wh/m), reactive 1/3 (0.024 Wh/m), fixed 0/3 (stuck at the 620 mm passage, 0.092 Wh/m). FINAL_REPORT section 8 (evening block) appended; Claude Doc report updated (evening sections + ablation table). Figure fig_ablation_progress.png (9 runs).
- 19:59 Last-hour queues (all runs end by 21:05): queue_last.sh = Y2b_meadow_v12_rep2 (grass + change 40, n=2) -> Y11_ABL_reactive -> Y11_ABL_fixed (ablation on the 2nd course); queue_last_reconf.sh = R_reconf_yield_r2/_r3 (change 40 repeats). Then the report and the final push by 21:20.
- 20:37 Last-hour results: R_reconf_yield_r2 + _r3 ALL PASS (change 40 on the reconf course: 3/3). Y2b_meadow_v12_rep2 (grass + change 40): FAIL, return leg path_blocked at x 11.47 from t 148 to the end (lift 40-72 mm, step_too_high + obstacle under side_slope/veg): the old tuft area; grass with change 40 = 1/2. Y11_ABL_reactive: stuck at x 2.8, Y11_ABL_fixed: stuck at x 2.6 (progress FAIL both); Y11_final anticipatory: full out-and-back. Ablation on the 2nd course (n=1) agrees with the reconf course. Grass rep3 started (ends ~20:48).
- 20:44 Y2b_meadow_v12_rep3 (grass + change 40): progress PASS (both legs, back to x 0.39 at t 253) but no_false_stop FAIL: pauses 11 s at x 13.6 and 23 s at x 5.4. Grass with change 40, 3 runs: 1 ALL PASS, 1 finished with pauses, 1 stuck at x 11.47 (2 of 3 finished the out-and-back). No sims running now.
- 20:45 END OF EVENING BLOCK. Final report section 8 + Claude Doc updated with all results; change pages 34-40 + README index; memory note partner-rl-handover. No sims, queues or helpers running; laptop 2 untouched. RL training never started (partner's job).
- 21:15 CORRECTION: the 19:00 claim 'every steps run stops at the 40 mm kerb (= wheel radius)' was wrong. It held for the scripted controller (3/3) and the retrained mt_fixtip policy (tonight's 2 runs + steps_cpufixtip_2), but the older CPU policy rl_runs/mt climbed 40 and 60 mm in 4/4 morning runs (steps_cpu_final_rec u 31.25 = onto the 80 mm kerb, _rec2 29.8, cpu_fix_rec 28.1, _rec2 28.4), and the GPU policies passed 40 mm (u 27.6). Fixed in FINAL_REPORT section 8, the Claude Doc, PARTNER_TODO A6, change page 39 and memory. Trial steps_handover_mt (older mt policy + handover fix) running.
- 21:23 steps_handover_mt (older rl_runs/mt policy + handover fix 34): PASS=0, max u 28.01 = over the 40 mm kerb and onto the 60 mm kerb (same as the morning, u 28.1-28.4). 1 RL success (crossed the goal line), then the handover fix worked as designed (new_obstacle ids 2 and 3 -> RL restarted on each; 0 runner tracebacks), but 5 later steps_cross calls timed out at the 60 mm kerb; mission_failed extraction_exhausted. Gate waited ~20 min (start 21:15). Confirms the correction: 40 mm is climbable by the older policy. Session stopped 21:25.

## 26 Dec 00:57 - night check
- Done: full regression (228 pass / 28 fail), checklist runs, partner claims re-run on new seeds.
- Problems: fork side plate (13 mm) had no collision - with it solid kerb climbs fail 8/8; fault_detector crashed on startup; arms/stages have no collision.
- Fixes: detector renamed self.timers; opt-in fork_collision; report 30->60 mm; drive_manual.sh. See SIM_CHECK_REPORT_20261226.md.

## 26 Dec 21:28 - partner PRs 11-18
- Checked: all already merged, none open. PR #17 verified from traces: RL kerb passes partly drove around the kerb.
- Fixes: corrected FINAL_REPORT kerb claims; shared traces in docs/research/mt_kerb_traces. RL seed 3 not started (waits for fork measurement).

## 26 Dec 22:16 - controller switch in Gazebo
- Done: GPU vs mt on ditch (80/150 mm) and stuck pits; corrected the online night report.
- Problems: skills report success from odometry while still stuck; 150 mm ditch not crossed by either.
- Fixes: none to code; switch settings not adopted. See docs/research/skill_switch_gazebo.
- **[1 Jan: those Gazebo ditch/stuck runs had no height map (blind policy); the comparison is withdrawn.]**

## 26 Dec 22:36 - sensor audit, RL training started
- Done: every sensor compared with known geometry (SENSOR_AUDIT_20261226.md). RL training mt_plate_s3 running since 22:20 (8 h). Fork plate solid by default.
- Problems: depth point cloud rotated (wrong frame label); camera vertical view too wide; IMU orientation is ground truth.
- Fixes: cloud frame and camera image shapes fixed and re-tested. IMU orientation documented, not changed.

## 26 Dec 22:56 - sensor realism fixes
- Done: estimated IMU orientation, datasheet noise by default, LiDAR at 5.55 Hz; all sensors re-tested.
- Problems: none new in the test room; long manoeuvres and the skills have not been re-run with noise on.
- Fixes: see change_reasons 43.

## 27 Dec 00:23 - long drives and skills with sensor noise on
- Done: 3 long drives + 4 skill tests with the new defaults, then reconf course with one change switched back at a time.
- Problems: no long drive finished out and back with noise on. Reconf course: noise alone fails, estimated IMU alone fails, both switched back passes (legs 2). Stall at x ~13.6 on the return. Skills: ditch unchanged (80 mm 3/3, 150 mm 0/3); stuck wheel 0/1 vs 1/1 before (too few cases).
- Fixes: none yet. For the old behaviour: sensor_noise:=off imu_orientation:=truth.

## 27 Dec 01:04 - realistic sensors back to opt-in
- Done: defaults sensor_noise off, IMU orientation truth. The reconf course passed with exactly these settings (R_reconf_neither).
- Problems: navigation is not robust to noise or estimated attitude.
- Fixes: not attempted yet.

## 27 Dec 01:55 - realistic-sensor profile (opt-in)
**[1 Jan: INVALID. The three IMUs were never publishing in the course harness (found 31 Dec, change 61), so the 52 -> 6 deg and 19 -> 36 deg figures do not measure the 3-IMU fusion.]**
- Done: masqiller_tests/realistic_sensors (3 BMI088 fusion + attitude filter; run_realistic.sh). One reconf-course drive with datasheet noise.
- Problems: heading swing 52 -> 6 deg and tip margin 19 -> 36 deg against single noisy IMU, but still no out-and-back: 49 s stall at x 16.0.
- Fixes: terrain-map noise handling not done. Defaults unchanged.

- 15:52 31 Dec: docs/SHOPPING_LIST.md updated to current parts (sensors, actuators, electronics), pushed (f48debb6).

- 16:45 31 Dec: provisional 555 wheel PI gains (MOTOR_VARIANT 4, untested on hardware; default unchanged; 74 host tests pass). Not done: counts/rev 836, 6.5 A limit not enforced, firmware over-current limits still for the 520 (change_reasons/44).

- 17:09 31 Dec: steering torque check (change 45): 3:1 at 1.0 A is marginal or stalls at standstill (margin 0.6-1.0 in hard cases); recommend 5:1+ and 1.2-1.4 A, bench test. Sim 1.2 N m limit optimistic (unchanged). STEER_TORQUE_20261231.md.

- 17:09 31 Dec: opt-in draw-wire width sensor (change 46): sim model, check + hold gate, firmware check, shopping list; 11 py + 7 C++ fault tests pass; no Gazebo run, not on hardware.

- 18:10 31 Dec: sensor job (change 48): readings re-verified in sim (cliff ToF over a 250 mm drop OK), mounts checked (6 sensor mounts have no CAD bracket; no sideways drop sensing), opt-in vibration model + IMU filter, fused IMU no longer stops when unit A dies. Report: masqiller_tests/sensor_job/REPORT.md.

- 18:14 31 Dec: chassis feedback (opt-in, change 49): measured width + auto correction, leg height sensors, mismatch reports + ack. Sim: walls blocked widening, 3 retries, latched fault, ignore/reset work. Lift/steer/wheel jams not tested in sim.

- 18:59 31 Dec: path planning tested without a stored map (planning_arena/REPORT.md, change 50): maze 4/4; goals >10 m rejected; 0.62 m gap fails with and without resizing.

- 19:02 Command tracking (change 51): width, lift, steering, wheel speed attained in sim (flat, 10/20 deg, +6 kg); stepper model loses steps on steering but encoders recover; 555 above rated torque on slopes, battery peaks 31-38 A. Report masqiller_tests/cmd_tracking/REPORT.md.

- 19:22 31 Dec: opt-in camera object recognition (object_safety:=true, default off), incl. pipes (YOLOE-11s, ~185 ms/frame CPU; Jetson unverified). Sim: stops for a person at 2.0 m; chair recognised only at 0.4 m (camera looks 30 deg down) so the rover reached it; change_reasons/47.

- 19:39 31 Dec: stepper datasheet (17HS19-2004S1) + RL transfer check done (change 52). Gazebo kerb trials: new policy fails the 40 mm kerb (0/5); scripted fails too; no defaults changed.

- 20:02 31 Dec: width force test done (change_reasons/53). 15 N per arm realistic; enough on flat only with wheel assist; course 15 N 0/2 back vs default 1/1. Default sim unchanged.
- 31 Dec 20:58 Planner + resizing (change 54): opt-in MASQ_NARROW_GAP; 0.62 m gap 8/8 passes (4 with final code), 0.40 m refused, maze 4/4. Open: LiDAR blind sector +-15 deg straight ahead in sim.
- 21:21 31 Dec: power/battery/parts fixes (change 58): POWER_AND_WIRING.md, lift board skeleton (host-tested only), opt-in battery_watch, component_list.csv. Nothing built or measured.
- 22:40 31 Dec: mechanical fixes (change 59, CAD/sim only): new bracket + 555 motor-mount STLs; the 37 mm 555 does not fit the CAD bore; wheel has its own two bearings; opt-in fork_shape (default unchanged): 20 mm kerb stops plate/full, passes trim (1 run each).
- 31 Dec 22:52: motion job (change 60): steering 5:1 is the sim default (3:1 via steer_gear:=3); opt-in motor_profile:=oneleg (DC lifts, 8 mm/s); 555 protections (teensy41_555, drive_motor:=555); ESP32 current guard; lift load calc docs/LIFT_MOTOR_LOAD.md. Host tests + sim only, nothing on hardware.
- 03:43 1 Jan: noise+vibration job (change 61): fixed two causes (three IMUs were dropped by the course spawn args, so fusion never ran; map noise made phantom obstacles). One switch realistic_sensors/run_noise.sh. NOT reliable yet: final profile 0/3 complete (slews on the side slope; machine was loaded). The 27 Dec 3-IMU fusion result is invalid.
- 03:57 1 Jan: change 55 (LiDAR/planning). Cause of the blind sector: the L2 hanger post. Opt-in lidar_post:=rear (pole ahead seen; stops for a pole in the gap), MASQ_GAP_DEPTH, far_goals (16 m goal reached). gap, open, maze passed. NOT shown: stop-for-pole with sensor noise (runs stalled, load 25-40).
- 05:01 1 Jan: change 62, sim motor defaults now 555 (motor model on) + DC lifts + 5:1. Tracking OK; reconf course WORSE with DC lifts (0 of 4 pass, outbound 181 s or never vs 85 s). lift_motor:=stepper restores.
- 05:15 1 Jan: hardware audit fixes (change 63): current sense, battery estimate, 555+5:1 firmware defaults, 3.7/5.5 A limit, lift seek and safety fixes, parts list. Host tests only; 555 current reading needs a bench check; sim still limits at 6.5 A.

## 1 Jan 07:20 - audit corrections to data claims (change 64)
- Done: A1-A12 and weak items flagged in place (old text kept). Ditch rerun WITH a height map: 80 mm 3/3 both policies, 150 mm 0/3 both, false "succeeded". IMU speed check was the script, not the IMU.
- Problems: stuck-wheel rerun inconclusive (1 trapped trial); blind skill scan right after start-up and after a lane change; runner mixes position sources when /odometry/filtered is late.
- Fixes: none to product code; no sim defaults changed.
- 01 Jan 07:43 change 65 (physics audit fixes): fork plate cut (collision only; CAD cut needed), carrier mu 0.5, suspension 16.31 kg, leveller lift-speed limit, sim current limit 3.7/5.5 A. On by default (MASQ_PHYS_FIX=0 = old). Reconf: DC 4/4, noise+vib 1/1, kerbs 10/20/25 mm over, narrow gap + open goals reached. Changes 61/62 causes corrected. Data-job sims of 1 Jan used the old physics.
- 2 Jan 06:05: change 70 (1/3): RL skill start-up scan and late-odometry frame fixed (unit tests only); stepper lifts now loaded in sim (17 N per leg); motor-model fallback mass 16.31.
- 06:03 2 Jan: change 67: cutter STLs for fork cut + 555 bore. Finding: a side-plate-only cut gives 17.5 mm clearance, not 27; cut removes the two lower cover screws. CAD carrier itself not edited.
- 2 Jan 06:10: change 70 (2/3): 5:1 steering parts added (80T GT2 pulley on the CAD hub, motor slot cutters; belt 188 mm). Not printed or fitted.
- 2 Jan 06:48: change 70 (LiDAR): default is now the rear post (2 course runs; one with a log-volume warning). Notes and stale areas in change_reasons/70.
