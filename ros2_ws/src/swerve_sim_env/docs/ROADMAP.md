# Masqiller: roadmap from simulation realism to RL

This roadmap extends `ROS_WORKFLOW.md` (Phases 1–9). It adds the realism gates that the simulation must pass first, the reconfiguration work (width, height, stuck-wheel recovery), and the research questions that come out of it.

The goal is a simulation that predicts what the real rover will and will not manage in Yosemite-type terrain and the RoboTerrain courses. Every claim of "realistic" has to be backed by a measurement.

---

## 0. Three facts that shape the whole plan

1. **RTF is speed, not realism.**
   - A real-time factor of 1.0 means the sim runs as fast as the clock. It does not make the physics any more correct.
   - RTF matters for three things: sensor timing in the ROS stack, hardware-in-the-loop, and how much data you can collect.
   - Realism comes from *calibrated parameters*: motors, friction, springs, mass, sensor noise and latency.
2. **The sim can only be as real as the measurements you feed it.**
   - Today every physics number is a datasheet value or an estimate (wheel μ = 1.0, spring from the CAD, motor effort caps).
   - Measure the real robot (or one corner module on a bench) *early*, in parallel with the software work, not at the end.
3. **Gazebo has rigid ground.**
   - Wheels do not sink, and sand does not flow around them. A wheel can still drop into a *geometric* ditch, a hole or a gap between rocks, and get stuck, and Gazebo models that well.
   - "Dug into soft sand" will not happen in Gazebo without extra work (Gate A6).
   - Say this explicitly in any paper.

---

## Stage A: Simulation realism gates (before LiDAR, IMU, Nav2 or vision)

Each gate has a pass criterion. Do not build autonomy on a sim that fails one: the autonomy would learn the sim's mistakes.

| Gate | What is checked | Pass criterion | Status (10 Dec 2026) |
|---|---|---|---|
| **A1 Model = CAD** | Joint placement, axes, limits, masses, CoG, collision shapes | Joints within 2 mm of the CAD; mass within 1 %; CoG shift vs width/height tabulated | **Pass.** Joint audit done; arm pivots corrected (205 → 195.2 mm); 14.957 kg; real CAD meshes. *To do: CoG-vs-configuration table.* |
| **A2 Every DoF works** | Width (left/right), 10 belt-cascade stages, 4 lifts, 4 steers, 4 springs, 8 4-bar arms, 4 wheels | Each moves through its range under load; cascade stages at 0.25/0.5/0.75 of the arm travel; arms follow the springs | **Pass in sim (flat + bumps).** All 18 follower joints move; stages exact at end of travel (≤ 4 mm lag while moving); springs no bottoming, settle 0.7 s. Fix found: the driver must feed the width speed into the wheel kinematics, or tyres scrub and the sides compress unevenly (14 cm drift → 0.3 cm). Lifts fixed (DART limit/servo order): 0 → 80 mm in 6.7 s, body +80 mm, level. *Real-robot check of belt friction/backlash still to do.* |
| **A3 Numerically healthy** | Rest jitter, creep, step-size convergence | Jitter < 0.1 mm, no creep on an 11° slope; results change < 5 % when the step is halved | **Pass.** Jitter 0–0.4 mm, creep ≤ 1.3 mm. Halving the step changes moves by 1–3 % (spin 5.6 %). |
| **A4 Performance** | RTF with the sensors the stack needs | RTF ≥ 0.9 headless on the flat world, ≥ 0.7 on Rubicon/Yosemite | **Fail:** 0.41–0.65. Rough attribution: sensors ≈ 25 %, physics alone caps ≈ 0.55 (50 links, 18 followers, 1 ms). Clean 7-case benchmark (`rtf2.sh`: cascade on/stages/off, no sensors, no ToF, 2 ms step) queued for a quiet machine. |
| **A5 Actuators are real motors** | JGB37 torque–speed curve, current limit, gear friction; NEMA17 torque at speed; lead-screw lift that does not backdrive; command latency | Step and ramp responses match the bench within 10 % | **In progress (sim side).** Motor/battery model from datasheet values (`motor_model:=true`); lift speed modelled by `lift_actuator.py`. Needs the JGB37 variant and bench data to calibrate. |
| **A6 Contact and terrain** | Wheel friction per surface, slip vs load, lateral slip vs steer angle, terrain zones | Slip-vs-slope and drawbar-vs-slip curves match real tests within 15 % | **Partial.** Uniform μ = 1.0 on RoboTerrain. On the Yosemite meadow, the soil model (built for the old 150 mm-wheel rig) sinks the 80 mm wheels about 10 mm and gives 58–69 % slip, at 13–37 % of commanded speed. Unproven either way until a real grass pull test. Gate A4 too: Yosemite RTF is 0.27. TerrainZones in Yosemite acts only on the old rig and needs configuring for masqiller. Next: Gazebo WheelSlip + LookupWheelSlip (per-terrain μ and slip from a map), then an empirical sinkage term fitted from a wheel rig. In progress: per-surface grip presets (`surface:=`, uncalibrated). Rubicon wheels sit 0–15 mm inside the 8-bit heightmap: cylinder/ODE vs Bullet vs sphere test running (`pen_runs.sh`). |
| **A7 Stability envelope** | Tip-over and slide angles for each width/height | Sim tip angle within 2° of the analytic support-polygon/force-angle value, for 3 widths × 3 heights | **Partly addressed.** An acceleration ramp and steering slew cut the Rubicon sprint tilt from 34° to 14°. Springs bottom out with +6 kg or on uneven slopes (only 9.5 mm bump travel): testing a preload change and the corner leveller. A tilt-table test is still needed (running in sim). Corner leveller with working lifts: Rubicon 11° slope, pitch 11.2° → 1.2°, spring spread 32 → 10 mm (holds while driving; slow-drive levelling in progress). Tip-over in the DoF demo while driving + changing width on a 12° slope: reproduction queued (`tip_runs.sh`). |
| **A8 Sensor realism** | Noise, bias, rate, latency, mounting | Noise from real Allan-variance (IMU) and still captures (lidar, ToF); latency added | **In progress.** Datasheet noise for IMU, L2, D435i, VL53L1X (`sensor_noise:=`); real Allan variance and still captures later. |
| **A9 Environment** | Wind, battery sag, temperature, lighting | Battery-voltage model feeding motor speed/torque; sun position for the test site | Wind plugin exists but has little effect on a 15 kg rover (~9 N at 10 m/s). Gazebo has no temperature model: add it as motor/battery derating. |
| **A10 Validation protocol** | The same courses in sim and real | 6–10 canonical courses defined *now*: slope ladder, side slope, 60 mm step, ditch, narrow gap, loose patch, Rubicon segment | **Done (definition + sim world).** C0–C9 + C9R in `docs/VALIDATION_COURSES.md`; world `worlds/validation/validation_courses.sdf` (installed). |

**Order:** A4 first (it slows every later test), then A2, A3, A7. A5, A6 and A8 run as soon as hardware exists. A10 is written early and used from then on.

### Field-test rig to build now (cheap, high value)

- **One corner module on a bench**, with a current sensor and an encoder. It gives:
  - the drive torque–speed curve and steer speed under load (A5);
  - spring rate and damping from a drop test (A2/A6).
- **Single-wheel drawbar test** on your real surfaces: a spring scale and a phone video give slip vs pull (A6).
- **Tilt board** for the static tip angle (A7).

---

## Stage B: State estimation and mapping (`ROS_WORKFLOW.md` Phases 3–5, extended)

| Gate | Work | Pass |
|---|---|---|
| B1 IMU + EKF | robot_localization: wheel odometry (vx, vy, wz) + IMU. Covariance inflated during module swings (already in the odometry node). | Spin-in-place yaw error < 1°; the 4.5 cm drive-and-turn error from Phase 2 halves |
| B2 LiDAR | `/scan` via pointcloud_to_laserscan (needs `sudo apt install ros-lyrical-pointcloud-to-laserscan`), and the 3D cloud kept for terrain | Scan overlays the world with no drift at rest |
| B3 3D localisation for terrain | 2D SLAM is fine indoors. For Yosemite and RoboTerrain use LiDAR-inertial odometry (e.g. FAST-LIO2 or KISS-ICP) | Drift < 1 % of distance on a 50 m loop |
| B4 Elevation map | elevation_mapping_cupy (ROS 2 branch) or grid_map: height, slope, roughness, step layers | Map heights within 2 cm of the Gazebo terrain mesh |
| B5 Proprioceptive terrain signals | Per-wheel slip (wheel vs EKF velocity), motor effort, spring deflection, roll/pitch, ToF ground clearance | Slip detector flags a stuck wheel in < 0.5 s in sim |

---

## Stage C: Navigation (Phase 6, adapted to a shape-changing robot)

1. **Nav2 MPPI controller with `motion_model: Omni`** and Smac (2D or State Lattice with omni primitives).
2. **A traversability costmap layer** fed by the elevation map. Nav2 has no standard one, so write it; that is also a publishable engineering contribution.
3. **A dynamic footprint** that follows the measured width, published on `/local_costmap/footprint`. Nav2 supports a dynamic footprint, which removes the "lock the width" rule in the current workflow.
4. Collision monitor plus the ToF cliff layer, as in the workflow.
5. **Gate:** 10 goals on each of Rubicon and a Yosemite meadow-to-talus route. Report success rate, time and minimum stability margin.

---

## Stage D: Reconfiguration and recovery, model-based first (the heart of the robot)

Build a hand-designed controller *before* vision and RL. It is the baseline every later method must beat, and it shows what the mechanism can physically do.

1. **Stability monitor:** compute the force-angle stability margin (Papadopoulos & Rey, ICRA 1996) live from the IMU, the joint states and the CoG table (A1).
2. **Width and height policy:** choose width/height from slope, roughness, step height and passage width (elevation map), plus the live margin. Examples:
   - widen on side slopes;
   - narrow for gaps;
   - raise for steps and rocks;
   - lower for speed and stability.
3. **Stuck detection:** slip > threshold on one wheel, spring at full droop or a long downward ToF range, and body roll.
4. **Stuck-wheel extraction behaviours** (your idea, and the likely main contribution):
   - lift or unload the stuck corner;
   - steer the other three wheels so their combined force points out of the ditch;
   - alternatively, push-pull or inchworm using width and lift (the telescopic arms can "inch").
   - **Gate:** extraction success over a grid of ditch depth (20–80 mm), width and friction. Compare with naive full reverse.
5. **Behaviour tree** that ties navigation, reconfiguration and recovery together (Nav2 BT recovery nodes).

---

## Stage E: Computer vision

1. Terrain segmentation from the D435i: start from a model pretrained on off-road datasets (RELLIS-3D, RUGD, GOOSE), then fine-tune on sim and real images.
2. **Self-supervised labels:** let the robot label terrain by what it *felt* (slip, vibration, spring travel), as in Wild Visual Navigation (Frey et al., RSS 2023) and "How Does It Feel?" (ICRA 2023).
3. **Anticipatory reconfiguration:** predict terrain 1–3 m ahead and change width/height *before* reaching it. **Gate:** smaller roll/pitch and slip spikes at terrain transitions than the reactive Stage D controller.
4. Sim realism for vision: sun position and time of day, textures from NAIP (already in Yosemite), and camera noise and exposure.

---

## Stage F: Integration on the real robot (Phases 7–9)

- Hardware plugin, bring-up ladder, then the Stage A10 courses on the real robot.
- Report the sim-vs-real gap per course: trajectory error, slip curves, tilt, success rate, energy per metre.
- Use the Sim2Real Correlation Coefficient (Kadian et al., RA-L 2020) across configurations.

---

## Stage G: Reinforcement learning (last)

- **Do not train RL in Gazebo.** It runs one world at 0.6 RTF on this laptop, while RL needs 10⁶–10⁹ steps.
- Port a *reduced* model (rigid body, the identified motors, springs, width/lift actuators, heightfield terrain) to **Isaac Lab** or **MuJoCo Playground / mjlab**.
  - On a 4 GB RTX 3050, MuJoCo-Warp or Isaac Lab without rendering is the realistic option.
  - Otherwise use a cloud GPU.
- Training recipe:
  - terrain curriculum (legged_gym style);
  - domain randomisation over the *measured* parameter ranges (A5, A6, A8);
  - teacher–student: the teacher sees privileged terrain, the student sees sensors.
- Evaluate the trained policy back in Gazebo with the full ROS 2 stack, then on the real robot.
- **Closest prior work:** Bouton et al. (NASA JPL), "Learning All-Terrain Locomotion for a Planetary Rover with Actively Articulated Suspension," arXiv 2606.06790 (2026).
  - A 4-wheel rover with active suspension, trained with RL plus terramechanics, transferred zero-shot.
  - It is your main baseline, and it argues *against* an explicit terrain classifier, so design the experiments to answer that.

---

## Research questions worth a paper

Novelty checked against 2018–2026 work on 10 Dec 2026; details and links in `~/swerve_metrics/research/LIT_CHECK.md`.

1. **Terrain-adaptive track width and height on a swerve base.** Novelty: moderate.
   - Does online width/height control driven by the elevation map raise the stability margin and the traversable side-slope, at an acceptable energy cost?
   - Frame it as "when is reconfiguring worth it?": a swerve base with continuous width and per-corner height, map-driven, with a dynamic Nav2 footprint and a measured cost/benefit.
   - Baselines: fixed wide, fixed narrow, reactive IMU control, static optimisation (Iagnemma et al. 2003).
   - Closest work: Reid et al., JFR 2020 (MAMMOTH, footprint/height planning with energy cost); Wang et al., IEEE/ASME T-Mech 2026 (online track-width control, wheel-legged); Zhao et al., RA-L 2025 (ODD, spacing changed while driving). Kleinow et al. SPIE 2022 is a recorded talk only.
2. **Traction-vector extraction from geometric wheel traps.** Novelty: strongest, in this narrower form.
   - Already published: lifting/unloading one corner while driving the others (NASA RP15 / Mini Rover, Shrivastava et al. 2020; MARCEL, Bouton & Gao JFR 2023; ERNEST, Bouton et al. 2026; VIPER's inchworm and wheel-walking modes), and a learned escape policy with an entrapment detector (Promit et al., arXiv 2610.24827, sim only).
   - New (no prior work found): (1) steering the three free wheels so their combined pull points out of the trap; (2) inching sideways with the telescopic width; (3) geometric traps on rigid ground (ditches, rock gaps), which Gazebo models truthfully; (4) trap detection with downward ToF plus spring droop and slip.
   - Baselines: naive reverse, symmetric push-pull/inching (Creager 2015; Moreland et al. 2011), wheel-walking, lift-only (MARCEL/RP15 style).
   - Grid: ditch depth 20–80 mm × width × friction × approach angle. Metrics: success, time, energy, peak tilt; detector time-to-detect and false alarms.
   - Target: IROS 2027 or RA-L with the IROS option (deadline 1 Mar 2027); early sim results fit an IROS/ICRA space- or field-robotics workshop.
3. **Anticipatory vs reactive vs end-to-end reconfiguration.** Novelty: crowded.
   - Perceptive vs blind is shown for legged robots (Miki et al., Sci. Robotics 2022); fair-comparison benchmarks exist for tracked flipper robots (Číhala et al. 2025, 2026), including a case where map-free beat map-based.
   - ERNEST (Bouton et al. 2026) has a look-ahead learned policy but fixed width/wheelbase and no hand-designed baseline.
   - Still open: a 2×2 study (reactive vs look-ahead × model-based vs learned) for width and height. Do it last, or fold a model-based-only version into the RQ1 paper.
4. **A sim-fidelity benchmark for a reconfigurable rover on real lidar terrain.**
   - Measure the Gazebo-vs-real gap in tilt, slip and tip margin as a function of width and height, and how much system identification plus randomisation closes it.
   - The 1:1 Yosemite lidar world is an asset here.
5. **Open-source engineering paper (JOSS or ROSCon talk):**
   - swerve ros2_control controller with module-flip optimisation;
   - elevation-map traversability layer for Nav2;
   - mimic-joint followers and the lift-actuator model for DART;
   - the two terrain suites and the A10 courses.

---

## Key references

All of these were found by searching the web on 10 Dec 2026. All were verified against arXiv or Crossref on 10 Dec 2026 (`~/swerve_metrics/research/LIT_CHECK.md`).

- Iagnemma, Rzepniewski, Dubowsky, Schenker, "Control of robotic vehicles with actively articulated suspensions in rough terrain," *Autonomous Robots* 14(1), 2003.
- Papadopoulos & Rey, "A new measure of tipover stability margin for mobile manipulators," ICRA 1996.
- Grand, Ben Amar, Plumet, Bidaud, "Stability and traction optimization of a reconfigurable wheel-legged robot," *IJRR* 23, 2004.
- Cordes, Kirchner, Babu, "Design and field testing of a rover with an actively articulated suspension system in a Mars analog terrain," *J. Field Robotics* 35, 2018 (SherpaTT).
- Creager et al., "Push–pull locomotion for vehicle extrication," *J. Terramechanics* 57, 2015.
- Moreland, Skonieczny, Asnani, Creager, Oravec, Wettergreen, "Inching locomotion for planetary rover mobility," IEEE Aerospace 2011.
- Shrivastava et al., "Material remodeling and unconventional gaits facilitate locomotion of a robophysical rover over granular terrain," *Science Robotics* 5(42), 2020.
- Kleinow et al., "Autonomous stabilization of a variable-geometry robotic platform," SPIE DCS 2022, presentation only (PC12124), doi:10.1117/12.2620768.
- Bouton et al., "Learning all-terrain locomotion for a planetary rover with actively articulated suspension," arXiv 2606.06790, 2026.
- Lee, Bjelonic, Reske, Wellhausen, Miki, Hutter, "Learning robust autonomous navigation and locomotion for wheeled-legged robots," *Science Robotics* 9(89), 2024.
- Xu, Pan, Xiao, "Reinforcement learning for wheeled mobility on vertically challenging terrain," arXiv 2409.02383 (VW-Chrono).
- Frey et al., "Fast traversability estimation for Wild Visual Navigation," RSS 2023, arXiv 2305.08510.
- Miki et al., "Elevation mapping for locomotion and navigation using GPU," IROS 2022, arXiv 2204.12876.
- Macenski et al., "Open-source, cost-aware kinematically feasible planning for mobile and surface robotics," IEEE Robotics and Automation Practice 2026, doi:10.1109/RAP.2026.3684018 (Smac; arXiv 2401.13078).
- Ishigami et al., "Terramechanics-based model for steering maneuver of planetary exploration rovers on loose soil," *J. Field Robotics* 24(3), 2007.
- Zhang, Dai, Hu, Negrut, "Using high-fidelity discrete element simulation to calibrate an expeditious terramechanics model…," arXiv 2407.18903 (Chrono SCM calibration).
- Kern et al., "Data-driven terramechanics approach towards a realistic real-time simulator for lunar rovers," iSpaRo 2025, pp. 662–668 (arXiv 2601.04547).
- Bjelonic, Tischhauser, Hutter, "Towards bridging the gap: systematic sim-to-real transfer for diverse legged robots," IJRR 2026, doi:10.1177/02783649261459628 (arXiv 2509.06342).
- Hwangbo et al., "Learning agile and dynamic motor skills for legged robots," *Science Robotics* 2019 (actuator networks).
- Kadian et al., "Sim2Real predictivity," RA-L 2020, arXiv 1912.06321.
- Meirion-Griffith & Spenko, small-wheel pressure–sinkage model, *J. Terramechanics* 2011
- Rudin et al., "Learning to walk in minutes…," CoRL 2021, PMLR 164:91–100 (arXiv 2109.11978)
- Wong, *Theory of Ground Vehicles*, 4th ed., 2008
