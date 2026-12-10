# Driving a swerve rover on three wheels: fault-aware allocation for one failed module (draft notes, 11 Dec 2026)

Robot: masqiller, 4-module swerve (4WIS/4WID), telescopic track (0.236-0.692 m), per-corner lifts 0-80 mm, sprung
4-bar suspension, wheel r 0.040 m, 15.38 kg with electronics (2200 mAh), JGB37-520 330 rpm gear motors on VNH5019
drivers, 3S LiPo. Sim: ROS 2 Lyrical + Gazebo Sim 10 (DART), A5 motor + battery model (VNH5019 preset).
Pairs with the triple-BMI088 redundancy (imu_fusion.py): sensing and actuation both degrade gracefully.

<!-- RESULTS_START -->
(results pending)
<!-- RESULTS_END -->

## 1. Problem and fault modes

One swerve module fails; the other three are healthy. Three modes, chosen because they behave differently and need
different handling (all three have happened on Mars rovers: see section 5):

| mode | physical cause | what the failed module still does | consequence for the base |
|---|---|---|---|
| (a) drive dead, free-rolling | open circuit (wire, connector, driver channel) | steers; wheel turns only if the ground turns it | 3 motors carry the traction load; wheel scrubs if mis-steered |
| (b) drive dead, locked | gearbox jam, shorted motor, high-ratio gearbox not back-drivable | steers; wheel does not turn | a skidding contact: drag mu N (~38 N, of the order of the whole stall force of the other three) and a yaw moment |
| (c) steering stuck | stepper / gear jam, lost steps beyond recovery | drives along a fixed angle phi | one non-holonomic constraint: the contact velocity at that module must lie along phi |

A swerve base is kinematically redundant: each module has 2 DoF (angle, speed), the body 3 (vx, vy, wz). With one
module out, the other three still realise every planar twist, so (a) costs only force, not mobility; (b) costs
force and adds a disturbance; (c) removes one DoF of the body twist (the base becomes car-like about that module).

## 2. Method

### 2.1 Fault-aware allocation (swerve_driver.py, fault_mode:=aware; default off = unchanged behaviour)
Body twist t = (vx, vy, wz); module i at r_i; contact velocity v_i = A_i t, A_i = [[1, 0, -y_i], [0, 1, x_i]].
Healthy modules keep the standard inverse kinematics (angle = atan2 of v_i, speed |v_i| / r, nearest equivalent
solution, steering slew, steer gate). Per failed module k:

* **(a) free:** module k is still steered along its own contact velocity v_k (so it rolls, no scrub); its wheel
  command is the rolling speed (ignored by a dead motor); it is excluded from the wheel-speed normalisation; the
  body acceleration limit is scaled by 3/4 (three motors).
* **(b) locked:** a drag constraint. Twist limited to 0.15 m/s and 0.6 rad/s, acceleration x 0.5; steering of k held
  (a locked wheel skids the same in every direction; steering it only adds scrub torque); turns are moved toward the
  locked wheel: the translation correction d minimising |d|^2 + lambda |d + wz x r_k|^2 (the sliding the rotation
  causes at the locked contact) is d = -lambda/(1+lambda) wz x r_k (lambda = 1): a spin in place becomes a turn about
  the midpoint between body centre and locked wheel; straight travel is unchanged. (A first version penalised the
  full sliding velocity |A_k t|^2 in a weighted least squares; it turned a straight 0.3 m/s command into 0.23 rad/s
  of yaw, because rotating about the locked wheel reduces its sliding. Replaced before any sim run.)
* **(c) steer stuck at phi:** admissible twists satisfy a_k . t = 0, a_k = (-sin phi, cos phi, x_k cos phi + y_k sin phi)
  (no contact velocity across the stuck wheel). The commanded twist is projected onto that plane in the W-weighted
  least-squares sense, W = diag(1, 1, L^2), L = |r_k|: t* = t - W^-1 a (a . t) / (a^T W^-1 a). Module k is driven at
  (v_k . e_phi) / r without the steer gate. The instantaneous centre of rotation then always lies on the line through
  module k perpendicular to phi (checked offline: residual cross velocity 0 for four test twists).
* Path following with (c): the tracker releases its heading hold, so the body yaws until the stuck module's angle is
  aligned with the path (a planner that insists on a fixed heading fights the projection).

### 2.2 Odometry (swerve_odometry.py, fault_mode:=aware)
Least squares over the modules' measured (angle, wheel speed); modules with a dead drive (a, b) are left out
(6 equations, 3 unknowns). A stuck-steering module keeps its row: its encoder and measured angle are still right.

### 2.3 Detection bridge (fault_detector.py -> /fault/failed_wheels; latency target < 0.5 s)
Signals the real robot has: encoders, VNH5019 current sense (sim: motor_model.py /motor_model/state), commanded vs
measured steering angle; optional terrain veto from terrain_proprioception.py (/terrain/wheel_states).

| verdict | rule | hold time |
|---|---|---|
| free | wheel driven (request > 2 rad/s), not braking, motor current < 0.03 A (a healthy motor draws its ~0.08 A no-load current while turning) | 0.15 s |
| locked | driven, wheel speed < 25 % of its request while the median of the other driven wheels is > 60 %, current > 0.3 A (stall); vetoed if the terrain node reports >= 2 wheels STUCK / BLOCKED / HANGING (terrain, not a motor) | 0.20 s |
| steer_stuck | steering error > 0.20 rad while every other module tracks within 0.10 rad | 0.25 s |

Verdicts latch until reset. Driver and odometry subscribe to the same topic.

### 2.4 Fault injection (sim only, fault_injection:=true; off by default)
fault_injector.py takes `corner:mode` commands. Drive faults go through motor_model.py (opt-in fault_topic):
**free** = zero torque and zero current, wheel commanded to its free-rolling speed (the contact-point velocity of the
rigid-body twist of the other three modules, projected on the wheel's rolling direction: the sim wheel joint is a
velocity servo, so free rolling has to be emulated); **locked** = wheel servo held at 0 rad/s (its 1.5 N m cap equals
the sliding torque mu N r, so it skids), stall current drawn (the speed PI saturates). **steer_stuck**: the driver's
steering output is relayed with the stuck module's entry replaced. In (a)/(b) the motor model's common load share is
taken over the three healthy wheels.

### 2.5 Evaluation (sim/fault_eval.py, world sim/fault3w.sdf)
Flat ground mu 1.0; ramps of 2/4/6/8/10 deg (2.5 m, 1 m run-up). Ground truth from gz poses. Fault on front_left
(a, b) or front_right steering stuck at 0.35 rad = 20 deg (c). Controllers: **aware** (detector on -> fault-aware
allocation and odometry) vs **naive** (detector off, healthy 4-wheel allocation). Tests: 1.5 m square and a figure-8
(two 0.75 m circles) with a pure-pursuit follower at 0.25 m/s, fault injected 3 s in; cross-track error (distance to
the path) RMS / max and after the fault; recovery = time from the fault until the error stays < 5 cm for 1 s;
odometry end-point error; top speed (0.8 m/s command; driver cap 0.6 m/s); spin in place (1 rad/s); slope ladder
(0.3 m/s, fault from the start); detection latency (injection to verdict).

## 5. Related work and gap (checked 11 Dec 2026; abstracts unless noted)

* **Automotive 4WID/4WIS fault-tolerant control.** Wang & Wang, IEEE TVT 60(9):4276-4287, 2011
  (doi 10.1109/TVT.2011.2172822): active diagnosis of in-wheel motor faults + torque redistribution, CarSim only,
  yaw / lateral dynamics with partial gain loss. Zhang, Zheng, Zhang & Cheng, SAE 2018-01-0560
  (doi 10.4271/2018-01-0560): FDD for steering-actuator failure in a 4WIS/4WID EV + reconfigurable control
  allocation, simulation. Survey: Stolte, arXiv:2103.13671 (2021). Allocation theory: Johansen & Fossen,
  Automatica 49(5):1087-1103, 2013 (doi 10.1016/j.automatica.2013.01.035), generic, no wheel non-holonomic constraints.
* **Wheeled mobile robots.** Roumeliotis, Sukhatme & Bekey, ICRA 1998, and Goel, Dedeoglu, Roumeliotis & Sukhatme,
  ICRA 2000: multiple-model (+ NN) fault detection on Pioneer robots, no reconfiguration. Mishra, Sharma & Mohan,
  Defence Sci. J. 69(4):353-360, 2019 (doi 10.14429/dsj.69.13607): a 4-Mecanum robot keeps full actuation with one
  wheel out (fault assumed known). Ma, Zhang & Sun, arXiv:2512.06444 (2025): Mecanum stall / partial-torque faults,
  simulation. Zhang et al., IEEE Access 2019 (doi 10.1109/ACCESS.2019.2949746): robust torque allocation for a
  redundantly actuated 4-wheel robot (wheel type not checked). Leite, Schafer & Souza, J. Robotics 2012
  (doi 10.1155/2012/694673): 63 stuck-steering combinations on an ExoMars-type rover, crab-like reuse of the nominal
  controller. Heydari Shahna, Mustalahti & Mattila, AIM 2025 (doi 10.1109/AIM64088.2025.11175897): model-free fault
  accommodation on a 6.5 t hydraulic wheeled robot.
* **Closest: Cordie, Roberts, Dunbabin, Dungavell & Bandyopadhyay, Front. Robot. AI 11:1225297, 2024**
  (doi 10.3389/frobt.2024.1225297; full text read): four 2-DoF steer+drive modules (swerve-like); drive locked
  (dragged), steering fixed, both (module ejected); adapts by placing the ICR on the failed module's axis
  (Ackermann-like); Gazebo (550 runs) + hardware. Detection assumed (faults induced by hand); no free-rolling mode,
  no least-squares allocation, no fault-aware odometry.
* **Flight precedents.** MER Spirit, right-front drive lost 2006: driven backwards on 5 wheels, "overcommanding the
  other wheels and steering slightly ... to compensate for the dragging right wheel since the high gear reduction
  prevented the wheel from freewheeling"; turn-in-place ineffective; 5-wheel driving failed above 10 deg (Leger et
  al., IEEE SMC 2005, doi 10.1109/ICSMC.2005.1571411, full text; JPL news 10 Dec 2009). MER Opportunity: right-front
  steering unused since April 2005; left-front steering stalled 4 Jun 2017 turned > 30 deg, then rear-wheel steering
  only (JPL news 23 Jun 2017). Both handled with ground-in-the-loop workarounds.

**Gap.** (1) No work found covers all three modes (free-rolling drive, locked drive, stuck steering) on one swerve /
4WIS base; Cordie 2024 has two of them, the automotive papers one each. (2) Automatic detection + reallocation on a
robot base is rare: Cordie assumes detection, Roumeliotis / Goel detect without reconfiguring, the automotive work
does both only at vehicle-dynamics level in simulation. (3) Steering a dead free wheel along its contact-point
velocity and the explicit least-squares projection onto stuck-angle-compatible twists were not found stated
(closest: Cordie's ICR placement, Leite's crab mode). (4) Fault-aware odometry and low-cost DC-gearmotor platforms are
not addressed. (5) The rover precedents show that high-ratio gearboxes make a dead drive skid (mode b), which
justifies treating it separately from (a).
To check before submission: Arvidson et al. 2008 (JGR, Spirit wheel) not opened; Curiosity wheel wear not used.
