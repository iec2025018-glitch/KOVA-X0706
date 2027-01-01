# Stepper datasheet and RL transfer check, 31 Dec 2026

## 1. NEMA17 with a real manufacturer datasheet

**Motor: StepperOnline 17HS19-2004S1.** Drawing A0842 rev 0, dated 8.1.2025 (one page), read from a distributor copy:
<https://static.maritex.eu/file/display/5sXxpHH1SP-JwnhJEZ0lhfX-xdYKZRi3/17HS19-2004S1_Full_Datasheet.pdf>
(maker's link, behind a browser check: <https://files.omc-stepperonline.com/17HS19-2004S1_Full_Datasheet.pdf>).
No project file or default was changed to use it. It is a proposal.

| Item | Datasheet | Sim / firmware assume (PR42HS40-1504) |
|---|---|---|
| Step angle | 1.8 deg | 1.8 deg |
| Step accuracy | +/-5 %, non-accumulating (0.09 deg at the motor) | not modelled |
| Rated current | 2.0 A/phase | 1.5 A rated; sim stepper model runs 1.2 A; firmware guide says 1.0 A |
| Resistance | 1.6 ohm +/-10 % | about 1.6 ohm ("typical") |
| Inductance | 3.0 mH +/-20 % | about 3 mH ("typical") |
| Holding torque | 0.59 N m at rated current | 0.40 N m |
| Rotor inertia | 82 g cm2 | 54 g cm2 |
| Size | 42.3 x 42.3 x 48 mm, 5 mm D shaft | 42 x 40 mm |
| Weight | blank ("--") | from the CAD |
| Torque vs speed curve | **not on the datasheet** | estimated curve in `stepper_model.yaml` |
| Detent torque, resonance, vibration, noise | **not on the datasheet** | none |

Microstepping is a driver setting, not a motor figure: firmware and sim use 1/16 (TMC2209, driver still "assumed").

**Vibration amplitude cannot be taken from a datasheet.** Neither this motor's sheet nor the reseller listings give one.
Any vibration in the sim is an estimate until it is measured on the bench.

### What changes if this motor is bought
- At the same current it is nearly no stronger: at 1.4 A it gives about 0.41 N m, the same as the PR42 at 1.5 A.
  The extra torque needs 2.0 A, the TMC2209's rated limit, with about 13 W of heat in the windings. Plan on 1.4 A.
- **Steering:** 3:1 is still not enough; keep the 5:1 recommendation (`STEER_TORQUE_20261231.md`).
- **Lift speed to check:** the firmware limits give width 250, steering 286 and lifts **1200 full steps/s**. At 1200 the
  3 mH winding on a 12 V pack loses a good part of its torque (estimate, no curve on the sheet). Bench-test lift speed.

### Does the sim behave like a stepper?
Not by default. Steering, lift and width are ideal position joints with effort limits (1.2 N m, 400 N, 300 N): no steps,
no lost steps, no vibration. `stepper_model:=true` (opt-in) adds steps, a torque curve and lost steps for steering and
lifts only, with the PR42 estimates above. The width axis has no stepper model.

## 2. Chain drive
None found. No chain or sprocket in the URDF, model generator, firmware or shopping list. Width uses a GT2 belt, lifts use
T8 lead screws, steering has a 3:1 reduction of a type not chosen. ("chain" in the firmware means the 74HC595 chips.)
If the CAD or your design has a chain in the leg, it is not modelled; say so.

## 3. RL: MuJoCo to Yosemite

Policy `mt_plate_s3/best_policy.npz` (trained on the laptop, finished 27 Dec). Fresh MuJoCo episodes, seed 20261231,
100 per task, against the scripted controller. Seed 777 (earlier) in brackets.

| Task | RL success | Scripted success | RL tipped | Scripted tipped |
|---|---|---|---|---|
| Stuck wheel | 36 % (44) | 72 % (75) | 3 % | 0 % |
| Ditch | 39 % (37) | 1 % (1) | 1 % | 0 % |
| Slope | 58 % (48) | 48 % (43) | 11 % | 2 % |
| Side slope | 87 % (78) | 71 % (68) | 10 % | 7 % |
| Kerbs | 65 % (70) | 47 % (50) | 3 % | 0 % |

~~With the 555 motor only, on Yosemite-derived terrain patches inside MuJoCo (seed 20261231): slope RL 52 % vs 44 %, side slope 86 % vs 56 %, kerbs 88 % vs 94 %. So RL helps on ditches, slopes and side slopes, is **worse at freeing a stuck wheel**, and tips more often on slopes. Use it for ditch and side slope; keep the scripted controller for stuck wheels.~~

**[Corrected 1 Jan: the struck figures were labelled "555 motor only" but are all three motors on Yosemite patches (n = 50).]** With the 555 motor only (n = 34 per cell, so roughly ±15 points), seed 20261231: slope RL 65 % vs 47 %, side slope 85 % vs 56 %, kerbs 97 % vs 94 %; seed 777: 47 vs 44, 65 vs 56, 97 vs 94. The slope advantage is not consistent between seeds. RL helps on ditches and side slopes, is **worse at freeing a stuck wheel**, and tips more often on slopes.

**What "transfers" means.** The policy file loads in Gazebo through the existing bridge (160 observations, 14 outputs:
4 steering angles, 4 wheel speeds, 4 lifts, 2 widths). It sees IMU, joint readings, odometry, motor currents and a height
map. It never sees camera pictures or object names. Gazebo differs from MuJoCo in contacts, motor model and height map,
so MuJoCo percentages do not carry over; only Gazebo runs count.

### Gazebo Yosemite kerb trials (31 Dec, ROS domain 65)

Start at lane u 24.6, kerbs of 40 / 60 / 80 mm from u 25.6, pass = u 31.8. One run each, on a loaded laptop.
Command: `DOM=65 [BASELINE=1] CLASS_MAP=... bash rlbridge/rl_yosemite_trial.sh <policy> steps <tag>`.

| Run | Max u | Kerb skill | Result |
|---|---|---|---|
| Scripted only (`s3_base_d65`) | 25.35 | not used | fail: too_many_recoveries |
| RL, stall class picks the skill (`s3_rl_d65`) | 25.35 | never called | fail; 5 `stuck_escape` calls reported ok |
| RL, every stall goes to the kerb skill (`s3_rlsteps_d65`) | 25.47 | 0 of 5 (all 30 s timeouts) | fail |

- **The new policy does not climb the 40 mm kerb in Gazebo** (MuJoCo: kerbs 65-70 %). In the skill it moved at most
  0.53 m of its 2 m goal and turned 0.57-0.76 rad off line. An older policy (`mt`, 25 Dec) got over this kerb.
- **`stuck_escape` "success" is misleading:** it ended ok after 0.4-0.5 s with about 0.12 m moved and "corner on plane
  (h_rel 0-3 mm)", while the rover stayed at the same kerb. Its success test needs a progress condition.
- The stall at a kerb is classed `stuck_corner`, so with the class map the kerb skill is not chosen at all.
- **Not established:** why it fails (contacts, motor model, height map, or control timing under load). One run per mode.

**Conclusion:** the policy file and interface transfer; the kerb behaviour does not. Do not claim RL transfer to Yosemite.
