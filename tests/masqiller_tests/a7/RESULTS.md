# A1 (CoG table) and A7 (stability envelope / tilt test): masqiller

Date 2026-12-10. Robot `masqiller`, 14.957 kg. Package not modified. Everything is in this folder:

| file | what |
|---|---|
| `cog.py` | own URDF FK (mimic = multiplier·master + offset, all 50 link inertials), CoG, contact polygon, analytic tip models → `cog_analytic.json` |
| `tilt_test.py`, `run.sh`, `mkworld.py`, `world_*.sdf` | sim tilt test (runtime gravity sweep), harness wrapper, worlds |
| `sim_mid.json`, `sim_nw.json`, `sim_wide.json`, `sim_rigid.json` | raw sim data (static snapshots, full sweep traces) |
| `analyze.py` → `a7_results.json`, `tables.md`, `analytic_table.md` | merged results |

## 1. A1 — CoG and support polygon

FK over `masqiller_sim_sprung.urdf` (a copy of the resolved sim URDF; inertials identical to `urdf/masqiller.urdf`, CoG difference < 0.01 mm).
Mimics from the base URDF: belt stages 1/2/3 = 0.25/0.5/0.75 · arm travel (on base_link), stages 5/6 = 0.25/0.5 · arm travel on top of the arm,
4-bar arms = ±18.18 · suspension. Suspension at its measured sim static position (0.0 mm, see the note below). Steering 0.
Ground = plane through the wheel contacts. CoG x,y are in base_footprint (x forward, y left). Contacts are at the wheel mid-plane.

| width offset | track | ride h | CoG x | CoG y | CoG z (above ground) | wheelbase | support polygon (x, ±y) |
|---|---|---|---|---|---|---|---|
| -0.120 | 0.236 | 0.00 | +0.9 mm | -1.4 mm | 174.9 mm | 0.281 | ±0.1403, ±0.118 |
| -0.120 | 0.236 | 0.04 | +0.9 mm | -1.4 mm | 191.7 mm | 0.281 | ±0.1403, ±0.118 |
| -0.120 | 0.236 | 0.08 | +0.9 mm | -1.4 mm | 208.5 mm | 0.281 | ±0.1403, ±0.118 |
| +0.000 | 0.476 | 0.00 | +0.9 mm | -1.4 mm | 174.9 mm | 0.281 | ±0.1403, ±0.238 |
| +0.000 | 0.476 | 0.04 | +0.9 mm | -1.4 mm | 191.7 mm | 0.281 | ±0.1403, ±0.238 |
| +0.000 | 0.476 | 0.08 | +0.9 mm | -1.4 mm | 208.5 mm | 0.281 | ±0.1403, ±0.238 |
| +0.108 | 0.692 | 0.00 | +0.9 mm | -1.4 mm | 174.9 mm | 0.281 | ±0.1403, ±0.346 |
| +0.108 | 0.692 | 0.04 | +0.9 mm | -1.4 mm | 191.7 mm | 0.281 | ±0.1403, ±0.346 |
| +0.108 | 0.692 | 0.08 | +0.9 mm | -1.4 mm | 208.5 mm | 0.281 | ±0.1403, ±0.346 |

* The width does not move the CoG: the arms and belt stages move symmetrically. With the 30 mm flat wheel, the outer contact edge is ±15 mm further out in y.
* A lift of 40 mm raises the CoG by 16.8 mm. Only 6.5 kg is above the lift screws: 5.5 kg of corner carriages, 0.9 kg of steering and 2.2 kg of wheels and carriers stay down.
* The ground claim from the README was checked on spawned robots. Model pose = base_footprint; its z was 0.00001 m at lift 0 and 0.04001 m at lift 0.040, with the suspension at +0.17/−0.18 mm (front/rear). So base_footprint is on the ground at lift 0 and rises 1:1 with the lift.
* Front/rear static spring loads were 42.3/41.6 N per wheel. That gives CoG x = +1.1 mm, against +0.9 mm from FK.
* Sim spring note: the sim robot sits at s = 0.0 mm. That means its spring alone carries the full corner load (k·0.0192 = 36.7 N). Counting the 0.54 kg unsprung corner mass, the expected value is −2.8 mm. The analytic spring model is calibrated to the sim (s = 0). The −2.8 mm variant moves the predicted tip angles by ≤ 0.4°.

## 2. A7 — analytic tip angles (all 9 configurations)

Textbook value: θ = atan(d/h), with d = distance from the CoG to the downhill edge of the wheel-centre polygon and h = CoG height.
The spring column is the static tip angle with the suspension included. At tip the uphill springs are unloaded (s → −21 mm) and the downhill springs carry everything (up to the +9.5 mm bump stop). The body therefore leans downhill relative to the slope before it tips. The column uses an FK fixed-point solve and includes the 30 mm flat-cylinder wheel edge that the sim uses.
Slide angle at μ = 1.0: 45° (the sim pyramid friction slid at 44°). "Roll" means the side slope (left/right edge). "Pitch" means fore/aft.

| config (width, lift) | d side / d front (m) | h CoG (m) | roll tip textbook atan(d/h) | roll tip with springs (+wheel edge) | pitch tip textbook | pitch tip with springs (steer 0) | slide μ=1 | limiting side slope (μ=1) |
|---|---|---|---|---|---|---|---|---|
| narrow -0.120, 0.00 | 0.117 / 0.139 | 0.175 | 33.7° (L 34.3°) | 31.7° | 38.6° (back 38.9°) | 35.3° | 45.0° | 31.7° (tip) |
| narrow -0.120, 0.04 | 0.117 / 0.139 | 0.192 | 31.3° (L 31.9°) | 29.0° | 36.0° (back 36.4°) | 32.5° | 45.0° | 29.0° (tip) |
| narrow -0.120, 0.08 | 0.117 / 0.139 | 0.208 | 29.2° (L 29.8°) | 26.6° | 33.8° (back 34.1°) | 30.1° | 45.0° | 26.6° (tip) |
| mid +0.000, 0.00 | 0.237 / 0.139 | 0.175 | 53.5° (L 53.9°) | 53.2° | 38.6° (back 38.9°) | 35.3° | 45.0° | 45.0° (slide) |
| mid +0.000, 0.04 | 0.237 / 0.139 | 0.192 | 51.0° (L 51.3°) | 50.7° | 36.0° (back 36.4°) | 32.5° | 45.0° | 45.0° (slide) |
| mid +0.000, 0.08 | 0.237 / 0.139 | 0.208 | 48.6° (L 48.9°) | 48.3° | 33.8° (back 34.1°) | 30.1° | 45.0° | 45.0° (slide) |
| wide +0.108, 0.00 | 0.345 / 0.139 | 0.175 | 63.1° (L 63.3°) | 62.6° | 38.6° (back 38.9°) | 35.3° | 45.0° | 45.0° (slide) |
| wide +0.108, 0.04 | 0.345 / 0.139 | 0.192 | 60.9° (L 61.1°) | 60.5° | 36.0° (back 36.4°) | 32.5° | 45.0° | 45.0° (slide) |
| wide +0.108, 0.08 | 0.345 / 0.139 | 0.208 | 58.8° (L 59.0°) | 58.5° | 33.8° (back 34.1°) | 30.1° | 45.0° | 45.0° (slide) |

Decomposition: suspension compliance costs **−5.3…−5.6° roll at narrow**, −2.0° at mid, −1.4° at wide, and **−3.3…−3.7° in pitch** (short 281 mm wheelbase, 6.3° body pitch at tip).
The flat 30 mm sim wheel edge adds +3.0…3.3° (narrow), +1.7° (mid) and +1.0° (wide) in roll, and +2.8° in pitch with the modules steered 90°.
In roll, edge and springs roughly cancel for mid and wide, but not for narrow.

## 3. A7 — sim tilt test

### Method (why runtime gravity)
* `gz service -l` on the running world lists `/world/<w>/set_physics` (gz.msgs.Physics). I verified on a probe world that its `gravity` field is applied by the DART physics system **at runtime** (a ball started rolling; a second call reversed it).
  So each robot start runs several slow gravity sweeps, one per configuration. Tilted gravity on a flat floor is exactly the same as a rigid tilted plate for quasi-static tipping (uniform field on every link mass). It is better than ApplyLinkWrench: one lateral wrench on one link does not reproduce distributed mass. You would need a wrench of m_i·g·sinθ at every link CoM, plus the normal-component reduction.
* Per case: set the width (`/track_width_offset`), straighten the modules with a short creep, set `/ride_height`, settle with cmd_vel 0 (wheels braked by the velocity servo). Then sweep the gravity tilt: 4°/s up to (prediction − 7°), then **0.3°/s**.
  - Body pose comes from `/world/a7tilt/pose/info`; joints from `/joint_states`.
  - Each wheel's lowest point above the floor is computed from the model pose plus my FK of the measured joints.
  - **Tip = slope angle at which both uphill wheels lose ground contact (> 0.5 mm, last crossing).** The run stops at 4 mm lift, the gravity is set back to vertical and the robot drops back onto 4 wheels for the next case.
  - The uphill springs reached their free-hang value at the same moment. The suspension joint acts as a load cell.
* Mid/wide side slopes tip far above the 45° slide angle. To measure the geometric tip, a static 3 mm stop lip sits 3–4 mm outside the downhill wheels.
  - The lip raises the pivot by 3 mm. The model includes this (+0.4°).
  - In the wide run the lip is spawned at runtime (`/world/a7tilt/create`), aligned to the measured wheel positions.
  - A first wide attempt with a fixed lip was invalid and is not used (`sim_nw.json` → `invalid_runs`): after widening, the robot had drifted 4 mm and one wheel stood on the lip.
* Pitch is tested with the modules steered 90°, so friction holds the robot and not the 1.5 N·m wheel servo. The model for that case uses the cylinder edge in x.
  One extra pitch case with steer 0 measures the realistic parked-nose-down limit.
* Suspension effect measured directly: one run with `rigid_suspension:=true` (narrow roll ×3 + pitch).
  That run used `cascade:=stages`: the 23 g 4-bar arms were fixed because their master joint is fixed. All other runs used `cascade:=true`.
* Sim runs: 5 robot starts (shake-down, mid, narrow(+invalid wide), wide, rigid) and 1 robot-free probe world. Domains 141–144, partitions a141–a144.

### Results (gate: |sim − analytic| ≤ 2°)
"textbook" = rigid atan(d/h) on the wheel-centre polygon. "model" = the same FK with springs, the sim's 30 mm wheel edge (and the 3 mm lip where used).

| config | case | sim | textbook atan(d/h) | Δ | pass ±2° | sim-geometry model | Δ | pass ±2° | note |
|---|---|---|---|---|---|---|---|---|---|
| mid w+0.000 h0.04 | pitch_back | 34.5° | 36.4° | -1.9 | PASS | 34.9° | -0.4 | PASS | uphill_lifted_4mm, slid 4.6 mm, body -6.451° |
| mid w+0.000 h0.00 | pitch_fwd | 37.0° | 38.6° | -1.6 | PASS | 37.3° | -0.3 | PASS | uphill_lifted_4mm, slid 0.3 mm, body 6.464° |
| mid w+0.000 h0.04 | pitch_fwd | 34.2° | 36.0° | -1.8 | PASS | 34.5° | -0.3 | PASS | uphill_lifted_4mm, slid 4.6 mm, body 6.468° |
| mid w+0.000 h0.08 | pitch_fwd | 31.7° | 33.8° | -2.1 | FAIL | 32.1° | -0.4 | PASS | uphill_lifted_4mm, slid 9.1 mm, body 6.479° |
| mid w+0.000 h0.04 | pitch_fwd_steer0 | 31.9° | 36.0° | -4.1 | FAIL | 32.5° | -0.6 | PASS | no lift-off; slid/rolled away from 31.9 deg (limit = run-away onset), slid None mm, body None° |
| narrow w-0.120 h0.00 | roll_right | 31.2° | 33.7° | -2.5 | FAIL | 31.7° | -0.5 | PASS | uphill_lifted_4mm, slid 0.1 mm, body 7.671° |
| narrow w-0.120 h0.04 | roll_right | 28.5° | 31.3° | -2.8 | FAIL | 29.0° | -0.5 | PASS | uphill_lifted_4mm, slid 5.4 mm, body 7.708° |
| narrow w-0.120 h0.08 | roll_right | 26.1° | 29.2° | -3.1 | FAIL | 26.6° | -0.5 | PASS | uphill_lifted_4mm, slid 10.8 mm, body 7.731° |
| mid w+0.000 h0.00 | roll_right | 53.9° | 53.5° | +0.3 | PASS | 53.6° | +0.2 | PASS | uphill_lifted_4mm, slid 4.0 mm, body 3.034° |
| mid w+0.000 h0.04 | roll_right | 51.3° | 51.0° | +0.3 | PASS | 51.1° | +0.2 | PASS | uphill_lifted_4mm, slid 2.5 mm, body 3.217° |
| mid w+0.000 h0.08 | roll_right | 48.9° | 48.6° | +0.3 | PASS | 48.7° | +0.2 | PASS | uphill_lifted_4mm, slid 4.9 mm, body 3.394° |
| wide w+0.108 h0.00 | roll_right | 63.2° | 63.1° | +0.1 | PASS | 63.0° | +0.2 | PASS | uphill_lifted_4mm, slid 3.1 mm, body 1.652° |
| wide w+0.108 h0.04 | roll_right | 61.1° | 60.9° | +0.2 | PASS | 60.9° | +0.2 | PASS | uphill_lifted_4mm, slid 1.5 mm, body 1.763° |
| wide w+0.108 h0.08 | roll_right | 59.0° | 58.8° | +0.2 | PASS | 58.8° | +0.2 | PASS | uphill_lifted_4mm, slid 2.9 mm, body 1.861° |
| narrow w-0.120 h0.04 RIGID | pitch_fwd | 38.8° | 36.0° | +2.8 | FAIL | 38.8° | -0.0 | PASS | no lift-off; slid/rolled away from 38.8 deg (limit = run-away onset), slid None mm, body None° |
| narrow w-0.120 h0.00 RIGID | roll_right | 36.8° | 33.7° | +3.1 | FAIL | 36.9° | -0.1 | PASS | no lift-off; slid/rolled away from 36.8 deg (limit = run-away onset), slid None mm, body None° |
| narrow w-0.120 h0.04 RIGID | roll_right | 34.6° | 31.3° | +3.3 | FAIL | 34.4° | +0.2 | PASS | uphill_lifted_4mm, slid 0.2 mm, body 0.153° |
| narrow w-0.120 h0.08 RIGID | roll_right | 32.4° | 29.2° | +3.2 | FAIL | 32.2° | +0.2 | PASS | uphill_lifted_4mm, slid 0.2 mm, body 0.131° |

* **Against the compliance/geometry model: 18/18 PASS, max |Δ| = 0.6°.** The sprung sim is 0.3–0.5° low in narrow roll and in pitch; mid/wide roll is +0.2° high.
* **Against the textbook rigid polygon: 9/14 sprung cases PASS.**
  - Mid and wide roll pass (+0.1…+0.3°), and so do pitch at lifts 0 and 0.04 (−1.6…−1.9°).
  - **Narrow roll fails (−2.5…−3.1°)**, and so does pitch at lift 0.08 (−2.1°). The suspension compliance explains this: the rigid run shows it directly.
* **Spring effect measured** (rigid run − sprung run), narrow roll: −5.6° / −6.1° / −6.3° (lift 0 / 0.04 / 0.08), against −5.2…−5.6° predicted. Pitch at lift 0.04: −4.6°, against −4.3° predicted.
  At tip the narrow body leans 7.7° on its springs and the mid body 3.0–3.4°. The pitch lean is 6.5°.
* Rigid-suspension sim against the rigid model: within 0.2° (two cases lift off; two cases slid at the moment the uphill wheels unloaded, so the run-away onset is used).
  Rigid sim minus textbook is +3.1…+3.3°, which is the flat-wheel-edge effect, as predicted.
* **Steer 0, nose down (mid, lift 0.04):** the robot rolls away at **31.9°**, before it tips (geometric 32.5°).
  - Near tip the uphill wheels lose their grip. The two downhill wheel servos (1.5 N·m effort cap each) then cannot hold m·g·r·sinθ.
  - The servo-cap model gives 33.4°. It creeps ~6 mm from about 28° before it runs away.
* Lateral slip at μ = 1 started at 44° on every mid/wide side slope (the lip then held the robot).

## 4. Limitations
* Sim wheels are 30 mm flat cylinders. The tip pivot is the rim edge, which gives +1…3° compared with the mid-plane polygon. A real rounded tyre lies between the two, so read the real side-slope tip as about the "springs, centre contact" value: narrow 28.4/25.8/23.5°, mid 51.6/49.0/46.6°, wide 61.7/59.5/57.4° (lift 0/0.04/0.08).
* Static, quasi-static, uniform-friction floor. There are no bumps, no dynamics (driving, braking, steering on the slope), no payload, and no terrain compliance. Payload on top raises h: re-run `cog.py`, which supports it through the URDF.
* Mid/wide tip angles above 44° exist only because of the lip. On a real uniform slope the robot slides first; on a slope with a ledge or obstacle it could tip.
* The sim spring static offset differs from the expected value (s = 0 instead of −2.8 mm). The effect on tip angles is ≤ 0.4°.
* Roll was tested to the right only. The left analytic values are 0.3–0.6° higher (CoG y = −1.4 mm). Pitch-back was tested once (34.5° against 34.9° predicted).

## 5. Recommendation
Limiting angle = min(tip, slide, wheel-hold). Use the conservative real-tyre values (springs, centre contact) and keep a 10° margin for dynamics and terrain:

| config | side-slope limit (governing) | **max side slope to operate** | fore/aft limit (governing) | **max fore/aft slope** |
|---|---|---|---|---|
| narrow −0.120, lift 0 / 0.04 / 0.08 | 28 / 26 / 23° (tip) | **18 / 16 / 13°** | 34 / 32 / 30° (wheel hold ≈ tip) | **24 / 22 / 20°** |
| mid 0, lift 0 / 0.04 / 0.08 | 44° slide (tip 52 / 49 / 47°) | **30°** (grip-limited; ≤ 20° on loose ground, μ ≈ 0.5–0.6) | same | **24 / 22 / 20°** |
| wide +0.108, any lift | 44° slide (tip 62 / 60 / 57°) | **30°** (grip-limited) | same | **24 / 22 / 20°** |

* **On side slopes, widen first, then lower.** Widening from −0.12 to 0 gains ~22° of tip margin. Lowering 80 mm gains only ~5° (narrow) or ~2.5° per 40 mm.
  Never cross a side slope steeper than ~13–18° in the narrow track (the springs alone cost ~5.5° there). From mid width up, side slopes are limited by grip, not by tipping.
* **Fore/aft is the weak axis and width does not help it**. The 281 mm wheelbase against a 175–208 mm CoG height gives a tip of 30–35° with springs, so only lowering helps (−2.5° per 40 mm).
  Drive steep climbs and descents at lift 0. Do not park nose-up or nose-down above ~25°: the 1.5 N·m wheel servo lets the robot roll away at ~32° (mid lift) and it creeps from ~28°.
  On steep ground, park with the modules steered 90° to the fall line, so friction holds the robot instead of the brake.
* Possible improvements:
  - Stiffer springs or a roll/pitch-stiffened suspension, which recovers 2–6°.
  - Use the corner lifts (`corner_leveler`) to counter-lean the body uphill on slopes, which moves the CoG uphill.
  - A larger wheelbase would be the only cure for the fore/aft limit.
