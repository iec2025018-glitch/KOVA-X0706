# Soft-soil model for masqiller (sand and mud): method, validation, Gazebo coupling, motor limit

Status: 2026-12-11. The model is validated offline (36 unit tests pass). Sim results are in section 6.

The model removes the rigid-ground limit of RQ2 (stuck-wheel escape, `research/rq2_pilot`). The robot data are:

| Item | Value |
|---|---|
| Wheel | D 80 mm (r 0.040 m), b 30 mm, smooth |
| Mass | 14.96 kg + 0.42 kg electronics |
| Nominal wheel load | W = 37.7 N |
| Motors | JGB37-520 330 rpm with VNH5019 drivers |
| Motor stall torque | T_avail = 0.108 N m per wheel (label stall torque, gearbox η 0.297) |
| Rim force limit | 2.7 N = 0.072 W |

## Files

| File | What it is |
|---|---|
| `~/ros2_ws/src/swerve_sim_env/scripts/roboterrain/terramechanics.py` | Standalone numpy Wong-Reece / Bekker module and soil library (no ROS) |
| `~/ros2_ws/src/swerve_sim_env/scripts/roboterrain/soil_contact.py` | Gazebo coupling node (opt-in) |
| `~/ros2_ws/src/swerve_sim_env/launch/spawn_masqiller.launch.py` | New args `soil_model` (default **false**), `soil_zones`, `soil_resistance`, `soil_grip`, `soil_dig_in`. The defaults are unchanged. |
| `test_terramechanics.py` | 36 unit tests (`python3 -m pytest -q test_terramechanics.py`) |
| `validate_model.py` | Validation against published data. Writes `validation.json`, `fig_dp_slip.png` and `fig_sinkage_slip.png`. `REUSE=1` skips the grid search. |
| `traversability.py` | Required vs available torque per soil. Writes `soil_traversability.yaml` (terrain cost). `T_AVAIL=0.216` writes the η 0.6 variant. |
| `gen_soil_world.py` | Generates `soil_test.sdf`, `soil_test_1ms.sdf` and `soil_zones.yaml` (copies in `swerve_sim_env/worlds/validation/`) |
| `soil_harness.sh`, `soil_campaign.sh`, `soil_tests.py` | Gated sim runs: domain 103, partition `soil_<tag>`, `sim_gate.sh 7500` |
| `plot_sim.py` | Sim figures `fig_sim_*.png` |
| `results/` | Sim results |

## 1. Model (`terramechanics.py`)

The module models one rigid wheel (r, b) under load W at slip s. Slip is s = 1 − v/(rω) when driving and rω/v − 1 when braking.

| Part | Equation |
|---|---|
| Pressure–sinkage (Bekker) | p = (kc/b + kφ) zⁿ |
| Pressure–sinkage (Reece 1965) | p = (c k'c + γ b k'φ)(z/b)ⁿ |
| Pressure–sinkage (small wheel, MG&S 2011) | p = k̂ zⁿ Dᵐ |
| Pressure–sinkage (small wheel, MG&S 2013) | p = k̂ zⁿ (b l)ᵐ |
| Shear (Janosi–Hanamoto) | τ = (c + σ tanφ)(1 − e^(−\|j\|/K)) |
| Shear displacement | j(θ) = r[(θ1 − θ) − (1 − s)(sinθ1 − sinθ)] |
| Stress distribution (Wong & Reece 1967) | Peak at θm = (c1 + c2 s)θ1, with c1 0.43, c2 0.32. Exit angle from the rebound share (0 here). |
| Load | W = r b ∫(σ cos + τ sin) dθ |
| Drawbar pull | DP = r b ∫(τ cos − σ sin) dθ |
| Driving torque | T = r² b ∫τ dθ |

- **Solving.** θ1 is solved by bisection so that the integral carries W. It is capped at θ1 = 89°. If the load is still not carried, the result is flagged `ok=False` (buried).
- **Static sinkage.** A wheel at rest has symmetric contact over ±θ1.
- **Slip-sinkage.** n_eff = n + n1|s| (the Ding et al. 2011 form).
  - n1 = 0.15 for sands and loam. It is fitted to the sinkage–slip shape of Abubakar et al. 2023 (shape RMSE 0.024).
  - n1 = 0 for clays. Reece 1965 found slip-sinkage matters in sand, not clay.
- **Multi-pass dig-in** (stuck wheel, RQ2).
  - A slipping wheel re-shears the soil under it. After a slipped distance d, the soil has seen N = 1 + d/L passes, where L is the contact length.
  - kc, kφ, c and k̂ are scaled by N^(−α).
  - This is an engineering approximation in the spirit of the repetitive-loading data in Wong 2008, ch. 2. **α (0.2–0.35) is not calibrated.**
- **Unit tests.** The 36 tests check:
  - shear limits and the pressure forms;
  - load balance and the Bekker closed-form limit (within 6 %);
  - monotonic static sinkage;
  - DP rising with slip on large wheels;
  - power balance Tω ≥ DP·v (the model never creates energy);
  - slip-sinkage and multi-pass;
  - table interpolation and the WheelSlip fit;
  - a regression against `validation.json`.

### Soil library

| Soil | n | kc (N/m^(n+1)) | kφ (N/m^(n+2)) | c (kPa) | φ (°) | K (mm) | n1 | α | Source |
|---|---|---|---|---|---|---|---|---|---|
| dry_sand | 1.1 | 0.99e3 | 1528.43e3 | 1.04 | 28 | 10 | 0.15 | 0.25 | Wong 2008 Tab. 2.3 (LLL dry sand) |
| **loose_sand** (calibrated) | 0.7 | – | (k̂ 108.08e3, m −0.5, MG&S 2011 form) | 0 | 39 | 7 | 0.15 | 0.25 | Joint fit to Sutoh et al. 2010 (Toyoura sand), section 2 |
| firm_sand | 0.793 | 102e3 | 5301e3 | 1.3 | 31.1 | 12 | 0.15 | 0.25 | LETE sand (Wong 2008; as used in Project Chrono SCM) |
| sandy_loam | 0.7 | 5.27e3 | 1515.04e3 | 1.72 | 29 | 10 | 0.15 | 0.2 | Wong 2008 Tab. 2.3 |
| clay ("mud") | 0.5 | 13.19e3 | 692.15e3 | 4.14 | 13 | 6 | 0 | 0.3 | Wong 2008 Tab. 2.3 (clayey soil, 38 % moisture) |
| wet_clay | 0.7 | 16.03e3 | 1262.53e3 | 2.07 | 10 | 10 | 0 | 0.35 | Wong 2008 Tab. 2.3 (clayey soil, 55 % moisture) |

- K values follow the typical values in Wong 2008, section 2.4.
- c1 and c2 follow Wong & Reece 1967, as used by Ishigami 2007 and Sutoh 2010.

## 2. Validation against published small-wheel data (`validate_model.py`, `validation.json`)

### Data

- **Sutoh, Nagatani & Yoshida (i-SAIRAS 2010).** Toyoura sand, 29.4 N per wheel. Slope-traverse slip of five lugged wheels:
  - D116/b100, D202/b100 and D327/b100;
  - D202/b50 and D202/b150.
  - DP per wheel = (m g/2) sin θ.
- **Abubakar et al. 2023 (arXiv:2308.12431).** Sinkage–slip shape and DP–slip of a D110/b75 wheel (n1 fit).

### Results

**Blind test** (Wong's tabulated dry sand, no fitting): slip RMSE per wheel is 0.17–0.52. The textbook parameters are wrong for Toyoura sand at small diameters.

**Joint fit plus leave-one-wheel-out (LOO) test.** Parameters are fitted on four wheels and the slip is predicted on the fifth.

| Pressure form | Fitted parameters | Joint RMSE | **LOO RMSE (all)** | Worst LOO wheel |
|---|---|---|---|---|
| Bekker | φ 39°, K 7 mm, kφ 241.7e3, n 0.7 | 0.101 | 0.139 | D202/b150, 0.205 |
| Reece | k'φ 356, n 1.3 | 0.102 | 0.145 | D202/b50, 0.22 |
| **MG&S 2011** p = k̂ zⁿ Dᵐ | same and **m = −0.5** | 0.095 | **0.120** | D202/b150, 0.158 |
| MG&S 2013 p = k̂ zⁿ (bl)ᵐ | k 0.05, n 0.5, m 0.25 | 0.100 | 0.164 | D202/b50, 0.22 |

- **D116 only.** A fit to the smallest wheel alone is perfect in sample (0.02) but fails out of sample (0.33–0.50). The joint fit is used.
- **Calibrated loose sand.** MG&S 2011 has the lowest LOO error, so it is used. It also makes the small-wheel correction requested for D80 (section 4). In the table it shows as k̂ = 108 076 Pa·m^(−n−m).
- **DP accuracy at D116** (the wheel nearest masqiller's D80): RMSE 1.0 N = 3.4 % of W.
- **Sinkage–slip shape** (Abubakar 2023): with n1 0.15 the shape RMSE is 0.024. The absolute sinkage is not compared because the soil differs (lunar simulant).

Figures: `fig_dp_slip.png` (DP–slip, model vs measured, blind and fitted) and `fig_sinkage_slip.png`.

## 3. Coupling to Gazebo (`soil_contact.py`, `soil_model:=true`)

### Design (a hybrid)

1. **Sinkage at rest: geometric.** In the soil beds, the collision surface lies z_rest(W) below the visual surface. z_rest is the model's static sinkage at 37.7 N, so the rigid contact sits at the right depth.
2. **Gross traction: implicit, in the solver.**
   - Per soil, the WheelSlip parameters (μ, slip compliance) are fitted to the model's gross traction T(s)/(rW). This is done per multi-pass level.
   - The node sets them through the parameter registry when a wheel enters a zone, and restores the baseline on exit.
   - The motor or ideal controller therefore works against the soil's torque demand. This is how the motor limit enters.
3. **Net resistance: explicit and dissipative.**
   - R = max(0, F_c(s) − DP(s)), where F_c = min(s·Fz_cfg/c, μW) is the traction the WheelSlip contact transmits.
   - R is applied with ApplyLinkWrench at the contact point, on the non-rotating carrier or steer link, as F = −R·max(0, tanh(v/v0))·e_drive with v0 = 0.03 m/s.
   - So the net longitudinal force of a soil wheel is F_c − R = DP(s), the Wong–Reece drawbar pull.
   - The applied force always opposes motion and is zero at rest, so it **never creates energy**. Power is −R·v·tanh ≤ 0.
4. **Inputs.**
   - Wheel load: from the suspension spring, W = k(q − q_ref) + m_unsprung·g.
   - Slip: from the wheel-centre velocity (pose/info, low-passed) and ω from /joint_states.
   - Dig-in: the slipped distance builds up passes N, which decay as exp(−v·dt/L) when the wheel moves on.
5. **Lookup tables.** Tables of DP, T and z over W × s × passes are precomputed (cached in `~/.ros/masqiller_sim/soil_tables`), so the node only interpolates (50 Hz).
6. **Stability.**
   - The physics step is untouched (2 ms; a 1 ms world is generated).
   - The only explicit force is bounded (≤ R) and saturating, with gradient R/v0.
   - ApplyLinkWrench clears are processed in PreUpdate before new wrenches. Re-adding on the same link is racy, so the node alternates between the carrier and steer links.

### No double counting (coordinator point 1)

`terrain_zones.cc` (TerrainZones, used in the Yosemite worlds) already applies Bekker compaction resistance and a Janosi limit. **Chosen:** soil_contact is a separate, mutually exclusive system.

- At start-up, if any `/terrain/*` gz topic exists, the node logs a warning and stays **IDLE**. It never applies a wrench where TerrainZones acts.
- TerrainZones is unchanged.
- The test world `soil_test` has no TerrainZones.
- The preferred long-term path is to port the Wong–Reece tables into TerrainZones (C++), which would replace its closed-form Rc. That was out of scope here because TerrainZones is a shared file.
- Comparison: TerrainZones' closed form (Bekker static z, Rc = b k z^(n+1)/(n+1), Janosi H) gives a similar R/W but different DP. For loose sand it gives DP/W(0.2) = +0.056 where Wong–Reece gives −0.08, so the closed form is optimistic for small wheels (`soil_traversability.yaml`, field `terrainzones_closed_form`).

### Use

```
ros2 launch swerve_sim_env spawn_masqiller.launch.py ... soil_model:=true soil_zones:=<zones.yaml>
# zones.yaml: zones: [{name, soil, box: [xmin, xmax, ymin, ymax], sink}], optional soils: {name: {base: firm_sand, phi_deg: ..}}
# state: ros2 topic echo /soil_contact/state   (per wheel: zone, W, s, z, DP, T, Fc, R, passes, mu, c_long)
```

The world must contain the ApplyLinkWrench system. The soil beds should be sunk by `sink` (gen_soil_world.py shows how).

## 4. Small-wheel correction at D80 (coordinator point 3)

D80 is below the smallest validation wheel (D116). Meirion-Griffith & Spenko 2011 (J. Terramechanics 48:149) showed that Bekker under-predicts sinkage for wheels under about 0.2 m. They proposed p = k̂ zⁿ Dᵐ, and the 2013 paper (J. Terramech. 50:37) used the contact-area form.

- **Is the correction justified?** Yes. On the Sutoh data the diameter-dependent form lowers the LOO error from 0.139 to 0.120.
- **But extrapolating to D80 is uncertain**, so the result is given as a band over the four fitted forms (masqiller, 37.7 N, calibrated loose sand):

| Form | Static z (mm) | Wong–Reece rolling z at s=0 (mm) | T(s=0) (N m) | R(s=0)/W | Best DP/W |
|---|---|---|---|---|---|
| Bekker (no correction) | 29.5 | ≥ 39 (buried: load not carried at θ1 89°) | ≥ 0.71 | ≥ 0.55 | −0.08 |
| **MG&S 2011 (used)** | **19.2** | 35.0 | 0.92 | 0.69 | −0.08 |
| Reece | 10.0 | 19 | 0.60 | 0.47 | +0.02 |
| MG&S 2013 | 36.5 | buried | 0.35 | 0.27 | −0.04 |

- **Effect of the correction (Bekker → MG&S 2011).** The static sinkage falls by 35 % (29.5 → 19.2 mm). The rolling wheel still sinks to about 0.9 r, so required torque and resistance stay of the same order (the Bekker row is a lower bound because it cannot carry the load).
- **Band over all forms:**
  - static sinkage 10–37 mm;
  - required torque 0.35–0.92 N m;
  - R/W 0.27–0.69.
  - **Every member of the band needs 3–9 × the available 0.108 N m**, so the no-go verdict does not depend on the form.
- **Other soils.** The MG&S m = −0.5 size correction k·(D/0.2)^m is applied as the second band member (`mgs_size_corr` in `soil_traversability.yaml`).
  - It lowers static z by about 30 % and R/W by 0.03–0.07.
  - It changes no verdict.

## 5. Motor limit: required vs available torque, no-go terrains, terrain cost (coordinator point 2)

`traversability.py` assumes all four wheels in the soil, W 37.7 N, T_avail 0.108 N m (2.7 N rim force, 0.072 W). The motor and wheel are fixed. The question is which terrains are no-go.

| Soil | Static z (mm) | T(s=0) needed (N m) | Ratio to T_avail | R/W (resistance, s=0) | All 4 wheels in soil | 1 wheel in soil, 3 on firm | Cost |
|---|---|---|---|---|---|---|---|
| dry_sand | 17–23 | 0.62–0.63 | 5.8× | 0.67–0.69 | **no-go** | stuck | 254 |
| loose_sand | 10–37 | 0.35–0.92 | 3–9× | 0.27–0.69 | **no-go** | stuck (most forms) | 254 |
| firm_sand (LETE) | 1.5–2.2 | 0.03–0.05 | 0.3–0.5× | 0.20–0.24 | **no-go** | go | 254 |
| sandy_loam | 3.6–5.3 | 0.12–0.21 | 1.1–1.9× | 0.32–0.39 | **no-go** | stuck | 254 |
| clay ("mud", 38 %) | 1.6–2.5 | 0.03–0.07 | 0.3–0.6× | 0.22–0.28 | **no-go** | go | 254 |
| wet_clay (55 %) | 3.4–5.0 | 0.04–0.08 | 0.4–0.7× | 0.31–0.39 | **no-go** | stuck | 254 |
| Yosemite dirt trail (class 5) | 0.03–0.06 | ≤ 0.001 | – | 0.03–0.05 | **GO** (max slope 1.3–2.0°) | go | 169 |
| Yosemite meadow / marsh / sand bank / forest duff / riverbed (classes 0, 1, 3, 4, 7) | 0.7–23 | – | – | 0.15–0.69 | **no-go** | mixed | 254 |

**Why firm soils are no-go even though T(s=0) < T_avail.** The binding quantity is the rolling (compaction) resistance, not the torque at zero slip.

- Even 1–2 mm of sinkage on an r = 40 mm wheel gives θ1 ≈ 13–19°, and the resistance is R/W ≈ 0.15–0.25.
- The motor can deliver at most 0.072 W.
- At the slip where T(s*) = 0.108 N m, DP is still negative for every soft soil (`motor_point` in the yaml). The wheel stalls before it propels.

**Gearbox efficiency.** The coordinator flagged the η band: label η 0.297, with 0.6–0.8 typical for the gearbox. With η 0.6 (`T_AVAIL=0.216`, `soil_traversability_T0.216.yaml`):

- every soft soil is **still no-go** with all wheels in it, because R/W ≥ 0.15 > 0.143;
- the dirt trail's slope limit rises to about 5°;
- more of the mixed one-wheel and two-wheel cases become "go".

**Terrain cost.** `soil_traversability.yaml` gives, per soil:
- cost 254 (lethal) if the robot is no-go with all wheels in the soil;
- otherwise 252 × (torque needed / available).

`masqiller_terrain_layer` is geometric only (slope, step, roughness) and was not edited. The yaml is meant for a soil-class layer, with the Yosemite class mapping above. Summary: **of the modelled soils, only firm dirt and trail surfaces are passable. Sand, loam, mud, marsh and duff are lethal cells.** The robot can cross a soft patch only if at most about one wheel is in it at a time (the "1 wheel" column).

## 6. Sim results

(filled in below)

## 7. Limitations

- **Extrapolation.** Calibration stops at D116 with lugs and 29.4 N. masqiller has smooth D80 wheels at 37.7 N. The form band in section 4 covers part of this. Lugs raise traction, so the smooth-wheel DP is probably lower still.
- **Validation proxy.** The Sutoh DP comes from slope tests, (m g/2) sin θ. That includes slope-induced load transfer and sinkage.
- **Dig-in.** α is not calibrated, so the dig-in rate (RQ2) is qualitative.
- **Dynamic sinkage is not geometric.** The collision surface is at the static z_rest. Slip-sinkage and dig-in act through the force and grip tables, not through the wheel actually descending. Lateral bulldozing and side-wall forces are ignored (lateral grip is the WheelSlip μ2 = μ).
- **WheelSlip fit residual.** The linear-saturating WheelSlip law cannot reproduce T(s) exactly. For loose sand the RMS of F/W is 0.15, because T(s=0) is already large in that soil. The residual shows up as a traction error, but the net force F_c − R = DP still holds whenever R > 0.
- **Creep at stall.** The resistance is zero at v = 0 so that it stays dissipative. A robot that cannot move therefore creeps at up to about v0·atanh(F_c/R), which is about 0.01–0.03 m/s at v0 0.03 m/s, instead of stopping dead.
- **Latency.** The node runs at 50 Hz. pose/info and joint_states add 20–40 ms of delay. The parameter registry takes about 0.1–0.5 s per WheelSlip change on zone entry and exit.
- **Load estimate.** The load comes from the suspension spring, so it is a quasi-static value (no contact-force sensor).
