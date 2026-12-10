# A6 ground grip: field tests that calibrate the presets

Sim side: `config/masqiller_models/grip_presets.yaml` (numbers), `launch/masq_grip.py` (applies them),
launch arg `surface:=<preset>[,noslip]`. Every preset is marked `uncalibrated: literature` until the tests below
replace its numbers.

## 0. What the sim does with the numbers (measured, so the field numbers go into the right place)

Robot-free check `a6_combine.sdf` (gravity tilted to tan = 0.45, `run_combine.sh`):

| case | wheel/box mu | ground mu | min | product | mean | sim |
|---|---|---|---|---|---|---|
| box_a | 0.5 | 0.8 | 0.5 holds | 0.40 slides | 0.65 holds | holds |
| box_b | 0.4 | 0.8 | 0.4 slides | 0.32 slides | 0.60 holds | slides |
| box_c | 0.8 | 0.4 | 0.4 slides | 0.32 slides | 0.60 holds | slides |
| box_d | 1.0, slip1/2 0.02 | 1.0 | holds | | | creeps (SDF slip is applied) |
| cart, 4 free wheels | 0.3 | 0.3 | slides sideways | | | slides |
| same + WheelSlip | 0.3 | 0.3 | | | | holds (mu forced to 1.0) |
| same, after `gz param` friction_coefficient = 0.3 | | | | | | slides |

* DART combines mu with **min(wheel, ground)** (DART 6.16 `DefaultContactSurfaceHandler`); slip compliances add.
* gz-sim 10 **WheelSlip overrides the contact mu** of the wheel contacts with its parameters
  `WheelSlip.<world>.<model>.<link>.friction_coefficient_primary/secondary` (default 1.0, not settable from SDF).
  `masq_grip.py` pushes the preset mu into them after spawn. With a slip preset the ground mu is ignored.
* Effective mu per world:

| world | ground mu (collision) | surface:=default | surface:=P (WheelSlip) | surface:=P,noslip |
|---|---|---|---|---|
| flat `masqiller_test` | 1.0 (plane), boxes default 1.0 | 1.0 | mu_P | min(mu_P, 1.0) = mu_P |
| rt_maze, rt_inspection, rt_rubicon, rt_island | none set = 1.0 | 1.0 | mu_P | mu_P |
| yosemite | per zone: marsh 0.2, riverbed 0.3, duff 0.35, sand 0.45, trail 0.55, meadow 0.6, asphalt 0.85, granite 0.95 (+ static slip1/2 0.05-0.4 on soft zones, + TerrainZones soil thrust) | zone mu | mu_P everywhere (zones lost!) | min(mu_P, zone) |

* WheelSlip compliance **does act with DART** here (robot runs, `grip_test.py`): preset grass (c_lat 0.75) gave
  side drift tan(beta) = 0.075 / 0.150 / 0.225 / 0.321 at Fy/W 0.1 / 0.2 / 0.3 / 0.4 (= c_lat * Fy/W), while
  `default` (no WheelSlip) gave 0.000 at every load. Longitudinally the slip came out as 0.5 * c_long * Fx/Fz, so
  `masq_grip.py` writes 2 x c_long into the plugin (`LONG_GAIN`); asphalt then measured s = 0.012/0.024/.../0.086
  at DP/W 0.1/0.2/.../0.7 = exactly c_long 0.12 * DP/W.
* With the friction push, the drawbar limit is the preset mu (grass 0.4: holds DP/W 0.4, lost at 0.5;
  asphalt 0.8: holds 0.8, lost at 0.9). Without the push it would be 1.0.

  Use `surface:=default` on Yosemite. To give a RoboTerrain world a surface, use `surface:=P`; or set the
  ground `<mu>` in the world to the surface value and keep `surface:=default` (wheel 1.0, min = ground).

## 1. Pull test (drawbar pull vs slip, and mu) — luggage scale

Gives: `mu` (= peak DP/W, sim has no rolling resistance so use net pull) and `slip_longitudinal`.

Equipment: digital luggage scale (0-50 kg, 10 g, with max-hold), 3 m rope/strap, tape measure, phone video
(60 fps) or the robot's wheel odometry log, a fixed anchor (post, car tow hook) or a helper.

1. Weigh the robot (luggage scale, hanging): W = m g. Record battery level.
2. On the surface, tie the strap to the robot's rear tow point at axle height (horizontal strap), the scale in
   line, the other end to the anchor through a few metres of elastic (bungee): the elastic lets the robot
   creep forward slowly so slip can be measured at a steady pull.
3. Drive forward at 0.3 m/s commanded. Log `/joint_states` (wheel speed omega) and the body speed (tape marks +
   video, or a total station / RTK if you have one; NOT wheel odometry, it reads omega*r).
4. Read the scale (steady value, not the peak) at 4-6 levels of pull: lengthen the bungee or let the helper
   hold back harder. Last point: wheels spinning, robot stopped (slip = 1): that scale reading is DP_max.
5. 3 runs per surface, both directions on slopes.

Turn into numbers, per surface:
* `mu = mu2 = DP_max / W` (DP_max = steady pull at 100 % slip, or the max of the curve if it falls after the
  peak; for TPU on hard ground there is usually no drop).
* slip at each point: `s = 1 - v_body / (omega r)`, r = 0.040 m (or the loaded radius measured at 0 pull: the
  0-pull run gives r_eff = v / omega).
* `slip_longitudinal = c`: fit `s = c * (DP/W)` through the points below ~80 % of DP_max (least squares through
  the origin, c = sum(s*k)/sum(k*k), k = DP/W). In the sim the WheelSlip model is exactly this line, and the
  traction saturates at mu.
* Motor limit check: if the wheels stall before slipping (scale steady, omega -> 0), the pull is torque limited
  (sim: 1.5 N m per wheel = 37.5 N, 150 N for 4) and mu is >= DP/W: repeat with a lighter-loaded test.

## 2. Tilt test (static mu and slide angle) — per surface

Gives: `mu` independently of the motors (check of test 1) and the max holding slope.

A. Board tilt (hard surfaces: asphalt, concrete, granite slab): a plywood board covered with the surface
   (concrete paver, glued sand paper is NOT representative), robot on it with wheels braked (motors held at 0,
   or power off if the gearboxes are not back-drivable: note which). Raise one end slowly; measure the angle
   at which the robot starts to slide (phone inclinometer on the board). `mu_s = tan(theta_slide)`.
   Turn the robot 90 deg on the board for the lateral value (`mu` along the axle) and with modules at 90 deg
   for the rolling-direction value.
B. Natural slopes (grass, dirt, sand, gravel): find slopes of increasing angle (phone inclinometer on a 1 m
   straight edge). Drive straight up at 0.3 m/s: the steepest slope climbed at <50 % slip = theta_max.
   Park across and along the slope: the steepest slope with no creep over 60 s = theta_hold.
   `mu ~= tan(theta_max)` for soft ground (traction limited), compare with DP_max/W from test 1.
   Note: tilting also tips the robot: check that it slides before it tips (tan theta_tip ~ half-track/CoG height).

Sim counterpart: `grip_test.py` phases B (climb) and C (hold) emulate the slope with a force on base_link.

## 3. Coast-down (rolling resistance; not in the sim contact model yet)

Gives: rolling resistance coefficient crr per surface (sim: TerrainZones has crr on Yosemite; the flat and
RoboTerrain worlds have none).

1. Drive at 0.5 m/s on level ground, then cut the motor command to zero torque (free-wheel, if the drivers
   allow coasting; otherwise drop this test and use test 1's pull at 0 slip as crr*W).
2. Measure the distance d to stop (tape) and the start speed v0 (video). Several runs, both directions.
3. `crr = v0^2 / (2 g d)` (minus motor/gear drag measured with the robot on blocks spinning down).
   With motors that cannot free-wheel: tow the robot slowly with the luggage scale, wheels powered off but
   free (or gearbox disengaged): `crr = F_tow / W`.

## 4. Lateral (slip angle) — optional

Side slope or side pull with the luggage scale while driving at 0.3 m/s straight: measure drift angle
beta = atan(v_side / v_forward) vs Fy/W. `slip_lateral = tan(beta) / (Fy/W)` (fit through the origin).
Sim counterpart: `grip_test.py` phase D.

## 5. Writing the results back

Edit `config/masqiller_models/grip_presets.yaml` (symlink install, no rebuild):
```yaml
  grass:
    mu: 0.46            # DP_max/W, 3 runs, 2027-01-15
    mu2: 0.46
    slip_longitudinal: 0.52
    slip_lateral: 0.70
    uncalibrated: field 2027-01-15 pull+tilt, 3 runs   # was: literature
```
Then re-run `grip_test.py` with that preset and compare its table A/B with the field curve (same DP/W -> same
slip within ~0.05; slide angle within 2 deg).

## 6. Sim baseline (flat world, `grip_test.py`, runs `run_<preset>.out`, full tables in `sim_tables.md`)

Slip ratio s = 1 - v/(omega r) at 0.3 m/s; "lost" = robot pushed back / slid. W = 146.8 N.

| preset (mu, c_long, c_lat) | s @ DP/W 0.1 / 0.2 / 0.3 | max DP/W held (s) | lost at | climb / hold max (5 deg steps) | atan(mu) | drift @ Fy/W 0.1 / 0.2 / 0.3 / 0.4 |
|---|---|---|---|---|---|---|
| default (1.0, -, -) | 0 / 0 / 0 | 1.0 (0.50, motor torque limit) | 1.1 | 45 (s 0.65) / 40, slides 45 | 45.0 | 0 / 0 / 0 / 0 deg |
| asphalt (0.8, 0.12, 0.15) | 0.012 / 0.024 / 0.036 | 0.8 (0.19) | 0.9 | 35 / 35, fail 40 | 38.7 | 0.9 / 1.7 / 2.6 / 3.4 deg |
| grass (0.4, 0.6, 0.75) | 0.060 / 0.120 / 0.180 | 0.4 (0.35) | 0.5 | 20 / 20, fail 25 | 21.8 | 4.3 / 8.5 / 12.7 / 18.0 deg |
| grass,noslip (0.4) | 0 / 0 / 0 | 0.4 (0.03) | 0.5 | 20 / 20, fail 25 | 21.8 | 0 / 0 / 0 / 0 deg |
| sand (0.35, 1.4, 1.4) | 0.140 / 0.280 / 0.420 | 0.3 (0.42) | 0.4 | 15 / 15, fail 20 | 19.3 | 8.0 / 15.6 / 22.8 / slides |

Linear part matches the model exactly (s = c_long * DP/W, tan(drift) = c_lat * Fy/W); the limits match
tan(theta) = mu to within the 5 deg step. On a slope WheelSlip uses its constant normal force (36.7 N), so the
climbing slip is c * sin(theta), not c * tan(theta) (asphalt 35 deg: 0.070 measured = 0.12 * sin 35).
Crab at Fy/W 0.2 (grass): drift 8.9 / 2.5 / 0.1 deg at steer 30 / 60 / 90 deg, the rest goes into longitudinal
slip (0.12 / 0.10 / 0.12): the compliances follow the steered wheel (fdir1 on the axle).
