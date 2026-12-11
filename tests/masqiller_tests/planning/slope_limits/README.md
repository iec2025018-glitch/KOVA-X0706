# Motor-limited slope limits for the terrain_layer (11 Dec 2026)

Motor: JGB37-520 12 V 330 rpm, ratio 18.8 (fixed). Script: `motor_slope_limits.py` (reads `motor_model.yaml`;
`--write` regenerates the Nav2 overlays `~/ros2_ws/src/masqiller_navigation/config/terrain_motor_<variant>.yaml`).

## Model (per wheel, gearbox output, 4 wheels share the load equally)
- R = 12 V / 1.2 A = 10.0 ohm, + VNH5019 0.05 = 10.05 ohm; Ko = Kt N = (12 - 0.08*10) / 34.56 rad/s = 0.324 N m/A.
- Drive torque at wheel speed w: tau(w) = Ko eta ((V - Ko w)/R - I0), I0 = 0.08 A (eta 0.297 vendor, 0.6 band).
- Load on an along-track grade theta: (m g r / 4)(sin theta + Crr cos theta) = 1.509 N m x (...), m 15.38 kg, r 0.04 m.
- Thermal (R_th 15 K/W, 120 C max): I_cont = 0.68 A. Stall current 1.17 A heats to 120 C in ~140 s.
- Downhill: reverse-drive braking at standstill Ko (V/R + I0) = 0.38-0.41 N m (no eta in the model's brake path).
  BRAKE/DISABLE board modes hold only friction Ko I0 = 0.026 N m.

## Results (deg of along-track grade)
Design point: V 11.1 V (3S nominal under load), Crr 0.015. Sim point: V 11.8, Crr 0 (Gazebo has ~no rolling loss).

| | eta 0.297 design | eta 0.297 sim | eta 0.6 design | eta 0.6 sim |
|---|---|---|---|---|
| stall torque (N m) | 0.099 | 0.105 | 0.199 | 0.213 |
| hold (w = 0) | 2.9 | 4.0 | 6.7 | 8.1 |
| climb at 0.1 m/s | **2.6** | 3.7 | **6.1** | 7.5 |
| climb at 0.3 m/s | **2.0** | 3.1 | **4.9** | 6.3 |
| thermal continuous | 0.9 | 1.8 | 2.7 | 3.6 |
| downhill hold, drive-brake / BRAKE mode | 15.6 / 1.8 | 15.6 / 1.0 | 15.6 / 1.8 | 15.6 / 1.0 |
| any-heading cap (climb crossed >= 60 deg off fall line) | **5.2** | 7.4 | **12.1** | 14.8 |

Crr 0.03 (packed dirt) lowers the design climb to 1.7 / 5.3. Lateral (side-slope) load needs no motor torque
(wheel rolling direction is level), so sideways the limit is stability (13-30 deg) and grip, not the motor:
along-track grade = atan(tan(slope) cos(angle off the fall line)).

## Validation against sim climbs (slope ladder vx 0.3 m/s, current VNH5019 driver, results_slope_vnh.log)
- eta 0.297 (predicted hold 4.0-4.2, 0.3 m/s 3.1-3.3): 5 deg "slow" 0.12 m/s, 0.43 m (fails), 10+ stall. OK.
- eta 0.6 (predicted hold 8.1-8.5, 0.3 m/s 6.3-6.7): 5 deg success 0.31 m/s; 10 deg 0.05 m/s, 0.34 m (fails); 15 stall. OK
  (the sim reaches ~1 deg beyond the static stall line: effort filter / drive_floor_margin).
- L298N ladder (results_slope330b.log; predicted 3.1 / 6.3): eta 0.297 stalls at 5, eta 0.6 climbs 5, stalls 10. OK.
- Nav2: eta 0.6 Rubicon gate rolled back on ~14 deg (> 8.5); eta 0.297 gate stuck in a 6 deg dip (> 4.2); loc ramp1
  stalled at 10. All above the computed limits. sysid has only synthetic self-tests (no bench motor data yet).

## How the layer uses it (no C++ change)
The layer's uphill term is the grade along the robot->cell line at observation time (not the path's travel
direction; a 2D costmap is isotropic), and cells keep that cost in memory. A slope first seen side-on gets ~0
uphill cost, and descents are never penalised; that is how the planner took the 14 deg slope despite the existing
7.5 deg uphill lethal. The overlay therefore also caps the isotropic slope term:
- `slope_free_deg` = climb at 0.3 m/s; slope lethal = `foreaft_limit_deg` - 2 = any-heading cap (side table kept);
- `uphill_free_deg` / `uphill_full_deg` (lethal) = climb at 0.3 / 0.1 m/s.
Opt-in with `nav.launch.py motor_variant:=<variant>`; the default (no arg) is unchanged. A truly heading-aware
limit (cross a slope sideways, refuse it head-on) needs an MPPI critic on the elevation map, not a costmap layer.
