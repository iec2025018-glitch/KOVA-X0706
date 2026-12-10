# Reconfiguration policy (D2), anticipation (E3) and mission behaviour tree (D5)

11 Dec 2026. Code: `~/ros2_ws/src/masqiller_reconfig` (ament_cmake, symlink install). Experiments: this folder.
Status: code done and unit-tested (15 synthetic terrains + climb derivation, all OK). Sim evaluation (§2) pending.

## 1. What was built

| Part | Role |
|---|---|
| `scripts/reconfig_core.py` | Pure numpy. Elevation-map features along the path → width / lift / speed requirements, combined nearest-first (a conflicting farther requirement is held as pending). Speed governor. |
| `scripts/reconfig_policy.py` | Node; **only writer of width**. Publishes `/track_width_offset`, `/reconfig/ride_height`, `/reconfig/speed_limit`, `/reconfig/ready`, `/reconfig/status` (JSON). Holds width while any module swings. Tip limits from the URDF (tip_model). Uses `/corner_leveler/width_hint` as a minimum width. |
| `scripts/lift_arbiter.py` | **Only writer of `/lift_controller/commands`**. Priority: `/reconfig/corner_override` (recovery) > corner_leveler (remapped to `/corner_leveler/lift_commands`) > policy common lift. |
| `scripts/bt_lite.py`, `scripts/mission_bt.py` | Minimal BT executor (py_trees not installed) and the mission tree (§1.4). |
| `launch/reconfig.launch.py` | Passes leveler_profile / leveler_imu / leveler_params and motor_variant; forces the leveller's width_command false (one width writer). Spawn with `leveler:=false`. |

### 1.1 Features

Path coordinates u (along) / v (across), 0.10 m bins, 0.40 m corridor.
- Side slope and grade: median gradients over 0.3 m; cells with |grad| > 0.7 (edges) excluded.
- Steps: only in the wheel bands at the current width, against a detrended 30th-percentile ground.
- Belly rock: protrusion within |v| < 0.12 m.
- Gap: wall cells > 0.10 m above ground within ±0.8 m.
- Ditch: unseen 5 cm slices with ground seen on both sides.
- Lookahead: anticipatory 2.5 m, reactive 0.45 m (about what the robot feels at contact).

### 1.2 Rules

| Terrain | Rule |
|---|---|
| Side slope φ | narrowest width with tip(w, h) ≥ φ + 10°, capped at the grip crossover atan(μ); common lift 0. Tip limits narrow / home / wide at lift 0: 28.7 / 51.8 / 61.8° |
| Uphill grade | v ≤ 0.10 m/s; `climb_limited` above the motor-derived limit |
| Step | lift ≥ step − 35 mm clearance; flag above 40 mm |
| Belly rock | raise by protrusion − 31 mm |
| Ditch | raise; flag above 200 mm |
| Gap g | w ≤ (g − 0.034 − 0.706) / 2; 560 mm → −0.095 |
| Margin < 15° | widen, never narrow |
| Slip / low μ | speed caps |

Speed governor: v ≤ (distance − half length − 0.15 m) / (actuation time + settle), width 0.05 m/s, lift 12 mm/s.
Hysteresis 8 mm (width), 4 mm (lift).

**Climb limit from the motor model** (`rc.climb_limit_from_motor`): reads the active variant, driver preset, wheel r 0.040
and URDF mass, margin 0.9; uses the A5 model's `motor_constants` when importable, so a bench-fitted variant propagates.
`climb_max_deg: -1` derives, > 0 overrides. At 14.96 kg, 0.1 m/s, 11.1 V:

| Variant (user's fixed JGB37-520 12 V 330 rpm) | η | Climb | Hold |
|---|---|---|---|
| catalogue `jgb37_520_12v_330rpm` | 0.297 | 3.20° | 3.47° |
| `_eta06` | 0.6 | 6.46° | 7.02° |

At full charge (12.33 V) and no margin the catalogue hold is ~4.3°, matching the ~4° measured in Gazebo.

### 1.3 One writer per actuator

Width: reconfig_policy only. Lifts: lift_arbiter only (recovery override > leveller > common lift).

### 1.4 Mission tree (D5)

Priority order:
1. Safety (`/safety/state`, type detected at run time): E-stop always wins.
2. Stability margin < 8°: stop and lower.
3. Stuck: stop, classify, try the RQ2 extraction strategies in table order, then resume cautiously.
4. Wheel fault (`/fault/failed_wheels`): three-wheel mode.
5. Goal reached: idle.
6. Navigate, with a terrain gate that waits for the configuration before steps, slopes and gaps.

| Stuck class | Strategies in order |
|---|---|
| corner_in_hole | reverse, push-pull, unload + reverse, traction vector |
| blocked_front | reverse, push-pull |
| axle_in_ditch | push-pull, reverse, traction vector |

Backends: waypoint follow (used for the evaluation); Nav2 NavigateToPose + `/speed_limit` (written, not exercised).
Stubs: `/safety/state`; the driver's fault_mode (if absent, speed capped at 0.1 m/s).

## 2. Evaluation (pending)

**First probe row (catalogue motor, η 0.297, lift 0):** the **30 mm step was not crossed**. Stall at x = 0.85 m (pass
mark 2.2 m); the front wheels got ~27 mm up the face (front wheel z peak 0.067 m); pitch peak 8.8°; margin ≥ 26.8°;
guard "ok". The drive torque is the limit, not tipping: h/r = 0.75 needs a horizontal push of several times the
wheel load at the front wheel, against ~0.07 W available per wheel. `step_climb_max` (now 0.040 m) will be lowered
from the full probe (both η passes).

**Second row (45 mm, same setup):** stall at x = 0.82 m; front wheel z peak 0.040 m (never left the ground; 45 mm is
taller than the 40 mm wheel radius, so it cannot be rolled at all); pitch 2.4°; margin ≥ 33.2°; guard "ok".

**Third row (45 mm, lift 80 mm):** same stall (x 0.82 m, front wheel z 0.040 m); pitch 1.2°; margin ≥ 29.2°. Raising the
body does not help: belly clearance is not the limit; the wheel-radius geometry plus drive torque is.

- **probe1** (`results/probe.csv`, `results/probe1.txt`): validation_courses, motor_model on, guard on. Steps 30/45/60 mm, 120 mm ditch at lift 0 vs 80 mm, 20° side slope narrow+high vs home, 560 mm gap at w −0.09, 5° slope; two motor passes (m330, m330_eta06). Sets `step_climb_max` (now 0.040).
- **mix1** (`results/mixed.csv`, `results/mix1.txt`, `traces/`): `worlds/reconfig_mixed.sdf` (560 mm gap, 60 mm rock, 25° side slope with twisted transitions, C4 ditch). Modes: anticipatory, reactive, fixed_home, fixed_narrow_high. Metrics: success, time, minimum margin, peak roll/pitch per window, slip/stuck onsets, recoveries, BT events. This is the **E3 gate**.

Cleanup if needed: `killpart.sh <partition>` (kills only PIDs with domain 111 and that partition).
