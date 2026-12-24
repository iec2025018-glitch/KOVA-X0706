# When masqiller changes shape (and when it does not)

masqiller is a 4-wheel swerve rover (about 15 kg, wheel radius 40 mm) that can change its shape while driving.
It can change its **track width** with telescopic arms. Each side moves −120…+108 mm from the home half-track of
238 mm, so the track runs from 236 mm through 476 mm (home) to 692 mm. It can change its **ride height** with four
corner lifts (0–80 mm each). The same lifts let it **lean the body** corner by corner over sprung 4-bar
suspension. The policy node looks up to 2.5 m ahead on the elevation map and turns what it sees into requirements
(for example "at least this wide", "at most this high", "no faster than this"). It intersects them, nearest
first, and slows the robot so the new shape is in place before the feature arrives. A separate leveler adds the
per-corner lean on top. A behaviour tree reacts to the flags the policy raises. The rule of thumb: **by default
the robot stays at home width and the lowest height, and it only changes shape when the terrain gives it a
reason.**

Main code (paths from the repo root):

| Short name | File |
|---|---|
| core | `ros2_ws/src/masqiller_reconfig/scripts/reconfig_core.py` (`DEFAULTS`, `features()`, `Policy`, `TipTable`, `climb_limit_from_motor`) |
| node | `ros2_ws/src/masqiller_reconfig/scripts/reconfig_policy.py` |
| yaml | `ros2_ws/src/masqiller_reconfig/config/reconfig.yaml` (**real defaults**, the same as core `DEFAULTS`) |
| demo | `tests/masqiller_tests/planning/demo/reconf_demo.yaml` (**demo overrides**, see below) |
| leveler | `ros2_ws/src/masqiller_description/scripts/corner_leveler.py` |
| arbiter | `ros2_ws/src/masqiller_reconfig/scripts/lift_arbiter.py` |
| BT | `ros2_ws/src/masqiller_reconfig/scripts/mission_bt.py` |
| guard | `ros2_ws/src/masqiller_description/scripts/stability_guard.py` |

Actuator speeds: width 0.05 m/s, lifts 0.012 m/s (yaml `w_rate`, `h_rate`). A full 80 mm lift therefore takes
about 6.7 s, which is why the robot has to plan ahead.

### Real defaults vs the demo

The demo file changes a few values so that the shape changes are easy to see on video:

| Parameter | Real (yaml) | Demo | Why the demo differs |
|---|---|---|---|
| `tip_reserve_deg` | 10 | **45** | With the real 10° reserve, home width is already safe on every side slope the wheels can grip (see below), so the robot never widens. 45° forces visible widening. |
| `v_nominal` (policy and BT) | 0.20 m/s | 0.75 m/s | Faster demo |
| `v_step` / `v_rough` / `v_side_lean` / `v_slip` | 0.12 / 0.15 / 0.14 / 0.10 | 0.35 / 0.5 / 0.35 / 0.35 | Faster demo |
| `gap_clearance` | 0.017 m per side | 0.035 m per side | Extra margin in passages |
| `lookahead` | 2.5 m | 3.2 m | Starts reshaping earlier |
| `settle_s` | 1.0 s | 0.5 s | Shorter wait after reshaping |

All numbers below are the **real defaults** unless they say "demo".

## When the chassis changes shape

"Distance ahead" is measured from the robot centre along the direction of travel. Map features count from up to
`lookahead` = 2.5 m ahead (`reactive_reach` = 0.45 m in reactive mode).

| Trigger (what the sensors or map see) | What changes | Why (physics) | Threshold and where it comes from |
|---|---|---|---|
| **Side slope** ahead (median cross-slope in the 0.4 m corridor) | Ride height goes to **0**. Width goes to the **narrowest track that still leaves the tip reserve**, but never narrower than home. The leveler **leans** the body (it raises the downhill corners). Speed is capped at 0.14 m/s. | A wider track and a lower centre of gravity both raise the angle at which the robot tips over sideways. Lift 0 leaves the leveler all 80 mm of travel for leaning. | Starts at ≥ 3° (`side_on_deg`). Width rule: tip angle − `tip_reserve_deg` ≥ slope. Tip angles come from `tip_model.py` (URDF) through `TipTable`: 33.7° / 53.5° / 63.1° at narrow / home / wide, lift 0. **Real (reserve 10):** home is enough up to 43.5°, so no widening. **Demo (reserve 45):** home is enough only up to 8.5°. 10° needs offset +16 mm (track 508 mm), 15° needs +68 mm (612 mm), and full width is enough up to 18.1°. |
| Side slope steeper than the **grip limit** | Width is limited to the "crossover" track. Speed is capped at 0.10 m/s. Flag `grip_limited`. | Beyond the grip limit the wheels slide before the robot tips, so a wider track buys nothing. | Slope > atan(μ) − `grip_reserve_deg` (2°). With `mu_default` 0.8 that is 36.7°. (core `requirements`) |
| **Body roll** measured by the IMU (a slope already under the robot) | Same width rule as for a side slope. Speed capped at 0.14 m/s. | Proprioceptive backup in case the map missed the slope. | \|roll\| ≥ `side_on_deg` + 2 = 5° (core `decide`) |
| **Grade** (slope along the direction of travel) | Maximum height is lowered to 80 mm − 0.281 m × tan(grade). For example, at 10° the height is at most 30 mm, and from about 16° it is 0. Uphill, speed is capped at 0.10 m/s (`v_climb`). | A lower body gives more fore/aft tip margin and leaves the leveler pitch travel. Uphill, the motors are near stall. | ≥ 3° (`grade_on_deg`) |
| **Step** (an edge in the ±60 mm band where the wheels roll at the **current** width) | Ride height **rises** to (step − 11 mm), e.g. 9 mm for a 20 mm step and 29 mm for a 40 mm step. Speed capped at 0.12 m/s. | The belly sits 66 mm up at lift 0. The goal is to keep 35 mm clearance over the edge (`belly_clearance`, `clearance`). | ≥ 20 mm (`step_on`). Above 40 mm (`step_climb_max`, from the climbing probe) the flag is `step_too_high`. |
| **Rocks / roughness** (90th-percentile roughness, or the highest point between the wheel tracks) | Ride height **rises** to (protrusion − 31 mm), and to at least 40 mm if roughness ≥ 20 mm. Speed capped at 0.15 m/s. | Belly clearance over rocks. | Roughness ≥ 10 mm (`rough_on`), or protrusion > 11 mm (= 66 − 35 − 20 mm). `rough_raise` = 20 mm. |
| **Ditch / hole** (an unseen band in the map with seen ground on both sides; the D435i cannot see into a ditch) | Ride height **rises** to 39 mm. Speed capped at 0.12 m/s. | Keeps the belly off the rim while one wheel is down. | ≥ 80 mm long (`hole_on`). ≥ 200 mm (`hole_max`) gives the flag `ditch_wide`. Assumed depth is 60 mm (`hole_depth_assumed`). |
| **Gap** between obstacles on the left and right (cells > 0.10 m above the ground, `obstacle_h`) | Width **narrows** to w_max = (gap − 2·`gap_clearance` − 0.706)/2, where 0.706 m is the overall width at home (2 × `half_body_home`). | The robot has to fit through the passage with clearance on each side. | Real: narrows when gap < 0.740 m and is impassable when gap < 0.500 m (`gap_too_narrow`). Demo: < 0.776 m and < 0.536 m. |
| **Live tip margin low** (guard) | Height drops 20 mm below its current value. If a side edge is the worst one, width grows by 30 mm. | Lower centre of gravity and a wider support base. | Margin < 15° (`margin_low`). Below 8° (`margin_crit`) the speed limit is 0, and the BT stops, sets lift 0 and adds +30 mm width if roll is worse than pitch. That state is released above 12° (`margin_crit` + `margin_hysteresis` 4, BT). |
| **Per-corner lean** (leveler, always running) | Downhill or light corners are **raised** above the base height. Corners are never lowered below it. | Moves the centre of gravity back over the wheels and balances the load across the diagonals. | Full gains below 0.03 m/s. Reduced gains up to 0.15 m/s (`drive_level_speed`). Above that, or when turning faster than 0.15 rad/s, the lean is **frozen**. Also frozen while the width is changing and for 2 s after a tilt > 20° or a tilt rate > 15°/s. Tilt deadband is 0.5° at rest and 1.5° while driving (leveler). |

**Speed changes (governor, core `_out`).** Nominal speed is 0.20 m/s. The speed caps above apply from 1.2 m
before a feature. When a feature still needs a shape change larger than the hysteresis, the robot may drive at
most d / (t_remaining + `settle_s`), where d = distance to the feature − 0.24 m (half length) − 0.15 m
(`stop_buffer`). Below 0.04 m/s (`v_creep`) it stops and waits; the reason appears as `wait_<kind>`. Two other
caps: ≥ 2 wheels slipping gives 0.10 m/s, and friction ahead μ < 0.35 (`low_mu`) gives 0.15 m/s. While the margin is
below 18° (guard `warn_deg`), the guard also scales speed down (to a minimum of 0.3 × command) and blocks any
narrowing.

## When it does NOT change

| Situation | What happens | Source |
|---|---|---|
| Flat, open ground | No requirement fires. The robot stays at home width (offset 0, track 476 mm) and lift 0, the lowest centre of gravity and the fastest setting. | `default_width`, `default_height` = 0 |
| Feature below its threshold | Side slope or grade < 3°, step < 20 mm, roughness < 10 mm with protrusion ≤ 11 mm, unseen band < 80 mm, gap ≥ 0.740 m: nothing happens. | yaml |
| Tip margin already safe (real reserve 10°) | On a side slope the robot only lowers and slows. Home width is safe up to 43.5°, which is past the 36.7° grip limit. | `TipTable`, `tip_reserve_deg` |
| Small target changes | Changes smaller than 8 mm of width or 4 mm of lift are ignored, so the target does not jitter. After reshaping, the governor waits `settle_s` (1.0 s). | node, `hysteresis_w/h` |
| A steering module is swinging | Width changes are held while any module is more than 0.3 rad from its target. Flag `width_hold_swing`. | node `swing_gate_rad` |
| A wheel is stuck, hanging or blocked, or the BT asks for `hold` | The current targets are kept (reason `hold`). After a wheel fault the BT freezes the width (`width_frozen`), so a dead wheel is not dragged sideways. | core `decide`, node |
| Two features need different shapes | The nearer feature wins. The farther one waits (`width_conflict` / `height_conflict`). Example: a side slope wants lift 0 while a rock wants a raise. | core `decide` |
| **Motor-limited climb** | Uphill grade above the motor limit (`climb_limited`). The shape cannot add torque: the robot lowers and slows, and the BT treats the grade as impassable. It stops for `impassable_wait_s` (2.0 s; demo 0.5 s), then makes one attempt at `v_attempt` (0.10 m/s; demo 0.3) for `attempt_s` (12 s). | Limit is derived at start-up by `climb_limit_from_motor` from `motor_model.yaml`: JGB37-520 12 V 330 rpm, VNH5019 driver, 11.1 V (3 × 3.7 V), URDF mass 14.96 kg, 90 % torque margin, 0.10 m/s. Result: **3.2°** (stall hold 3.5°). Fallback if the yaml cannot be read: 4°. |
| Gap narrower than minimum width allows | Gap < 0.500 m (demo 0.536 m): even fully narrow does not fit. `gap_too_narrow` makes the BT treat it as impassable. | core |
| Step > 40 mm, ditch ≥ 200 mm, no-go class ahead | The robot still raises where it can, but flags `step_too_high` / `ditch_wide` / `no_go_ahead` (classifier says `riverbed` with score > 0.5). The BT treats all three as impassable. | core, node `no_go_classes` |
| Map older than 2 s | No terrain requirements are applied (`no_map`). Only IMU roll, live margin and slip still act. | node `map_timeout_s` |
| `mode: fixed` or BT `set` | The width and height are fixed values, and the policy logic is skipped. | core `decide` |

## Grass is not a wall: in progress (24 Dec 2026)

**Problem.** The elevation mapper keeps the *highest* depth return in each map cell
(`ros2_ws/src/masqiller_navigation/scripts/elevation_mapper.py`). In tall grass, the highest return is the top of
the grass, not the soil. The depth camera cannot tell soft from solid, so the policy got three false readings:

- Grass more than 0.10 m above the true ground looked like a wall. That made false gaps, so the robot narrowed or
  raised `gap_too_narrow`.
- Grass edges looked like steps over 40 mm, giving `step_too_high`.
- Grass texture looked like roughness, so the robot raised for no reason.

The result was wrong shape changes and refusals on ground the robot could drive over.

**Fix being implemented (design):**

1. **Ground under vegetation.** Estimate the soil height from the low-percentile depth returns in each cell, not the
   highest one.
2. **Vegetation channel.** Store the height between the canopy top and the estimated ground as a separate map
   layer. Steps, walls and roughness are computed from the ground layer, not the canopy.
3. **Camera grass label.** The terrain classifier marks grass. Tall returns count as soft only where the camera
   says "grass".
4. **Proprioceptive confirmation.** Drive into the grass slowly and compare the measured resistance (wheel current
   and slip) with what the motor can deliver. If the wheels push through, it is grass. If the resistance exceeds
   the motor's capability, it is treated as an obstacle.
5. **Hidden solid obstacles** (a rock or stump inside the grass) that stand clearly above the estimated ground are
   **still obstacles**.
6. **Slower speed in grass**, because the robot cannot see the ground directly.

The main session will update this status when the fix lands.

## Why RL cannot fix wrong sensing

A learned policy acts only on what the sensors and map tell it. If grass is mapped as a wall, reinforcement
learning (RL) will simply learn to avoid grass, so perception has to be fixed first. RL is planned for *control*
problems, where the sensing is right but the right action is hard to hand-code:

- slip and stuck-wheel recovery
- climbing near the motor limit
- the timing of shape changes

## Glossary: status codes on `/reconfig/status`

The node publishes JSON with `reasons` (what currently shapes the target), `flags` (warnings), and `caps` (what
limits the speed: a requirement kind, or `wait_<kind>` while it waits for a shape change).

**Reasons** (requirement kinds, core `requirements` / `decide`):

| Code | Meaning |
|---|---|
| `side_slope` | Cross-slope ≥ 3° ahead: lift 0, width for the tip reserve, lean |
| `roll` | IMU roll ≥ 5° under the robot: same as `side_slope` |
| `grade` | Slope along travel ≥ 3°: cap the height; slow uphill |
| `step_up` / `step_down` | Edge ≥ 20 mm in the wheel band: raise, slow |
| `rough` | Roughness or a belly-band rock: raise, slow |
| `ditch` | Unseen band ≥ 80 mm: raise, slow |
| `gap` | Passage < 0.740 m: narrow |
| `margin` | Live tip margin < 15°: lower, widen toward the worst side |
| `slip` | ≥ 2 wheels slipping: slow |
| `low_mu` | Friction ahead < 0.35: slow |
| `leveler_hint` | Minimum width suggested by the leveler (only with the `load_balance` profile) |
| `hold` / `fixed` / `bt_set` | Targets frozen, fixed mode, or set directly by the BT |

**Flags:**

| Code | Meaning | BT treats as impassable? |
|---|---|---|
| `step_too_high` | Step > 40 mm in the wheel band. The band follows the current width, so a narrowed robot can line its wheels up with rocks. | yes |
| `climb_limited` | Uphill grade > the motor-derived limit (3.2° with the 330 rpm motor) | yes |
| `gap_too_narrow` | Gap < 0.500 m: too narrow even at minimum width | yes |
| `ditch_wide` | Unseen band ≥ 200 mm | yes |
| `no_go_ahead` | Classifier sees a no-go class (`riverbed`) with score > 0.5 | yes |
| `grip_limited` | Slope past the grip limit, or slipping on a slope: wheels slide before tipping | no (slows) |
| `tip_limited` | Even full width does not keep the reserve on this slope | no |
| `margin_critical` | Live margin < 8°: speed 0, BT stop-and-lower | separate BT branch |
| `width_conflict` / `height_conflict` | Two requirements disagree; the nearer one wins | no |
| `width_hold_swing` | Width change held while a steering module swings | no |
| `width_frozen` | BT froze the width after a wheel fault | no |
| `no_map` | Elevation map older than 2 s | no |

There is no `side_lean` reason code. `v_side_lean` is only the speed-cap parameter for `side_slope` and `roll`.
