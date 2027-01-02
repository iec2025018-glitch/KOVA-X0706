# 55. LiDAR blind sector ahead: cause and opt-in fix; far goals (1 Jan 2027)

## Cause (proven)
The sim L2 hangs upside down from a plate held by ONE 20 x 20 mm post, 42 mm in front of the L2
(`lidar_hanger_post`, masqiller.urdf.xacro). It shadows every ring within about +-13 deg of straight ahead.
- Ray test against the robot's own visuals: all rings blocked at azimuth 0-9 deg, free from 12 deg.
- Sim: a 30 mm x 0.6 m pole at 0.55 / 0.75 / 1.5 m dead ahead gave 0 /scan points at all three distances.
- Not the cause: self_filter_box, cloud_to_scan.
- Second, smaller shadow: the camera (cradle + yoke, about +-11 deg, rays below about -10 deg). Ahead, the L2
  cannot see things lower than about 0.53 m at the bumper, 0.41 m at 1 m, 0.25 m at 2 m. Moving the post does not
  change this; the depth camera covers it.

## Changes (all opt-in, defaults unchanged)
- `lidar_post:=rear` (env `MASQILLER_LIDAR_POST=rear`, default `front`): two 16 mm tubes behind the L2 at
  x -115, y +-55 mm (base_link). Ahead, behind and sideways are clear; about +-6 deg is shadowed at each rear diagonal.
- narrow_gap.py:
  - `MASQ_GAP_DEPTH=true`: in the opening, also stop for things 0.08-0.6 m high seen by the depth camera.
  - stop threshold 3 -> 2 scan points (a 30 mm pole gives only 2-4). Changed for everyone who runs narrow_gap.
  - a candidate "opening" that cannot be reached, or where the LiDAR sees no opening, no longer ends the run at once
    (it is retried once). Changed for everyone who runs narrow_gap.
- far_goal.py (new; `nav.launch.py far_goals:=true` or `MASQ_FAR_GOALS=true`): goals on /far_goal/goal beyond the
  20 x 20 m window are driven through ~7 m waypoints.

## Tests (plan_arena / maze, SLAM, lidar_post:=rear unless said)
| case | result |
|---|---|
| pole dead ahead, /scan points at 0.55 / 0.75 / 1.5 m | front post 0/0/0, rear posts 4/2/2 |
| 0.25 m block dead ahead | costmap marks it either way (depth camera); depth check sees it at 0.55 m |
| pole appears in the gap, FRONT post (baseline) | hit it (clearance 0.0) |
| 0.6 m pole appears in the gap | stopped, 6.6 cm clear |
| 0.3 m pole appears, depth check on | stopped, 6.4 cm clear |
| 0.62 m gap | 2/2 reached (0.25, 0.28 m); again after the retry change 1/1 (0.08 m) |
| 0.62 m gap, datasheet noise, before retry change | 2/2 reached (0.08, 0.13 m) |
| open goals | 2/2 (0.14, 0.18 m); with noise 2/2 (0.12, 0.31 m) |
| maze | 4/4 (0.05-0.12 m) |
| goal 16 m away (far_goals) | reached, 0.08 m, 4 waypoints |
| 0.40 m opening | never entered; see limits |
Note: the pole, open, maze, far and first gap / noise runs were made before 5:1 steering became the default
(change 60) or while it was being changed; the reruns (gap40, gap40 noise, pole noise, gap, gap noise) used the
current code.

Reruns with the final code (1 Jan 02:28-03:57, another sim running, load 25-40):
| case | result |
|---|---|
| 0.62 m gap | reached, 0.08 m, clearance 5.9 cm |
| 0.62 m gap, datasheet noise | reached, 0.09 m: a false opening beside the start was dropped by the retry rule, then the real gap |
| 0.40 m opening, start 1.3 m from the wall | ~~clean refusal at once~~ **[Corrected 1 Jan from c_gap40_close.txt: refused after 61 sim s and 11.4 m of driving]**, never narrowed (widest route 0.28 m) |
| 0.40 m opening, start 3 m away (x2, one with noise) | refused, but at a false spot elsewhere (see limits) |
| pole in the gap with noise (4 attempts) | NOT TESTED: the run stalled before the pole was due to appear |

## Limits (read before relying on it)
- From 3 m away the robot narrowed at a false "opening" in half-mapped space or noise before refusing the 0.40 m goal.
  The verdict was right both times; only the close start proves the refusal at the gap itself. **[Corrected 1 Jan: it does not; that run also drove 11.4 m before refusing. No run shows a refusal made at the gap.]**
- The goal behind the gap is sometimes approached with a long detour (16-19 m instead of 5.5 m): Nav2 first tries a
  route through unmapped space.
- With sensor noise and a loaded computer (load 25-40, another sim running) Nav2 stalls ("failed to make progress",
  service time-outs) in several runs; stopping for a new obstacle is therefore NOT shown with noise.
- far_goal only sees as far as the window: a dead end longer than that is not solved. Tested with one goal.
- Not tested: moving obstacles, rough ground, rear posts on the real robot.

## What the real bracket needs
- L2 inverted, plate (about 105 x 130 x 6 mm aluminium) held from BEHIND by two tubes about 16 x 1.5 mm, 171 mm long,
  feet at x -115, y +-55 mm from the body centre (L2 axis at x -60). Nothing solid in front of the L2 above the deck.
- The L2 is 90 mm square with corners 64 mm from its axis: keep tubes at least 75 mm from the axis.
- Rough estimate only (two cantilevers, 0.33 kg): first bending mode about 100 Hz. Check it on the real part.
- The camera still shadows low things ahead: keep the depth camera and front ToF for that.
