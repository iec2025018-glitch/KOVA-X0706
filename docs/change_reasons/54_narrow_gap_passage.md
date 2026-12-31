# 54. Passing gaps only the narrowed rover fits (opt-in, 31 Dec)

## Root cause of the 0.62 m gap failure (error 208, planner found no path)
1. The planner's clearance radius is the robot's half LENGTH (0.24 + 0.02 padding = 0.26 m), the same at home
   and narrow width. Resizing therefore never changed what the planner could plan through.
2. 0.62 m leaves only 2 free costmap cells. Parked in front of the gap the planner succeeded (probe1); after
   driving 13 m the mapped walls had grown about 0.1 m into the gap and it failed (probe2, costmap dump).
3. The resize policy takes its travel direction from /cmd_vel, not from a planned path: with no path it had nothing to act on.
4. The home-width robot (0.72 m) cannot physically pass 0.62 m, so MPPI cannot either.

## Change
- `masqiller_navigation/scripts/narrow_gap.py` (new): goal on /narrow_gap/goal, result on /narrow_gap/status.
  Nav2 while a full-width route exists; else: Nav2 to the front of the opening, narrow, wait for the MEASURED width,
  square up to the wall and measure the opening with the LiDAR (need >= 0.56 m), drive straight through, restore width.
- One switch: `MASQ_NARROW_GAP=true` (spawn: also turns on chassis_feedback; nav.launch: starts the node,
  or nav.launch.py narrow_gap:=true). Default off: nothing changes.
- nav2_params.yaml unchanged.

## Test (plan_arena, SLAM, no pre-built map)
| case | result |
|---|---|
| 0.62 m gap, first version | 4/4 passes (gapA x3, gapB x1), ends 0.10-0.21 m from goal |
| 0.62 m gap, final code (wall alignment added) | 4/4 passes (gapC x2, gapD, gapE from the other side), ends 0.08-0.38 m from goal |
| 0.40 m opening in the same wall (gap40) | refused, never narrowed or entered |
| maze, switch on (node idle) | 4/4, ends 0.02-0.10 m, path lengths as without it |
Closest footprint-to-wall distance while passing: about 0.05-0.07 m (geometry allows 0.07).

## Failures found while testing (and what was done)
- Candidate openings at wall corners and far out in unmapped space: now need walls on both sides and a detour <= 2x straight + 6 m.
- One run (gapR4) stopped inside the gap: entry axis was ~12 deg oblique (it halted 0.01 m from the wall, width left narrow).
  Fixed by the wall-face alignment; the passes listed as final code are after it.

## Limits
- Only goals sent to /narrow_gap/goal; plain NavigateToPose behaves as before.
- If it stops inside a gap it stays there, narrow, and reports; no automatic backing out.
- Straight openings in a flat wall only. Not tested on uneven ground, with moving objects, or with sensor noise.
- Unmapped walls count as free, so a goal in an unexplored enclosed room can cause exploration before refusal
  (gapR runs, goal inside the SE room: no clean refusal there; stopped by me).
- The sim LiDAR scan has a blind sector about +-15 deg straight ahead (0.36 m hole in a wall 0.7 m away, results/pscan.txt):
  the in-gap obstacle check can miss a thin object dead ahead. Needs a separate fix.
