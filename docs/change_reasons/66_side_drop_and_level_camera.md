# Change 66: side drop sensing and a level camera (2 Jan)

## Why
- Object recognition saw furniture late: the only camera is pitched 30 deg down.
- Nothing sensed a drop beside the wheels (crabbing, or driving along an edge).

## What changed
- Level camera `camera_front_link`, base (0.214, 0, 0.30), 62 deg HFOV. Added instead of re-pointing the terrain camera.
  Used by `object_safety` (still opt-in). Switch: `MASQILLER_CAMERA_LEVEL=false`.
- 4 downward ToF on the arms (`tof_{fl,fr,bl,br}_side`), 65 deg down. 75 deg was tried first: wheel stopped 0.8 cm past the edge.
- `side_drop_guard`: only reduces a command; no corner moves toward its drop; no widening over a drop. ON by default in the sim.
  Off: `side_drop_guard:=false` or `MASQ_SIDE_DROP=false`; sensors off: `MASQILLER_SIDE_TOF=false`. OFF by default in real-robot bringup.
- Firmware sensor board table: 12 ToF, side XSHUT GPIO 16-19, addresses 0x38-0x3B.
- Bracket STLs, parts list, shopping list (S1-S4), power (+0.4 W ToF, about 1 W camera).

## Test results (sim only; logs in tests/masqiller_tests/camtof/)
- Platform edge, guard on: crab left 0.15 m/s stopped with 8.9 cm to spare; along edge 6.4 cm; crab right 0.30 m/s 2.7 cm; diagonal 8.0 cm.
- Same, guard off: drove off (margins -14 to -25 cm).
- Reconfiguration course, out and back, guard on: all checks passed, 0 drop events (one run).
- Unit tests: side drop 4, objects 9, ToF table host test passed.
- Object stop distance: see below.

## Stale or not done
- Static `masqiller.urdf` does not have the new parts; `tools/gen.py` would drop the hand-added blocks.
- New links are massless (real: some tens of grams). Brackets have no screw holes and were not printed.
- ESP32 sketch not compiled; 12 ToF on one I2C bus untried. No real camera driver for the front camera.
- Front cliff sensors still act only through Nav2.
- Not covered: slow convergence on an edge at a shallow angle once both sensors on that side see the drop.
