# Finding a broken wheel, and choosing the width from the grip

## Broken wheel (`auto_fault.py`, MuJoCo)

The rover compares wheel speed and motor current with what it asked for. A wheel is **jammed** when it turns at under 25 % of the requested speed while the
others follow and the motor draws current, and **dead** when it draws no current while it should drive. After 0.6 s of this, the lifts take weight off
that wheel and the rover drives on. The rules come from `ros2_ws/.../fault_detector.py`, with three changes:
- the other wheels only need to turn at 30 % of the requested speed, not 60 % (`MED`). Uphill, the old value missed many jams;
- it waits 0.6 s before deciding;
- it does not judge while the rover is slowing down (that gave false alarms).

The fault starts at a random moment. Reached a goal 3 m ahead, out of 60 (new robots, seed 2026):

| Slope | Fault | Drives as normal | Finds it and changes shape | Found the right wheel |
|---|---|---|---|---|
| 0 deg | jammed | 51 | 57 | 57 |
| 0 deg | dead | 60 | 60 | 42 |
| 8 deg | jammed | 14 | 36 | 54 |
| 8 deg | dead | 57 | 58 | 57 |
| 14 deg | jammed | 0 | 26 | 44 |
| 14 deg | dead | 42 | 41 | 57 |

- The shape change helps a lot with a **jammed** wheel. A **dead** wheel rolls along freely, so it makes no real difference there.
- With no fault, it raised a false alarm in 11 of 180 runs. It then changed shape for nothing, but still reached the goal as often as normal driving (173 and 173 of 180).
- With the old 60 % rule it found 34 of 60 jams at 8 degrees and 17 of 60 at 14 degrees (seed 777, `results/auto_fault.log`).

## Grip and width (`grip_width.py`, MuJoCo)

The rover feels the grip on flat ground, then picks the narrowest width that is safe against tipping, or refuses the slope. 100 random side slopes of 5 to
30 degrees with grip 0.2 to 1.0; 81 of them are physically possible:

| Rover | Crossed | Failed | Refused | Refused although possible |
|---|---|---|---|---|
| always narrow | 67 | 33 | 0 | 0 |
| always wide | 68 | 32 | 0 | 0 |
| assumes average grip | 65 | 26 | 9 | 6 |
| feels the grip | 66 | 8 | 26 | 8 |

Heading and goal use the true position. Broken lifts and broken steering were not tested. Gazebo results are in `../gazebo/NOTES.md`.
