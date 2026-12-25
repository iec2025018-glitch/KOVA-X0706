# Grip sensing and driving with a broken wheel (first versions)

**`grip_sense.py`:** standing still, the front wheels push gently against the rear wheels until a pair slips. The motor current at that moment gives
the grip. On 100 new robots: mean error 0.07 (always guessing the average: 0.19), slippery or not right in 93 %, moved about 6 mm.

**`self_repair.py`:** the lifts take weight off a broken wheel and the others drive on. The rover is told which wheel failed.
Reached the goal 2.5 m ahead, of 60:

| Slope, fault | Drives as normal | Changes shape |
|---|---|---|
| flat, jammed | 51 | 60 |
| flat, dead | 60 | 60 |
| 8 deg, jammed | 16 | 44 |
| 8 deg, dead | 54 | 60 |
| 14 deg, jammed | 3 | 28 |
| 14 deg, dead | 40 | 45 |

`../faults_and_grip/` adds finding the fault without being told, and choosing the driving width from the grip.
