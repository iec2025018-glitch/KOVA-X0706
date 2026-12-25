# Kerb climb, first version (true positions)

The rover turns so its wheels reach the kerb one by one, leans the body away from the wheel, lifts it, carries it over and sets it down.
This version is told the true position of the rover and the kerb. `../sensor_climb/` is the version that uses the camera and the wheel sensors.

MuJoCo, GM37-555 motors, robots with random mass, payload, grip, battery and delays (seed 2026):

| Kerb | Full climbs |
|---|---|
| 40 mm | 100 of 100 |
| 60 mm | 70 of 100 |
| 80 mm | 0 of 40 |
| two 40 mm steps, 1 m apart (seed 777) | 40 of 40 |

Changing one part at a time at 60 mm (40 robots each, other settings not tuned again): no body turn 0, no lean 0, 49 mm narrower
per side 2, 111 mm wider per side 0.

- `climb_v3.py`: the climb. Run it with `../run_all.sh climb v3all 60 100 2026`.
- An attempt stops at 28 degrees of tilt, as on the robot.
