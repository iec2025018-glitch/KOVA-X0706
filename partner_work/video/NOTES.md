# Project video

`KOVA_project_video.mp4` (2 min 46 s, captions, no sound): the rover, kerb climbs, RL examples, how the policy learned, one failure, results and next steps.
**Everything in it is simulation (MuJoCo).** Each clip is one chosen example; the number on screen is the success rate. Slopes are simulated by tilting gravity, so the side slope picture is tilted to match.
Made with an AI assistant.

## Fork side plate: how high must it be?

The CAD has a side plate 13 mm above the ground (see `docs/SIM_CHECK_REPORT_20261226.md`). 40 mm kerb, climb code from `../sensor_climb/`, with the plate's lowest point at different heights:

| Lowest point above ground | Gazebo (8 starts) | MuJoCo (40 rovers) |
|---|---|---|
| 13 mm (as in the CAD) | 1 | 35 |
| 20 mm | 8 | 33 |
| 25 mm | 8 | 35 |
| 30 mm | 8 | 36 |
| 35 mm | 8 | 34 |
| 40 mm | 8 | 37 |
| 45 mm | 8 | 36 |
| no plate | 8 | 37 |

In Gazebo 20 mm or more is enough; aim for 25 mm to have some margin. MuJoCo shows little difference at any height, and why the two differ is not known. Only one kerb height was tried.
The whole plate was moved up in the model; the real part may be shaped differently.
