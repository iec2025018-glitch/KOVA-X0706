# More realistic Gazebo tests: live camera, real motor and battery limits

**Read this first (26 December):** the CAD wheel fork has a side plate 13 mm above the ground that none of these tests had
(found in `docs/SIM_CHECK_REPORT_20261226.md`). With it solid, the final climb code got **0 of 6 on a 40 mm kerb in Gazebo** (`wheel 1 not high enough`), but 35 of 40
in MuJoCo (37 of 40 without it). Why the two differ is not known yet. Until the real part is measured, do not rely on the kerb results below.

Same robot model and climb method as `../gazebo/`. New here:

- **Live camera.** Gazebo's depth camera rides on the moving rover and renders 640 x 480 pictures 4 times a second. The climb uses each picture 50 ms after it was taken, with a mounting
  error of up to 0.5 degrees and the same noise as before. There is no Python library for reading Gazebo pictures in this install and no C++ compiler, so one `gz topic --json-output` process
  stays open and the climb reads the pictures from it. The simulation waits for each picture, so none is late or skipped.
- **Motor, driver and battery** (`motor555.py`): GM37-555 with voltage, back-EMF, 5.5 to 6.5 A current limit, gearbox friction and a 3S battery that sags. Copied from the project's
  MuJoCo model (`masq_mj.py`), constants in `motor_555.json`. The wheels are driven by torque.
- Mass (+-10 %), payload (0 to 2 kg), motor and battery charge now vary per robot.

The climb code is `../sensor_climb/climb_core.py`, unchanged.

## Climbs (`batch_climb.sh`, results in `runs/`)

| Kerb | Lift travel | Really on top | Time | Highest tilt |
|---|---|---|---|---|
| 40 mm | 80 mm (today) | **12 of 12** | 164 to 228 s | 19.6 deg |
| 80 mm | 160 mm | **7 of 12** | 144 to 164 s | 29.0 deg |

The rover noticed all five failures itself and stopped. So the motor and battery limits hardly matter at 40 mm, but they make 80 mm clearly harder: without them it is 11 of 12 (`../gazebo/`).

- Seed 1: the battery cut out (62 % charge, 2.67 kg extra, below 9.9 V for more than 1 s).
- Seeds 4, 10, 11 and 12: over the 28 degree tilt limit.

**The motor limit is the cause, not the camera.** The 80 mm climb of seed 4 (weakest motors, 1.22 N m), run earlier with one thing changed at a time (`runs_debug/`, climb code of 25 December):

| Camera | Motor limits | Result |
|---|---|---|
| live | yes | failed |
| calculated | yes | failed, before wheel 3 |
| live | no | climbed, 141 s |

### Noticing the kerb by touch

The kerb distance is a few mm off, so a wheel can already press on the kerb while the rover still tries to roll closer. Strong motors get past this, weak ones stall. `climb_core.py` now has this rule:
if the wheels stand still for 2 s while driven and the next wheel should be close to the kerb, take that as the kerb. On 8 robots that were not used to write the rule (seeds 5 to 12):

| Kerb | Without the rule (`runs_no_touch/`) | With the rule |
|---|---|---|
| 40 mm | 8 of 8 | 8 of 8 |
| 80 mm | 4 of 8, 3 of them stalled | 5 of 8, none stalled |

It ends the stalls, but two of the three stalled robots then went over the tilt limit instead. So it is no clear gain in finished climbs yet.

## Jammed wheel (`batch_fault.sh`, results in `runs_fault/`)

Question: did the missing motor and battery limits hide the benefit of the shape change in Gazebo? **No.** Goal 3 m up the slope within 45 s, 4 robots per cell, one per wheel:

| Slope | Grip | Drives as normal | Finds it and changes shape |
|---|---|---|---|
| 0 deg | 0.6 to 1.0 | 4 of 4 | 4 of 4 |
| 8 deg | 0.6 to 1.0 | 4 of 4 | 4 of 4 |
| 14 deg | 0.6 to 1.0 | 2 of 4 | 2 of 4 |
| 8 deg | 0.4 to 0.6 | 4 of 4 | 4 of 4 |
| 14 deg | 0.4 to 0.6 | 2 of 4 | 2 of 4 |

- With the limits, both ways of driving still do equally well in Gazebo. The jammed wheel was found in 40 of 40 runs.
- When a **rear** wheel jams at 14 degrees, both fail. A jammed **front** wheel is dragged along without trouble.
- The shape change costs about 4.5 s, because the rover stops while it changes shape.

**What stops the rover in MuJoCo** (`why_mujoco_stops.py`, 24 robots per line, driving as normal; the last lines come from a second run, `why_mujoco_stops.txt`): the good wheels spin on the ground. With grip fixed at 0.8, 12 of 24
reach the goal at 8 degrees instead of 5. With motors three times as strong, none do: the wheels reach their full speed and the body stands still. So the difference comes from how the two
simulators model the wheel touching the ground, not from the motors. Gazebo's wheels keep pulling where MuJoCo's slip, even at the lower grip of 0.4 to 0.6 where most MuJoCo robots are.
Which one is right can only be settled with the real rover: jam one front wheel on an 8 degree ramp and see whether it can still drive up.

This work also found a mistake in the simulated jam in `../gazebo/`. It is corrected there.

## Limits

- No ROS 2 stack and no steering or lift motor model. The camera sees the ground and the kerb only: no textures, sunlight or people, and the rover's own parts are not drawn.
- Noise is added to the rendered picture by the script. Few robots per test: these runs show that it works, not a precise success rate.
- The wheel's added gearbox inertia is also put on its other two axes (75 %), because Gazebo refuses the body otherwise.
- A climb takes about 3 to 7 minutes of computer time.
- Not run: two-step climbs, and a dead (freely turning) wheel or no fault with these limits.
