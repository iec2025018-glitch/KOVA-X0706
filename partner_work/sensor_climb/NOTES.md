# Kerb climb with the rover's own sensors

**Read this first (26 December):** the CAD wheel fork has a side plate 13 mm above the ground that none of these tests had
(found in `docs/SIM_CHECK_REPORT_20261226.md`). With it solid, the final climb code got **0 of 6 on a 40 mm kerb in Gazebo** (`wheel 1 not high enough`), but 35 of 40
in MuJoCo (37 of 40 without it). Why the two differ is not known yet. Until the real part is measured, do not rely on the kerb results below.

Same idea as `../kerb_lift/` (turn, lean away, lift one wheel, carry it over, set it down), but the rover is not told where anything is. It uses the depth
camera, wheel encoders, IMU, and the lift, width and suspension positions, all with errors (listed at the top of `climb_mujoco.py`).

`climb_core.py` holds the whole method and has no simulator code in it, so a ROS 2 node can call `Climber.step(time, sensors)` 20 times a second and pass on the
speeds, lift heights and width it returns. `climb_mujoco.py` and `../gazebo/climb_gz.py` both use this same file.

## Results in MuJoCo (GM37-555 motors, robots not used for tuning)

| Kerb | Lift travel | Really on top | Rover believed it was on top | Median time |
|---|---|---|---|---|
| 40 mm | 80 mm (today) | 90 of 100 | 90 | about 195 s |
| two 40 mm steps, 1.3 m apart | 80 mm (today) | 37 of 40 | 37 | 370 s |
| 80 mm | 160 mm | 84 of 100 | 84 | 143 s |
| two 80 mm steps | 160 mm | 15 of 20 | 15 | 278 s |
| 100 mm | 200 mm | 30 of 40 | 30 | 141 s |
| 60 mm *(earlier version)* | 80 mm (today) | 6 of 20 | | |
| 60 mm *(earlier version)* | 160 mm | 19 of 20 | | |
| 150 mm *(earlier version)* | 290 mm | 0 of 10 | 0 | |

- Just before the climb the rover knows the kerb distance to about 3 mm and the height to about 1 mm.
- 160 and 200 mm lifts run at 20 mm/s and add weight, as in `../long_lift_cad/`. Only 160 mm fits under the arm today.
- Most failures with long lifts: the body passes the 28 degree limit while the last rear wheel goes up.
- The 60 mm rows come from `../body_design/results/climb_check.log`.

## Changed on 26 December: no more false "I am up"

The wheels slip a little while one is carried, so the rover can move less than it thinks. The first version then sometimes said it was up while a wheel hung in front of the edge.

Now, each time a wheel is set down, the rover works out the height of every wheel from the lifts, springs and tilt. A wheel that is not up sits a kerb height below the others: it goes back and lifts that
wheel again, at most 3 times. After the last wheel it drives 10 cm on and checks once more.

| 40 mm kerb, the same 100 new robots | Really on top | Said "up" when it was not |
|---|---|---|
| First version | 88 | 4 |
| This version | 90 | **0** |

Over all five tests above that were run with this version: 0 false in 280 climbs. The rate of finished climbs is about the same; what changed is that the rover knows when it failed.

A second small change: weak motors can stall with a wheel already pressed against the kerb. The rover now takes "driven but standing still for 2 s, close to the kerb" as having reached it.
See `../gazebo_real/`.

## Known limits

- 60 mm with today's 80 mm lifts is not reliable.
- The picture is calculated from the ground shape. `../gazebo_real/` uses a live camera instead.

## Run

`batch.sh` repeats the main table (about 10 minutes). One test: `LIFT_MM=160 LIFT_SPEED=20 ./run.sh 80 25 6001 1 "" lift160`.
