# Kerb climb with the rover's own sensors

Same idea as `../kerb_lift/` (turn, lean away, lift one wheel, carry it over, set it down), but the rover is not told where anything is. It uses the depth
camera, wheel encoders, IMU, and the lift, width and suspension positions, all with errors (listed at the top of `climb_mujoco.py`).

`climb_core.py` holds the whole method and has no simulator code in it, so a ROS 2 node can call `Climber.step(time, sensors)` 20 times a second and pass on the
speeds, lift heights and width it returns. `climb_mujoco.py` and `../gazebo/climb_gz.py` both use this same file.

## Results in MuJoCo (GM37-555 motors, robots not used for tuning)

| Kerb | Lift travel | Really on top | Rover believed it was on top | Median time |
|---|---|---|---|---|
| 40 mm | 80 mm (today) | 91 of 100 | 97 | about 180 s |
| 60 mm | 80 mm (today) | 6 of 20 | | |
| two 40 mm steps, 1.3 m apart | 80 mm (today) | 39 of 40 | 39 | 367 s |
| 60 mm | 160 mm | 19 of 20 | | |
| 80 mm | 160 mm | 77 of 100 | 77 | 138 s |
| two 80 mm steps | 160 mm | 15 of 20 | 15 | 274 s |
| 100 mm | 200 mm | 33 of 40 | 34 | 135 s |
| 150 mm | 290 mm | 0 of 10 | 0 | |

- Just before the climb the rover knows the kerb distance to about 3 mm and the height to about 1 mm.
- 160 and 200 mm lifts run at 20 mm/s and add weight, as in `../long_lift_cad/`. Only 160 mm fits under the arm today.
- Most failures: the body passes the 28 degree limit while the last rear wheel goes up.
- The 60 mm rows come from `../body_design/results/climb_check.log`.

## Known limits

- At 40 mm, 6 of 100 rovers believed they were up while a wheel hung in front of the edge. The wheels slip while one is carried, so the rover moves less than
  it thinks. Next fix: use the suspension position to check that the wheel really carries weight, and repeat the lift if not.
- 60 mm with today's 80 mm lifts is not reliable.
- The picture is calculated from the ground shape. `../gazebo/runs_camera/` checks the same kerb finder on pictures rendered by Gazebo.

## Run

`batch.sh` repeats the main table (about 10 minutes). One test: `LIFT_MM=160 LIFT_SPEED=20 ./run.sh 80 25 4001 1 "" lift160`.
