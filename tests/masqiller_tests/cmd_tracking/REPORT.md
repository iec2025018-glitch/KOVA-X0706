# Command tracking: are commands attained in sim? (31 Dec 2026)

## Answer
In the sim, yes: width, lift height, steering angle, wheel speed and body velocity all reach what is commanded, on
flat ground, 10 and 20 degree slopes and with 6 kg extra. This does **not** show that the real robot will: the width
joint is much stronger than the planned stepper, and by default the other joints are ideal servos.

| Axis | Commanded | Achieved in sim | Time / speed | Real hardware (estimate, unbenched) |
|---|---|---|---|---|
| Lift height | 0 to 80 mm | exact (0.1 mm), no overshoot | 6.1 s for 80 mm (11.8 mm/s) | same speed limit 12 mm/s; sim allows 400 N per leg, real force not checked here |
| Chassis width | -120 to +108 mm per side | exact, no overshoot | 2.3 s / 4.7 s (43-44 mm/s) | firmware allows 50 mm/s; sim pushes 300 N, belt stepper about 60 N (width force test is a separate job) |
| Steering (ideal servo, default) | -90 to +90 deg | 0.0 deg end error | peak 2.8 rad/s; lags up to 17 deg while moving | sim torque limit 1.2 Nm; 3:1 stepper is marginal (docs/STEER_TORQUE_20261231.md) |
| Steering (`stepper_model:=true`, encoders) | -90 to +90 deg | ends 1.8 deg short at +-90 (firmware soft limit is 1.5 deg), else 0.2-0.7 deg | lags up to 26 deg while moving | **the model loses steps** (about 50-85 slip events per module in one 205 s run); the encoder correction recovers them |
| Lift (`stepper_model:=true`) | 0 to 80 mm | exact, no lost steps | 6.2 s | |
| Wheel speed | up to 15 rad/s | exact with the 555 motor model | 0.9 s from rest to 0.6 m/s | 250 rpm no-load = 26 rad/s, so 15 rad/s is reachable |
| Body speed | 0.2 to 0.6 m/s, sideways 0.3 | within 1-3 % | follows wheels | |
| Turn on the spot | 1.0 rad/s | 0.97-1.00 rad/s | 0.8-2.2 s (wheels turn first) | |
| Speed above the limit | 1.0 m/s | **0.6 m/s, silently clipped** (wheel cap 15 rad/s) | | |

## Things to act on
1. **Defaults are ideal.** `spawn_masqiller.launch.py` has `motor_model:=false` and `stepper_model:=false`. Without
   them wheels and joints simply do what they are told. All runs here used `motor_model:=true` (555 is its default).
2. **Slopes may overheat the 555.** Computed (not simulated): 16.3 kg needs about 0.28 Nm per wheel on 10 deg and
   0.55 Nm on 20 deg. The datasheet's rated torque is 0.26 Nm, gearbox maximum 0.78 Nm. The sim climbs 20 deg at
   0.6 m/s; it says nothing about holding that for minutes.
3. **Current peaks in sim exceed the fuse rating:** 31 A in a tight arc, 35-38 A when spinning (30 A fuse). The
   planned 6.5 A per motor limit is enforced neither by the firmware nor by the sim (sim: 12 A).
4. **Sim wheel torque limit (1.5 Nm) is above the gearbox rating (0.78 Nm).**
5. With 6 kg extra the body sits about 8 mm lower (suspension); the lift joint still reads 80 mm. Lift position is
   not ground clearance.
6. One unexplained event: in the first flat run `/joint_states` froze at sim time 175.9 s during combined lift,
   width and driving. The same motions passed in two later runs (stepper run and a rerun), so it is not a
   repeatable tracking fault. Cause unknown.

## Command chain (topic graph read from the running system)
```
goal -> bt_navigator -> planner_server -> controller_server --/cmd_vel_nav--> velocity_smoother
      --/cmd_vel_smoothed--> collision_monitor --/cmd_vel--> swerve_driver
reconfig_policy --/track_width_offset--> swerve_driver
reconfig_policy --/reconfig/ride_height--> corner_leveler + lift_arbiter --/lift_controller/commands--> lift_actuator
swerve_driver --/steering_controller/commands--> steering_controller -> gz joints
swerve_driver --/width_controller/commands----> width_controller    -> gz joints
swerve_driver --/wheel_controller/commands----> motor_model --/wheel_controller/motor--> wheel_controller -> gz
/ride_height -> swerve_driver --/lift_controller/commands--> lift_actuator --/lift_controller/slewed--> lift_controller
feedback: joint_state_broadcaster --/joint_states--> driver, odometry, reconfig, leveler, motor model, costmaps
```
- **Who decides:** Nav2 decides where and how fast; reconfig_policy decides width and height (written rules);
  swerve_driver turns both into joint commands.
- `/reconfig/speed_limit` had **no subscriber** in this setup (mission_bt, `bt:=true`, was not running).
- With the reconfiguration stack running, do not publish `/ride_height` yourself: swerve_driver would then command
  the lifts alongside lift_arbiter.
- Opt-in nodes not in this graph: stability_guard and object_safety sit between `/cmd_vel` and the driver.
- Verified live: the nodes, topics, publishers and subscribers above. Not exercised: Nav2 actually driving a goal.

## Method and limits
`run.sh` + `track.py` + `analyze.py`; per-run tables in `results/*.md`; raw data (544 MB) kept locally in
`~/swerve_metrics/cmd_tracking_data` (copy the .json/.pose back into results/ to re-run analyze.py).
Flat world and tilted-slab worlds, friction 1.0, sensors off, ground truth from gz. One run per condition. Ramp
command tested on wheel speed only (width and lift are rate-limited by their own nodes). Rough ground, obstacles
and jammed joints not tested. Motor, stepper and torque numbers are datasheet or typical values, not bench data.
