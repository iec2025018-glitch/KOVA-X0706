# 70. Known code faults (2 Jan 2027)
Sim and code only; nothing built or measured. Old values are kept here.

| Fault | Was (superseded) | Now | Why / evidence |
|---|---|---|---|
| RL skill blind right after start-up | nothing mapped under the wheels -> whole height scan 0 | reference = median of known cells within 0.45 m of a wheel; status flag `map_ref_estimated` | the rover has not driven over that ground yet. Unit test only, not rerun in Gazebo |
| RL skill position when `/odometry/filtered` is > 0.3 s late | raw `/odom` pose (another frame) | raw pose moved into the filtered frame (`OdomAnchor`) | terrain was sampled in the wrong place. Unit test only |
| Stepper lifts in sim carried no load | `sim_friction_n: 150` subtracted | 0 | joint effort does not contain that friction. Sim run f66_load: 16.9-17.1 N per leg, no lost steps at 40 mm. Earlier stepper-lift load results are invalid |
| Drive motor model mass | fallback 14.96 kg | 16.31 kg | fallback only: at run time the URDF sum is already used, so this changes no default result |

Tests: `masqiller_reconfig/test/test_rl_scan_odom.py` (new) with the other `test_rl_*.py`.

## 5:1 steering drive (superseding "no 80-tooth pulley or bracket")
`masqiller_description/tools/make_steer5.py` -> `meshes/cad_new/steer5_pulley80.stl` (drop-in for the CAD 3:1 spur gear: same
bore and screw holes, measured on the mesh) and `steer5_motor_slots_cutter.stl` (motor moves from 40.0 to 40.9 mm). 16T
pulley and 188 mm GT2 belt to buy. About 5 teeth in mesh on the 16T pulley: below the usual 6, bench-test. Not printed.
