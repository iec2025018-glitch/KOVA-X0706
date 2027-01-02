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

## Stage 3/3: LiDAR rear mount is the default (2 Jan 2027)
Changed: `lidar_post` default `front` -> `rear` (masqiller.urdf.xacro). Old default superseded; `lidar_post:=front` or
`MASQILLER_LIDAR_POST=front` restores it.
Why: the front post blinds the LiDAR about +-13 deg dead ahead and no printable part exists for it. The rear posts
shadow about +-6 deg at the rear diagonals.
Tests: reconf course out and back twice with the rear mount (domain 93). rear1 all PASS; rear2b all driving and safety
checks PASS, log volume WARN (world.log 226 lines per sim minute; joint-limit messages for width_left_joint are in both
runs). The earlier LiDAR job also passed gap/open/maze with rear posts.
Carried through: URDF default and header comment (post visuals were already there; visual only, so mass, CoM and
collision are unchanged in sim), SENSOR_MOUNTS.md, cad_new/README.md. Not needed: self filter (posts are inside
self_filter_box), MuJoCo training (ground-truth height scan), shopping list (row D8 already lists the two tubes).
Still stale: tools/gen.py has no rear-post option (regenerating the xacro would drop it; older than this change);
fastsim/cache/masqiller_sim.urdf is a cached front-post build; test runs made before this change used the front post.

## 5:1 and friction changes: where they reach (2 Jan 2027)
Updated: shopping list L5, component_list, hardware.yaml header, cad_new and description READMEs. Already 5:1:
firmware (both), hardware.yaml scale, sim. Still stale: URDF visual meshes show the 3:1 gear (new parts not printed or
fitted), SHOPPING_LIST.pdf not rebuilt, research/rq5_paper still describes 150 N joint friction for the lifts
(historical draft).
