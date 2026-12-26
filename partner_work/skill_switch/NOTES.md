# The switch: which controller for which situation

`mission_bt` already has a switch (`rl_skills`, off by default). **Its defaults send stuck wheels and ditches to `rl_runs/mt`, which almost never solves them.**
The GPU policy does. `switch_settings.yaml` changes only that, with parameters that already exist (`skills_json`, `rl_skill_for_class`). No code change.

Success out of 100 new situations per task (MuJoCo, seed 6060, 28 degree limit on, all three motor types mixed):

| Task | Scripted | `mt` (CPU) | GPU | Default switch uses | Proposed |
|---|---|---|---|---|---|
| Stuck wheel | 65 | 3 | **100** | `mt` | GPU |
| Ditch | 0 | 1 | **90** | `mt` | GPU |
| Slope | **49** | 43 | 27 | lite slope policy (not in the kit, not tested) | scripted |
| Side slope | **64** | 50 | 20 | scripted | scripted |
| Steps, rocks and kerbs | 53 | **70** | 37 | `mt` | `mt` |

Average over the five tasks if each goes to the proposed controller: 75 %. Scripted for everything: 46 %. `mt` for everything: 33 %. GPU for everything: 55 %.

**What this does not show**
- The task was known in this test. On the robot, `Classify` has to recognise the situation first. A stuck wheel read as `blocked_front` still goes to `mt`.
- It was not run in Gazebo with the full ROS 2 stack.
- For high kerbs, `../sensor_climb/` works better than `mt` here, but it still has to be connected (`../ros2_climb/`).
- **The new `mt_tilt28` (8 h, 28 degree limit) on the same situations:** stuck 58, ditch 7, slope 54, side 73, steps 77. On another 100 per task (seed 777): 53, 1, 53, 73, 79.
  It beats the proposed choice by about 7 to 9 points on side slopes (scripted) and on steps (`mt`) both times. That is close to what luck can do with 100 situations, and it tips
  more often, so the settings are unchanged. It is in `../tilt28/mt_tilt28_policy.npz`. A second seed confirmed the gain on steps (82) but not on side slopes (68), so steps is the one worth trying.

**To try it:** copy the keys from `switch_settings.yaml` into the launch parameters, check the two file paths, and run the C8 pit and ditch worlds.

`check_switch.py <kit> <folder with rl_skill_core.py>` runs the settings through your own `rl_skill_core.py`: every class finds a policy that loads, and your
`Policy` class gives the same actions as our simulator's.
